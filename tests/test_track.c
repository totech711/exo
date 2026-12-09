#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "modules/arm_clock.h"
#include "modules/arm_config.h"
#include "modules/ik.h"
#include "modules/track.h"
#include "modules/xbee.h"
#include "library/track_range.h"
#include "xmc_uart.h"

/* Runs the real arm tracking loop on a simulated clock. Packets arrive on a
   schedule and, as in xbee.c, each replaces the one before. The simulated arm
   moves 5 mm per step along each axis. */

XMC_USIC_CH_t test_uart;
XMC_USIC_CH_t test_terminal_uart;

#define VALID (TRACK_POS_VALID | TRACK_POS_CAM_A | TRACK_POS_CAM_B)
/* The arm's roll for the glove's (ORIENT=glove): IMU_ROLL_SIGN times it. */
#define ARM_ROLL(glove_deg) ((float)(IMU_ROLL_SIGN) * (glove_deg))
/* ORIENT=glove ends each status line with the glove's roll and pitch. */
#if defined(APP_ORIENT_GLOVE)
#define GLOVE_END " | no glove packets"
#define HOLDING "holding the position"     /* the hand still turns */
#else
#define GLOVE_END ""
#define HOLDING "holding"
#endif
/* FSR=1 ends each status line with the FSRs, as fsr_reset() leaves them. */
#if defined(APP_FSR)
#include "modules/fsr.h"
#define FSR_END " | FSR 20 400 4095 (rest 20 400 4095), touching none, not used: 3"
#else
#define FSR_END ""
#endif
#define HOME TRACK_HOME_X_MM, TRACK_HOME_Y_MM, TRACK_HOME_Z_MM
#define STEP 50U
#define OVERLAP 40U
#define HOLD 250U
#define FIRST_MOVE 5000U

typedef struct { uint32_t t; uint8_t flags; int16_t x, y, z; } event_t;
typedef struct { uint32_t t; int x, y, z; float roll, pitch; bool full; int result; } call_t;

static const event_t *events;
static const int16_t (*turns)[2];   /* NULL, or each event's roll and pitch (tenths of a degree) */
static size_t event_count, next_event;
static uint32_t now, end;
static track_position_t mailbox;
static bool mailbox_full;
static call_t calls[4096];
static size_t call_count;
static bool pose_known, reject_steps, reject_full;
static int arm[3];
static int arm_turn[2];     /* the simulated hand's roll and pitch, degrees */
static uint32_t delivered_at, reports;
static char output[16384];
static size_t output_length;
static jmp_buf finished;

static void receive(void)
{
    while (next_event < event_count && events[next_event].t <= now) {
        const event_t *e = &events[next_event++];
        const int16_t roll = turns ? turns[next_event - 1U][0] : 0, pitch = turns ? turns[next_event - 1U][1] : 0;
        mailbox = (track_position_t){ (uint8_t)next_event, e->flags, e->x, e->y, e->z, roll, pitch };
        mailbox_full = true;
    }
}

/* The sweep test does not poll the XBee, so time passes as the clock is read. */
static bool sweep_mode;
static void tick(uint32_t ms)
{
    now += ms;
    if (now >= end) { longjmp(finished, 1); }
}

bool ik_init(void) { return true; }
bool arm_clock_init(void) { return true; }
uint32_t arm_clock_ms(void)
{
    if (sweep_mode) { tick(1); }
    return now + 0xFFFFFF00U;    /* wraps during every test */
}
void xbee_rx_init(void) {}
void XMC_Delay(uint32_t milliseconds) { assert(sweep_mode); tick(milliseconds); }

static bool glove_reports;     /* the link warning sees glove packets */

void xbee_get_report(xbee_report_t *report)
{
    *report = (xbee_report_t){ 0 };
    if (glove_reports) {
        *report = (xbee_report_t){ .bytes = 264, .glove_packets = 12 };
        return;
    }
    if (now == delivered_at) { return; }     /* only restarting the count */
    if (++reports == 2U) { *report = (xbee_report_t){ 300, 3, { 0x00, 0xF8, 0xA5 }, 0 }; }
}

/* Glove packets (ORIENT=glove): each due one replaces the one before, as in xbee.c. */
typedef struct { uint32_t t; uint8_t valid; int16_t roll, pitch; } glove_event_t;
static const glove_event_t *gloves;
static size_t glove_count, next_glove;

bool xbee_get_glove(finger_packet_t *packet)
{
    bool got = false;
    while (next_glove < glove_count && gloves[next_glove].t <= now) {
        const glove_event_t *g = &gloves[next_glove++];
        *packet = (finger_packet_t){ .seq = (uint8_t)next_glove, .valid = g->valid,
                                     .roll_ddeg = g->roll, .pitch_ddeg = g->pitch };
        got = true;
    }
    return got;
}

#if defined(APP_FSR)
/* What fsr.c's 1 ms interrupt keeps up to date, changed on a schedule. */
volatile fsr_state_t fsr_state;
volatile uint8_t fsr_contact_count, fsr_contact_mask, fsr_used_mask;
volatile uint16_t fsr_rest[FSR_NUM], fsr_reading[FSR_NUM], fsr_tares;
volatile bool fsr_taring;

typedef struct {
    uint32_t t;
    uint8_t mask, used;
    uint16_t reading[FSR_NUM], rest[FSR_NUM];
    bool taring;
    uint16_t tares;
} fsr_event_t;
static const fsr_event_t *fsr_events;
static size_t fsr_event_count, next_fsr;

/* As after startup: FSR 2 preloaded to 400, FSR 3 not used. */
static void fsr_reset(void)
{
    static const uint16_t rest[FSR_NUM] = { 20, 400, 4095 };
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) { fsr_rest[ch] = fsr_reading[ch] = rest[ch]; }
    fsr_contact_mask = 0;
    fsr_used_mask = 3;
    fsr_tares = 1;
    fsr_taring = false;
    fsr_events = NULL;
    fsr_event_count = next_fsr = 0;
}

static void fsr_apply(void)
{
    while (next_fsr < fsr_event_count && fsr_events[next_fsr].t <= now) {
        const fsr_event_t *e = &fsr_events[next_fsr++];
        fsr_contact_mask = e->mask;
        fsr_used_mask = e->used;
        for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
            fsr_reading[ch] = e->reading[ch];
            fsr_rest[ch] = e->rest[ch];
        }
        fsr_taring = e->taring;
        fsr_tares = e->tares;
    }
}
#endif

/* Called once per loop: one millisecond passes. */
bool xbee_get_position(track_position_t *position)
{
    if (++now >= end) { longjmp(finished, 1); }
#if defined(APP_FSR)
    fsr_apply();
#endif
    receive();
    if (!mailbox_full) { return false; }
    *position = mailbox;
    mailbox_full = false;
    delivered_at = now;
    return true;
}

static void record(float x, float y, float z, float roll, float pitch, bool full, int result)
{
    assert(call_count < sizeof(calls) / sizeof(calls[0]));
    calls[call_count++] = (call_t){ now, (int)x, (int)y, (int)z, roll, pitch, full, result };
    assert(track_in_range((int)x, (int)y, (int)z));
}

bool ik_move_to_pose(float x, float y, float z, float roll, float pitch)
{
    assert(!pose_known);
    record(x, y, z, roll, pitch, true, 0);
    if (reject_full) { return false; }
    for (uint32_t i = 0; i < FIRST_MOVE; i++) { ++now; receive(); }
    arm[0] = (int)x; arm[1] = (int)y; arm[2] = (int)z;
    arm_turn[0] = (int)lroundf(roll); arm_turn[1] = (int)lroundf(pitch);
    pose_known = true;
    return true;
}

/* The sweep test moves the level hand. */
bool ik_move_to_xyz(float x, float y, float z)
{
    return ik_move_to_pose(x, y, z, 0.0f, 0.0f);
}

/* The simulated arm moves 5 mm per step along each axis, and turns the hand
   5 degrees per step. */
ik_step_t ik_step_to_pose(float x, float y, float z, float roll, float pitch, uint16_t period_ms, uint16_t move_ms)
{
    assert(period_ms == STEP && move_ms == STEP + OVERLAP);
    if (!pose_known) { return IK_STEP_NO_POSE; }
    if (reject_steps) {
        record(x, y, z, roll, pitch, false, IK_STEP_REJECTED);
        return IK_STEP_REJECTED;
    }
    const int target[3] = { (int)x, (int)y, (int)z };
    bool arrived = true;
    for (int i = 0; i < 3; i++) {
        int d = target[i] - arm[i];
        if (d != 0) { arrived = false; }
        arm[i] += d > 5 ? 5 : d < -5 ? -5 : d;
    }
    const int turn[2] = { (int)lroundf(roll), (int)lroundf(pitch) };
    for (int i = 0; i < 2; i++) {
        int d = turn[i] - arm_turn[i];
        if (d != 0) { arrived = false; }
        arm_turn[i] += d > 5 ? 5 : d < -5 ? -5 : d;
    }
    record(x, y, z, roll, pitch, false, arrived ? IK_STEP_ARRIVED : IK_STEP_MOVING);
    return arrived ? IK_STEP_ARRIVED : IK_STEP_MOVING;
}

ik_step_t ik_step_to_xyz(float x, float y, float z, uint16_t period_ms, uint16_t move_ms)
{
    return ik_step_to_pose(x, y, z, 0.0f, 0.0f, period_ms, move_ms);
}

bool ik_position(float *x, float *y, float *z)
{
    if (!pose_known) { return false; }
    *x = (float)arm[0];
    *y = (float)arm[1];
    *z = (float)arm[2];
    return true;
}

void ik_print_position(void) {}

void XMC_UART_CH_Transmit(XMC_USIC_CH_t *uart, uint16_t data)
{
    assert(uart == &test_terminal_uart && output_length + 1U < sizeof(output));
    output[output_length++] = (char)data;
    output[output_length] = '\0';
}

static void run(const event_t *list, size_t count, uint32_t until)
{
    events = list;
    event_count = count;
    next_event = 0;
    next_glove = 0;
    now = 0;
    end = until;
    mailbox_full = false;
    delivered_at = 0;
    call_count = 0;
    pose_known = false;
    reports = 0;
    output_length = 0;
    output[0] = '\0';
    memset(arm, 0, sizeof(arm));
    memset(arm_turn, 0, sizeof(arm_turn));
#if defined(APP_FSR)
    const fsr_event_t *scheduled = fsr_events;
    const size_t scheduled_count = fsr_event_count;
    fsr_reset();
    fsr_events = scheduled;
    fsr_event_count = scheduled_count;
#endif
    if (setjmp(finished) == 0) { track_run(); }

    /* In every test: steps are at least STEP ms apart. */
    const call_t *last = NULL;
    for (size_t i = 0; i < call_count; i++) {
        if (calls[i].full || calls[i].result != IK_STEP_MOVING) { continue; }
        assert(last == NULL || calls[i].t - last->t >= STEP);
        last = &calls[i];
    }
}
#define RUN(list, until) run(list, sizeof(list) / sizeof((list)[0]), until)

/* Steps started in [from, to), and the last one's target. */
static size_t steps(uint32_t from, uint32_t to, const call_t **last)
{
    size_t n = 0;
    for (size_t i = 0; i < call_count; i++) {
        if (calls[i].full || calls[i].result != IK_STEP_MOVING || calls[i].t < from || calls[i].t >= to) { continue; }
        n++;
        if (last != NULL) { *last = &calls[i]; }
    }
    return n;
}

static unsigned count_text(const char *text)
{
    unsigned n = 0;
    for (const char *p = output; (p = strstr(p, text)) != NULL; p++) { n++; }
    return n;
}

static void test_link_and_status(void)
{
    const event_t list[] = {
        { 3500, TRACK_POS_CAM_A, HOME },                            /* no origin yet */
        { 4100, VALID, 0, 0, 143 },                                 /* above the base axis */
        { 4200, VALID, TRACK_X_MIN_MM - 1, 0, TRACK_HOME_Z_MM },    /* just outside each limit */
        { 4300, VALID, TRACK_X_MAX_MM + 1, 0, TRACK_HOME_Z_MM },
        { 4400, VALID, TRACK_HOME_X_MM, TRACK_Y_MIN_MM - 1, TRACK_HOME_Z_MM },
        { 4500, VALID, TRACK_HOME_X_MM, TRACK_Y_MAX_MM + 1, TRACK_HOME_Z_MM },
        { 4600, VALID, TRACK_HOME_X_MM, 0, TRACK_Z_MIN_MM - 1 },
        { 4700, VALID, TRACK_HOME_X_MM, 0, TRACK_Z_MAX_MM + 1 },
        { 4800, VALID, -TRACK_HOME_X_MM, 0, TRACK_HOME_Z_MM },      /* behind the base */
    };
    RUN(list, 5000);
    assert(call_count == 0U);       /* nothing moves, not even the first move */
    assert(reports == 2U);          /* warnings at 1 s and 3 s */
    assert(strstr(output, "0 bytes received (check XBee power, wiring and pairing)"));
    assert(strstr(output, "300 bytes received but none valid (check baud and source), last: 00 F8 A5\r\n"));
    assert(strstr(output, "camera board packets received\r\n"
                          "not following; " HOLDING " (camera A: ball, camera B: no ball)" GLOVE_END FSR_END "\r\n"));
    assert(strstr(output, "target outside the tracking range; " HOLDING));
    assert(count_text("following the ball") == 0U);
}

static void test_first_move(void)
{
    /* One packet during the first move, then silence: it must be dropped. */
    const event_t old_only[] = {
        { 100, VALID, HOME }, { 3000, VALID, TRACK_HOME_X_MM, 40, TRACK_HOME_Z_MM },
    };
    RUN(old_only, 9000);
    assert(call_count == 1U && calls[0].full && calls[0].t == 100U);
    assert(calls[0].x == TRACK_HOME_X_MM && calls[0].y == TRACK_HOME_Y_MM && calls[0].z == TRACK_HOME_Z_MM);
    assert(strstr(output, "following the ball") && strstr(output, "first move done"));
    /* The link timer restarts after the move, so there is no early warning. */
    const char *done = strstr(output, "first move done");
    assert(strstr(done, "no packets, holding"));
    const event_t resumed[] = {
        { 100, VALID, HOME }, { 3000, VALID, TRACK_HOME_X_MM, 40, TRACK_HOME_Z_MM },
        { 5200, VALID, TRACK_HOME_X_MM, -30, TRACK_HOME_Z_MM },
    };
    RUN(resumed, 5400);
    assert(count_text("no packets") == 0U);
    const call_t *last = NULL;
    assert(steps(0, 5200, NULL) == 0U && steps(5200, 5400, &last) == 4U && last->y == -30);

    /* A rejected first move is not retried until the target changes. */
    const event_t rejected[] = {
        { 100, VALID, HOME }, { 180, VALID, HOME }, { 260, VALID, HOME },
        { 340, VALID, TRACK_HOME_X_MM, 10, TRACK_HOME_Z_MM },
    };
    reject_full = true;
    RUN(rejected, 600);
    reject_full = false;
    assert(call_count == 2U && calls[0].t == 100U && calls[1].t == 340U && calls[1].y == 10);
    assert(strstr(output, "target rejected"));
}

/* Packets every 80 ms after the first move, with a target that depends on time. */
static event_t stream[512];
static size_t make_stream(uint32_t until, int (*y_at)(uint32_t), uint8_t (*flags_at)(uint32_t))
{
    size_t n = 0;
    stream[n++] = (event_t){ 10, VALID, HOME };
    for (uint32_t t = 5040; t < until; t += 80) {
        uint8_t flags = flags_at(t);
        if (flags == 0xFFU) { continue; }       /* link down */
        assert(n < sizeof(stream) / sizeof(stream[0]));
        stream[n++] = (event_t){ t, flags, TRACK_HOME_X_MM, (int16_t)y_at(t), TRACK_HOME_Z_MM };
    }
    return n;
}

static uint8_t always(uint32_t t) { (void)t; return VALID; }
static int reversal(uint32_t t) { return t < 6000 ? 0 : t < 6400 ? 80 : -80; }
static int go_80(uint32_t t) { return t < 6000 ? 0 : 80; }
static uint8_t stop_key(uint32_t t) { return t >= 6300 && t < 7000 ? (TRACK_POS_CAM_A | TRACK_POS_CAM_B) : VALID; }
static uint8_t link_down(uint32_t t) { return t >= 6300 && t < 7000 ? 0xFFU : VALID; }
static uint8_t one_missing(uint32_t t) { return t == 6240 ? 0xFFU : VALID; }
static uint8_t flicker(uint32_t t) { return (t / 80U) % 2U ? VALID : TRACK_POS_CAM_A; }
static int jitter(uint32_t t) { return (t / 80U) % 2U ? 1 : 0; }
static int target_after_gap(uint32_t t) { return t < 6000 ? 0 : t < 6300 ? 80 : -80; }

static void test_newest_target(void)
{
    /* Halfway to +80, the target becomes -80. The arm turns around on its next
       step, without going on to +80 and without working through old targets. */
    size_t n = make_stream(9000, reversal, always);
    run(stream, n, 9000);
    uint32_t turned = 0;
    int highest = 0, position = 0;
    for (size_t i = 0; i < call_count; i++) {
        if (calls[i].full || calls[i].result != IK_STEP_MOVING) { continue; }
        int d = calls[i].y - position;
        position += d > 5 ? 5 : d < -5 ? -5 : d;
        if (position > highest) { highest = position; }
        if (turned == 0U && calls[i].y == -80) { turned = calls[i].t; }
    }
    uint32_t sent = 0;
    for (size_t i = 0; i < n && sent == 0U; i++) { if (stream[i].y == -80) { sent = stream[i].t; } }
    assert(turned >= sent && turned - sent <= STEP);
    assert(highest > 20 && highest < 60 && position == -80 && arm[1] == -80);

    /* Once it arrives, it sends nothing more. */
    const call_t *last = &calls[call_count - 1U];
    assert(last->result == IK_STEP_ARRIVED && last->t < 8800U);
    assert(strstr(output, "mm, moving, ") && strstr(output, "mm, there, "));
    assert(strstr(output, "13 packets/s") || strstr(output, "12 packets/s"));

    /* Changes under 2 mm are ignored. */
    n = make_stream(8000, jitter, always);
    run(stream, n, 8000);
    assert(steps(0, 8000, NULL) <= 1U);
}

static void test_hold(void)
{
    const call_t *last = NULL;

    /* Not valid (s pressed, or a camera lost the band): no step starts after
       that packet. It continues when packets are valid again. */
    size_t n = make_stream(9000, go_80, stop_key);
    run(stream, n, 9000);
    assert(steps(6000, 6320, NULL) >= 5U);
    assert(steps(6321, 7040, NULL) == 0U);
    assert(steps(7040, 9000, &last) > 0U && last->y == 80 && arm[1] == 80);
    assert(strstr(output, "not following; " HOLDING " (camera A: ball, camera B: ball)"));

    /* Link down: no step starts 250 ms or more after the last packet (6240).
       When it returns, the arm uses the new target, not the old one. */
    n = make_stream(9000, target_after_gap, link_down);
    run(stream, n, 9000);
    assert(steps(6240, 6240 + HOLD, NULL) > 0U);
    assert(steps(6240 + HOLD + 1U, 7040, NULL) == 0U);
    for (size_t i = 0; i < call_count; i++) { assert(calls[i].t < 7040U || calls[i].y == -80); }
    assert(arm[1] == -80);
    assert(strstr(output, "no packet for 250 ms; " HOLDING));

    /* One missing packet does not interrupt the move. */
    n = make_stream(9000, go_80, one_missing);
    run(stream, n, 9000);
    uint32_t previous = 0;
    for (size_t i = 0; i < call_count; i++) {
        if (calls[i].full || calls[i].result != IK_STEP_MOVING) { continue; }
        assert(previous == 0U || calls[i].t - previous <= STEP + 1U);
        previous = calls[i].t;
    }
    assert(arm[1] == 80 && count_text("no packet") == 0U);

    /* Valid and not valid packets alternating: it still gets there, and status
       messages are limited to about two per second. */
    n = make_stream(9000, go_80, flicker);
    run(stream, n, 9000);
    assert(arm[1] == 80);
    assert(count_text("following the ball") + count_text("not following; " HOLDING) <= 11U);
}

static int rejected_then_new(uint32_t t) { return t < 6000 ? 0 : t < 6500 ? 40 : -40; }

static void test_rejected_step(void)
{
    /* A rejected target is tried once, then again only when it changes. */
    size_t n = make_stream(7500, rejected_then_new, always);
    reject_steps = true;
    run(stream, n, 7500);
    reject_steps = false;
    size_t tries_40 = 0, tries_minus_40 = 0;
    for (size_t i = 0; i < call_count; i++) {
        tries_40 += !calls[i].full && calls[i].y == 40;
        tries_minus_40 += !calls[i].full && calls[i].y == -40;
    }
    assert(tries_40 == 1U && tries_minus_40 == 1U);
    assert(strstr(output, "target rejected; holding until it changes"));
}

/* Roll and pitch: steps carry them, the arm turns the hand even when the
   position stays, keeps the last ones while packets leave them out, and ignores
   changes under 2 degrees. */
#define TURNED (VALID | TRACK_POS_ROLL | TRACK_POS_PITCH)

static int16_t stream_turns[512][2];

#if !defined(APP_ORIENT_GLOVE)
static void test_orientation(void)
{
    size_t n = 0;
    stream_turns[n][0] = stream_turns[n][1] = 0;
    stream[n++] = (event_t){ 10, VALID, HOME };
    for (uint32_t t = 5040; t < 10000; t += 80) {
        int16_t roll = 300, pitch = -150;                 /* 30 and -15 degrees */
        uint8_t flags = TURNED;
        if (t >= 7000) { flags = VALID; roll = pitch = 0; }               /* left out: kept */
        if (t >= 8000) { flags = TURNED; roll = 310; pitch = -150; }      /* under 2 degrees */
        if (t >= 8500) { roll = 600; }
        stream_turns[n][0] = roll;
        stream_turns[n][1] = pitch;
        stream[n++] = (event_t){ t, flags, HOME };
    }
    turns = stream_turns;
    run(stream, n, 10000);
    turns = NULL;
    assert(arm_turn[0] == 60 && arm_turn[1] == -15);
    assert(arm[0] == TRACK_HOME_X_MM && arm[1] == TRACK_HOME_Y_MM && arm[2] == TRACK_HOME_Z_MM);
    const call_t *last = NULL;
    assert(steps(5040, 5600, &last) >= 5U && last->roll == 30.0f && last->pitch == -15.0f);
    for (size_t i = 1; i < call_count; i++) {
        assert(calls[i].roll == 0.0f || calls[i].roll == 30.0f || calls[i].roll == 60.0f);
        if (calls[i].t >= 7000U && calls[i].t < 8500U) { assert(calls[i].roll == 30.0f && calls[i].pitch == -15.0f); }
    }
    assert(steps(7000, 8500, NULL) == 0U);              /* already there: nothing to do */
    assert(steps(8500, 9200, &last) >= 5U && last->roll == 60.0f);
    assert(strstr(output, ", roll 30 pitch -15, there, ") && strstr(output, ", roll 60 pitch -15, "));

    /* Packets without roll and pitch: no orientation in the reports. */
    n = make_stream(9000, go_80, always);
    run(stream, n, 9000);
    assert(!strstr(output, "roll") && arm_turn[0] == 0 && arm_turn[1] == 0);
}
#endif

/* ORIENT=glove: roll and pitch come from the glove's packets, not the camera
   board's (which still sends some here, to be ignored). The hand turns while
   the position holds, keeps its turn when the glove leaves them out or goes
   quiet, and says so. */
#if defined(APP_ORIENT_GLOVE)
static glove_event_t glove_stream[512];

static void test_glove_orientation(void)
{
    size_t n = 0, g = 0;
    for (uint32_t t = 10; t < 12000; t += 80) {
        stream_turns[n][0] = 900;           /* camera roll: ignored */
        stream_turns[n][1] = 450;
        stream[n++] = (event_t){ t, TURNED, HOME };
    }
    const uint8_t both = FINGER_ALL_VALID | FINGER_PKT_ROLL | FINGER_PKT_PITCH;
    for (uint32_t t = 5000; t < 12000; t += 50) {
        glove_event_t e = { t, both, 300, -150 };                                   /* 30 and -15 */
        if (t >= 7000) { e.valid = FINGER_ALL_VALID; e.roll = e.pitch = 0; }         /* no IMU reading */
        if (t >= 8000) { e = (glove_event_t){ t, both, 310, -150 }; }                /* under 2 degrees */
        if (t >= 8500) { e.roll = -450; }
        if (t >= 9000) { e.valid = FINGER_ALL_VALID | FINGER_PKT_PITCH; e.roll = 0; e.pitch = 200; }  /* too steep */
        if (t >= 9800) { break; }                                                   /* glove off */
        glove_stream[g++] = e;
    }
    gloves = glove_stream;
    glove_count = g;
    turns = stream_turns;
    run(stream, n, 12000);
    turns = NULL;
    gloves = NULL;
    glove_count = 0;

    assert(calls[0].full && calls[0].roll == 0.0f && calls[0].pitch == 0.0f);
    assert(arm_turn[0] == (int)ARM_ROLL(-45) && arm_turn[1] == 20);
    assert(arm[0] == TRACK_HOME_X_MM && arm[1] == TRACK_HOME_Y_MM && arm[2] == TRACK_HOME_Z_MM);
    const call_t *last = NULL;
    assert(steps(5000, 5600, &last) >= 5U && last->roll == ARM_ROLL(30.0f) && last->pitch == -15.0f);
    for (size_t i = 0; i < call_count; i++) {
        assert(calls[i].roll != 90.0f && calls[i].pitch != 45.0f);
        if (calls[i].t >= 7000U && calls[i].t < 8500U) { assert(calls[i].roll == ARM_ROLL(30.0f) && calls[i].pitch == -15.0f); }
        if (calls[i].t >= 9000U) { assert(calls[i].roll == ARM_ROLL(-45.0f)); }
    }
    assert(steps(7000, 8500, NULL) == 0U);
    assert(steps(8500, 9000, &last) >= 5U && last->roll == ARM_ROLL(-45.0f));
    assert(steps(9000, 9500, &last) >= 3U && last->pitch == 20.0f);
    assert(strstr(output, "Roll and pitch come from the glove's IMU, in the glove board's finger packets"));
    assert(count_text("glove packets with roll and pitch received") == 2U);
    assert(count_text("glove packets received, but without roll and pitch (no IMU reading)") == 1U);
    assert(count_text("no glove packets for 1000 ms; holding the hand's roll and pitch") == 1U);
    assert(count_text("no glove packets yet") == 0U);
    char text[64];
    snprintf(text, sizeof(text), ", roll %d pitch -15, there, ", (int)ARM_ROLL(30));
    assert(strstr(output, text));
    snprintf(text, sizeof(text), ", roll %d pitch 20, ", (int)ARM_ROLL(-45));
    assert(strstr(output, text));
    /* The status lines show what the glove sends, before IMU_ROLL_SIGN. Every status line ends with what the glove sends. */
    assert(strstr(output, "following the ball | no glove packets" FSR_END "\r\n"));
    assert(strstr(output, " packets/s | glove roll 30 pitch -15" FSR_END "\r\n"));
    assert(strstr(output, " packets/s | glove roll -- pitch 20" FSR_END "\r\n"));

    /* Glove packets but no camera packets: the warning says which is missing. */
    const event_t none[] = { { 20000, VALID, HOME } };
    glove_stream[0] = (glove_event_t){ 100, both, 0, 0 };
    gloves = glove_stream;
    glove_count = 1;
    glove_reports = true;
    RUN(none, 2500);
    glove_reports = false;
    gloves = NULL;
    glove_count = 0;
    assert(strstr(output, "no camera packets, holding: 12 glove packets arrive, but nothing from the camera board"));

    /* Glove packets without roll and pitch (no IMU reading on the glove). */
    const event_t unseen[] = { { 100, TRACK_POS_CAM_A, HOME } };
    for (size_t i = 0; i < 40U; i++) { glove_stream[i] = (glove_event_t){ 50U + 50U * (uint32_t)i, FINGER_ALL_VALID, 0, 0 }; }
    gloves = glove_stream;
    glove_count = 40;
    RUN(unseen, 2000);
    gloves = NULL;
    glove_count = 0;
    assert(strstr(output, "not following; " HOLDING " (camera A: ball, camera B: no ball) | glove: no IMU reading" FSR_END "\r\n"));

    /* No glove at all: said once, after 3 s. */
    const event_t camera_only[] = { { 10, VALID, HOME } };
    RUN(camera_only, 9000);
    assert(count_text("no glove packets yet, so the hand stays level") == 1U);
    assert(strstr(output, "ORIENT=camera uses the wrist band instead)\r\n"));     /* not cut off */
}
#endif

#if defined(APP_ORIENT_GLOVE)
/* Glove roll and pitch from 100 ms, every 50 ms: level until turn_at, then
   30 and -15 degrees. */
static void glove_turns_at(uint32_t turn_at, uint32_t until)
{
    const uint8_t both = FINGER_ALL_VALID | FINGER_PKT_ROLL | FINGER_PKT_PITCH;
    size_t g = 0;
    for (uint32_t t = 100; t < until; t += 50) {
        assert(g < sizeof(glove_stream) / sizeof(glove_stream[0]));
        glove_stream[g++] = t < turn_at ? (glove_event_t){ t, both, 0, 0 } : (glove_event_t){ t, both, 300, -150 };
    }
    gloves = glove_stream;
    glove_count = g;
}

static uint8_t long_stop(uint32_t t) { return t >= 6300 && t < 8000 ? (TRACK_POS_CAM_A | TRACK_POS_CAM_B) : VALID; }
static uint8_t long_gap(uint32_t t) { return t >= 6300 && t < 8000 ? 0xFFU : VALID; }

/* The steps in [from, to) all go to one position; returns its y. */
static int one_position(uint32_t from, uint32_t to)
{
    int y = 1000;
    for (size_t i = 0; i < call_count; i++) {
        if (calls[i].full || calls[i].t < from || calls[i].t >= to) { continue; }
        assert(calls[i].x == TRACK_HOME_X_MM && calls[i].z == TRACK_HOME_Z_MM);
        assert(y == 1000 || calls[i].y == y);
        y = calls[i].y;
    }
    return y;
}

static void test_turn_while_holding(void)
{
    /* Halfway to +80 the cameras stop (s pressed, or the band out of view):
       the arm stays where it is, not where it was going, and the hand still
       turns with the glove. When the band is back, it goes on to +80. */
    glove_turns_at(6600, 9500);
    size_t n = make_stream(9500, go_80, long_stop);
    run(stream, n, 9500);
    const call_t *last = NULL;
    assert(steps(6000, 6320, NULL) >= 5U);
    assert(steps(6320, 6600, NULL) == 0U);                       /* still, until the glove turns */
    const int held = one_position(6320, 8000);
    assert(held > 0 && held < 80);
    assert(steps(6600, 7000, &last) >= 5U && last->y == held && last->roll == ARM_ROLL(30.0f) && last->pitch == -15.0f);
    assert(steps(7000, 8000, NULL) == 0U);                       /* turned: nothing more */
    assert(steps(8000, 9500, &last) > 0U && last->y == 80 && arm[1] == 80);
    assert(arm_turn[0] == (int)ARM_ROLL(30) && arm_turn[1] == -15);
    assert(strstr(output, "While the arm holds its position, the hand still turns and tilts\r\n"));
    assert(strstr(output, "not following; holding the position (camera A: ball, camera B: ball) | glove roll 0 pitch 0" FSR_END "\r\n"));
    char report[64];
    snprintf(report, sizeof(report), "holding at %d %d %d mm, roll %d pitch -15, hand there, ", TRACK_HOME_X_MM,
             held, TRACK_HOME_Z_MM, (int)ARM_ROLL(30));
    assert(strstr(output, report));

    /* The same while no camera packets come. */
    glove_turns_at(6800, 9500);
    n = make_stream(9500, go_80, long_gap);
    run(stream, n, 9500);
    assert(steps(6800, 7200, &last) >= 5U && last->y == one_position(6600, 8000) && last->roll == ARM_ROLL(30.0f));
    assert(strstr(output, "no packet for 250 ms; holding the position"));

    /* Before the cameras have seen the band, the arm has no position: nothing moves. */
    glove_turns_at(3000, 9000);
    n = 0;
    for (uint32_t t = 10; t < 9000; t += 80) { stream[n++] = (event_t){ t, TRACK_POS_CAM_A, HOME }; }
    run(stream, n, 9000);
    assert(call_count == 0U);

    /* A turn the arm refuses while holding: said, and nothing moves. */
    glove_turns_at(6600, 8000);
    n = make_stream(8000, go_80, long_stop);
    reject_steps = true;
    run(stream, n, 8000);
    reject_steps = false;
    assert(steps(0, 8000, NULL) == 0U);
    assert(count_text("the arm refused that roll and pitch here; holding the hand") >= 1U);
    gloves = NULL;
    glove_count = 0;
}
#endif

/* With nothing new to say for 5 s, the arm says its status again. */
static uint8_t cameras_unread(uint32_t t) { (void)t; return 0U; }

static void test_status_repeats(void)
{
    /* Packets every 80 ms that are never valid (the cameras cannot be read):
       the hold message at the first packet (10 ms), then at 5010, 10010,
       15010 and 20010 ms. */
    size_t n = 0;
    for (uint32_t t = 10; t < 21000; t += 80) {
        stream[n++] = (event_t){ t, cameras_unread(t), HOME };
    }
    run(stream, n, 21000);
    assert(call_count == 0U);
#if defined(APP_ORIENT_GLOVE)
    /* "no glove packets yet" at 3010 ms restarts the 5 s: 8010, 13010, 18010. */
    const unsigned holds = 4U;
#else
    const unsigned holds = 5U;
#endif
    assert(count_text("not following; " HOLDING " (camera A: no ball, camera B: no ball)") == holds);
    assert(count_text("see the camera terminal") == holds && count_text("no packet") == 0U);

    /* Arrived and still: the movement report again, with the packet rate. */
    n = make_stream(21000, go_80, always);
    run(stream, n, 21000);
    assert(count_text("mm, there, ") >= 3U);
    const char *last = output;
    for (const char *q = output; (q = strstr(q, "mm, there, ")) != NULL; q++) { last = q; }
    assert(strncmp(last, "mm, there, 12 packets/s", 23) == 0 || strncmp(last, "mm, there, 13 packets/s", 23) == 0);

    /* Messages more often than that: no repeats. */
    n = make_stream(9000, go_80, flicker);
    run(stream, n, 9000);
    assert(count_text("following the ball") + count_text("not following; " HOLDING) <= 11U);
}

static void test_sweep(void)
{
    events = NULL;
    event_count = next_event = 0;
    now = 0;
    end = 40000;
    mailbox_full = false;
    call_count = 0;
    pose_known = false;
    output_length = 0;
    output[0] = '\0';
    memset(arm, 0, sizeof(arm));
    memset(arm_turn, 0, sizeof(arm_turn));
    sweep_mode = true;
    if (setjmp(finished) == 0) { track_sweep_run(); }
    sweep_mode = false;

    /* One slow move to home, then only short steps. */
    assert(call_count > 100U && calls[0].full);
    assert(calls[0].x == TRACK_HOME_X_MM && calls[0].y == TRACK_HOME_Y_MM && calls[0].z == TRACK_HOME_Z_MM);
    int low_y = 1000, high_y = -1000, low_z = 1000, high_z = -1000;
    const call_t *last_moving = NULL, *previous = NULL;
    for (size_t i = 1; i < call_count; i++) {
        const call_t *c = &calls[i];
        assert(!c->full && c->x == TRACK_HOME_X_MM);
        assert(c->y == TRACK_HOME_Y_MM || c->z == TRACK_HOME_Z_MM);   /* one axis at a time */
        if (c->y < low_y) { low_y = c->y; }
        if (c->y > high_y) { high_y = c->y; }
        if (c->z < low_z) { low_z = c->z; }
        if (c->z > high_z) { high_z = c->z; }
        if (previous != NULL) {                                  /* a smooth path */
            assert(abs(c->y - previous->y) <= 4 && abs(c->z - previous->z) <= 4);
        }
        if (c->result == IK_STEP_MOVING) {
            assert(last_moving == NULL || c->t - last_moving->t >= STEP);
            last_moving = c;
        }
        previous = c;
    }
    assert(low_y <= TRACK_HOME_Y_MM - 39 && high_y >= TRACK_HOME_Y_MM + 39);
    assert(low_z <= TRACK_HOME_Z_MM - 29 && high_z >= TRACK_HOME_Z_MM + 29);

    /* It ends at home and then sends nothing more. */
    assert(previous->result == IK_STEP_ARRIVED && previous->y == TRACK_HOME_Y_MM && previous->z == TRACK_HOME_Z_MM);
    assert(arm[0] == TRACK_HOME_X_MM && arm[1] == TRACK_HOME_Y_MM && arm[2] == TRACK_HOME_Z_MM);
    assert(previous->t < 36000U);
    assert(strstr(output, "Arm sweep test") && strstr(output, "40 ms overlap") && strstr(output, "Sweep done"));
}

#if defined(APP_FSR)
/* A line when an FSR starts or stops touching, none while button 1 takes the
   resting readings, one when it has, and the FSRs at the end of each status
   line as they are then. */
static void test_fsr_lines(void)
{
    static const fsr_event_t fsr_list[] = {
        { 1000, 1, 3, { 812, 400, 4095 }, { 20, 400, 4095 }, false, 1 },
        { 2000, 0, 3, { 200, 400, 4095 }, { 20, 400, 4095 }, false, 1 },
        { 2500, 2, 3, { 200, 950, 4095 }, { 20, 400, 4095 }, false, 1 },
        { 3000, 0, 3, { 900, 900, 900 }, { 20, 400, 4095 }, true, 1 },      /* button 1 pressed: contact cleared */
        { 3500, 0, 7, { 100, 50, 30 }, { 100, 50, 30 }, false, 2 },
        { 4000, 7, 7, { 700, 600, 500 }, { 100, 50, 30 }, false, 2 },
    };
    const event_t list[] = {
        { 500, TRACK_POS_CAM_A, HOME },      /* not following: a status line */
        { 4500, TRACK_POS_CAM_B, HOME },
    };
    fsr_events = fsr_list;
    fsr_event_count = sizeof(fsr_list) / sizeof(fsr_list[0]);
    RUN(list, 5000);
    assert(strstr(output, "FSR 1 touching: reads 812, rest 20\r\n"));
    assert(strstr(output, "FSR 1 released: reads 200, rest 20\r\n"));
    assert(strstr(output, "FSR 2 touching: reads 950, rest 400\r\n"));
    assert(count_text("FSR 1 released") == 1U && count_text("FSR 2 released") == 0U);
    assert(count_text("FSR 2 ") == 2U && count_text("FSR 3 ") == 1U);
    assert(strstr(output, "FSRs at rest again (button 1): 100 50 30\r\n"));
    assert(strstr(output, "FSR 1 touching: reads 700, rest 100\r\nFSR 2 touching: reads 600, rest 50\r\n"
                          "FSR 3 touching: reads 500, rest 30\r\n"));
    assert(strstr(output, "(camera A: ball, camera B: no ball)" GLOVE_END FSR_END "\r\n"));
    assert(strstr(output, "(camera A: no ball, camera B: ball)" GLOVE_END
                          " | FSR 700 600 500 (rest 100 50 30), touching 1 2 3\r\n"));
    fsr_events = NULL;
    fsr_event_count = 0;
}
#endif

int main(void)
{
    test_link_and_status();
    test_first_move();
    test_newest_target();
    test_hold();
    test_rejected_step();
    test_status_repeats();
#if defined(APP_FSR)
    test_fsr_lines();
#endif
#if defined(APP_ORIENT_GLOVE)
    test_glove_orientation();
    test_turn_while_holding();
    test_sweep();
    printf("PASS: arm with ORIENT=glove takes roll and pitch from the glove's packets and ignores the camera "
           "board's; while it holds its position, the hand still turns\n");
#else
    test_orientation();
    test_sweep();
    printf("PASS: arm takes short steps to the newest target, reverses, holds when not valid, "
           "out of range, rejected or after %u ms without packets, reports link problems, repeats its "
           "status after 5 s of silence, follows roll and pitch; sweep test\n", HOLD);
#endif
#if defined(APP_FSR)
    printf("PASS: with FSR=1, a line when an FSR starts or stops touching or button 1 takes resting "
           "readings, and the FSRs at the end of each status line\n");
#endif
    return 0;
}
