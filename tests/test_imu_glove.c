/* DEMO=imu ORIENT=glove (modules/imu.c): the arm at home turns and tilts its
   hand with the roll and pitch in the glove board's packets, no cameras. Runs
   the real loop on a simulated clock: glove packets arrive on a schedule and,
   as in xbee.c, the newest replaces the one before. The simulated arm turns the
   hand 5 degrees per step. */

#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "modules/arm_clock.h"
#include "modules/arm_config.h"
#include "modules/ik.h"
#include "modules/imu.h"
#include "modules/xbee.h"
#include "library/track_range.h"
#include "xmc_uart.h"

XMC_USIC_CH_t test_uart;
XMC_USIC_CH_t test_terminal_uart;

#define STEP 50U
#define OVERLAP 40U
#define BOTH (FINGER_ALL_VALID | FINGER_PKT_ROLL | FINGER_PKT_PITCH)
/* The arm's roll for the glove's: IMU_ROLL_SIGN times it. */
#define ARM_ROLL(glove_deg) ((float)(IMU_ROLL_SIGN) * (glove_deg))

typedef struct { uint32_t from, to; uint8_t valid; int16_t roll, pitch; } glove_span_t;   /* every 50 ms */
typedef struct { uint32_t t; float roll, pitch; } step_t;

static const glove_span_t *spans;
static size_t span_count;
static uint32_t now, end, next_packet;
static jmp_buf finished;
static char output[16384];
static size_t output_length;
static step_t steps[2048];
static size_t step_count;
static int arm_turn[2];
static bool home_done, reject;
static xbee_report_t link_report;    /* what xbee_get_report gives */

bool ik_init(void) { return true; }
bool arm_clock_init(void) { return true; }
uint32_t arm_clock_ms(void) { return now + 0xFFFFF000U; }     /* wraps during every test */
void XMC_Delay(uint32_t ms) { (void)ms; assert(0); }
void xbee_rx_init(void) {}
void xbee_get_report(xbee_report_t *report) { *report = link_report; }
bool xbee_get_position(track_position_t *position) { (void)position; assert(0); return false; }

/* Called once per loop: one millisecond passes. */
bool xbee_get_glove(finger_packet_t *packet)
{
    if (++now >= end) { longjmp(finished, 1); }
    bool got = false;
    for (size_t i = 0; i < span_count; i++) {
        const glove_span_t *s = &spans[i];
        if (now >= s->from && now < s->to && now >= next_packet) {
            *packet = (finger_packet_t){ .seq = (uint8_t)now, .valid = s->valid, .roll_ddeg = s->roll,
                                         .pitch_ddeg = s->pitch };
            got = true;
        }
    }
    if (got || now >= next_packet) { next_packet = now - now % 50U + 50U; }
    return got;
}

bool ik_move_to_xyz(float x, float y, float z)
{
    assert(!home_done && (int)x == TRACK_HOME_X_MM && (int)y == TRACK_HOME_Y_MM && (int)z == TRACK_HOME_Z_MM);
    home_done = true;
    return true;
}

ik_step_t ik_step_to_pose(float x, float y, float z, float roll, float pitch, uint16_t period_ms, uint16_t move_ms)
{
    assert(home_done && period_ms == STEP && move_ms == STEP + OVERLAP);
    assert((int)x == TRACK_HOME_X_MM && (int)y == TRACK_HOME_Y_MM && (int)z == TRACK_HOME_Z_MM);
    assert(step_count < sizeof(steps) / sizeof(steps[0]));
    if (step_count > 0U) { assert(now - steps[step_count - 1U].t >= STEP); }
    steps[step_count++] = (step_t){ now, roll, pitch };
    if (reject) { return IK_STEP_REJECTED; }
    const int turn[2] = { (int)lroundf(roll), (int)lroundf(pitch) };
    bool arrived = true;
    for (int i = 0; i < 2; i++) {
        const int d = turn[i] - arm_turn[i];
        if (d != 0) { arrived = false; }
        arm_turn[i] += d > 5 ? 5 : d < -5 ? -5 : d;
    }
    return arrived ? IK_STEP_ARRIVED : IK_STEP_MOVING;
}

void XMC_UART_CH_Transmit(XMC_USIC_CH_t *uart, uint16_t data)
{
    assert(uart == &test_terminal_uart && output_length + 1U < sizeof(output));
    if (data != '\r') {
        output[output_length++] = (char)data;
        output[output_length] = '\0';
    }
}

static void run(const glove_span_t *list, size_t count, uint32_t until)
{
    spans = list;
    span_count = count;
    now = next_packet = 0;
    end = until;
    step_count = 0;
    home_done = false;
    output_length = 0;
    output[0] = '\0';
    memset(arm_turn, 0, sizeof(arm_turn));
    if (setjmp(finished) == 0) { imu_run(); }
}

static unsigned count_text(const char *text)
{
    unsigned n = 0;
    for (const char *p = output; (p = strstr(p, text)) != NULL; p++) { n++; }
    return n;
}

/* The last step started in [from, to), or NULL. */
static const step_t *last_step(uint32_t from, uint32_t to, size_t *n)
{
    const step_t *last = NULL;
    *n = 0;
    for (size_t i = 0; i < step_count; i++) {
        if (steps[i].t >= from && steps[i].t < to) {
            last = &steps[i];
            (*n)++;
        }
    }
    return last;
}

int main(void)
{
    /* Roll and pitch arrive: the hand turns to them (from home, level). Then
       packets without them (no IMU reading): it keeps them. A change under 2
       degrees: nothing. Then a new pose; then the fingers too steep (pitch
       only): the roll stays. Then the glove goes quiet: said once. */
    const glove_span_t list[] = {
        { 100, 2000, BOTH, 300, -150 },                                  /* 30, -15 */
        { 2000, 3000, FINGER_ALL_VALID, 0, 0 },
        { 3000, 3500, BOTH, 310, -150 },
        { 3500, 5000, BOTH, -450, 200 },                                 /* -45, 20 */
        { 5000, 6000, FINGER_ALL_VALID | FINGER_PKT_PITCH, 0, 700 },     /* pitch 70, roll unknown */
    };
    run(list, sizeof(list) / sizeof(list[0]), 9000);
    size_t n;
    assert(home_done && strstr(output, "received over XBee from the glove board. No cameras."));
    assert(strstr(output, "Calibrate the IMU in the glove terminal (z, then Enter at each of 4 poses)"));
    const step_t *s = last_step(100, 2000, &n);
    assert(n >= 5U && s->roll == ARM_ROLL(30.0f) && s->pitch == -15.0f);
    last_step(2000, 3500, &n);
    assert(n == 0U);                                                     /* kept, and under 2 degrees */
    s = last_step(3500, 5000, &n);
    assert(n >= 10U && s->roll == ARM_ROLL(-45.0f) && s->pitch == 20.0f);
    s = last_step(5000, 9000, &n);
    assert(n >= 5U && s->roll == ARM_ROLL(-45.0f) && s->pitch == 70.0f);
    assert(arm_turn[0] == (int)ARM_ROLL(-45) && arm_turn[1] == 70);
    assert(count_text("glove packets with roll and pitch received") == 2U);
    assert(count_text("glove packets received, but without roll and pitch") == 1U);
    assert(count_text("no glove packets for 1000 ms; holding the hand's roll and pitch") == 1U);
    assert(strstr(output, "glove roll 30 pitch -15, 20 packets/s; arm there\n"));
    assert(strstr(output, "glove roll -- pitch --, 20 packets/s; arm there\n"));
    assert(strstr(output, "glove roll -45 pitch 20, 20 packets/s; arm turning\n"));
    assert(strstr(output, "glove roll -- pitch 70, 20 packets/s; arm "));
    assert(count_text("no glove packets:") == 0U);

    /* No glove at all: explained after 3 s, then every 5 s. */
    link_report = (xbee_report_t){ 0 };
    run(NULL, 0, 14000);
    assert(step_count == 0U && !strstr(output, "glove roll"));         /* no status lines without packets */
    assert(count_text("no glove packets: 0 bytes received. Check this XBee's power and wiring, and that it has the "
                      "same CH and ID as the glove's, which broadcasts (DH 0, DL FFFF)") == 3U);

    /* Bytes, but no glove packet (old glove firmware, or the camera board only). */
    link_report = (xbee_report_t){ 300, 3, { 0xA5, 0x5A, 0x51 }, 0 };
    run(NULL, 0, 4000);
    assert(strstr(output, "no glove packets: 300 bytes received but no glove packet (is the glove running the "
                          "firmware with the IMU, at 9600 baud?), last: A5 5A 51\n"));

    /* The arm refuses a pose: said once, and it holds until the glove turns. */
    const glove_span_t refused[] = { { 100, 3000, BOTH, 900, 800 }, { 3000, 4000, BOTH, 0, 0 } };
    reject = true;
    run(refused, 2, 4000);
    reject = false;
    assert(count_text("the arm refused that roll and pitch; holding") == 2U);    /* each new pose */
    last_step(0, 3000, &n);                                          /* tried once, not again */
    assert(n == 1U);
    assert(strstr(output, "arm refused that, holding\n"));

    printf("PASS: DEMO=imu ORIENT=glove turns the arm's hand with the glove's roll and pitch, keeps them when "
           "left out, says when the glove is quiet or missing, and holds a refused pose\n");
    return 0;
}
