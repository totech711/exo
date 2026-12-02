#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "xmc_uart.h"

/* Runs the real glove board main loop (DEMO=glove) with simulated flex sensors,
   clock, keys and XBee. A simulated user copies the hand's pose during
   calibration, then holds chosen poses. */

static int test_printf(const char *format, ...) __attribute__((format(printf, 1, 2)));

#define printf test_printf
#define _write glove_write
#include "flexsensor/source/glove.c"
#undef printf

XMC_USIC_CH_t test_uart;
XMC_USIC_CH_t test_terminal_uart;

#define MAX_PACKETS 1200U

static uint64_t now_us, end_us;
static jmp_buf finished;
static char output[65536];
static size_t output_length;
static struct { uint32_t t; finger_packet_t p; } packets[MAX_PACKETS];
static unsigned packet_count;
static finger_parser_t parser;

/* What happens, chosen by each test. */
static const char *keys;
static uint32_t key_ms[40];
static unsigned keys_used;
/* Sensor faults: finger f reads value from from_ms until to_ms. 3000 is a
   sensor stuck at one value; 5 a flex lead off (the resistor pulls to 0). */
static struct { uint32_t from_ms, to_ms, value; } fault[GLOVE_FINGERS];
static void set_fault(unsigned f, uint32_t from_ms, uint32_t to_ms, uint32_t value)
{
    fault[f].from_ms = from_ms;
    fault[f].to_ms = to_ms;
    fault[f].value = value;
}
static uint32_t user_moves_ms;          /* until then the user copies the hand... */
static double user_spot[2];             /* ...then holds these closures, 3 s each */

/* The same simulated sensors and hand as tests/test_glove.c. */
typedef struct { double r0, k, curve, rf, hysteresis; } sensor_t;
static const sensor_t sensors[GLOVE_FINGERS] = {
    { 30e3, 1.5, 1.10, 47e3, 0.04 }, { 25e3, 1.8, 1.15, 47e3, 0.04 }, { 27e3, 2.2, 1.05, 33e3, 0.03 },
    { 24e3, 1.6, 1.20, 10e3, 0.05 }, { 26e3, 1.9, 1.10, 47e3, 0.04 },
};
static float sense(const sensor_t *s, double degrees)
{
    double t = degrees / 90.0;
    double r = s->r0 * (1.0 + s->k * copysign(pow(fabs(t), s->curve), t));
    return (float)(4095.0 * s->rf / (s->rf + r));
}
static double hand_degrees(double closure) { return 90.0 * (closure + 0.15 * sin(M_PI * closure)); }

static uint32_t ms_now(void) { return (uint32_t)(now_us / 1000U); }

static int test_printf(const char *format, ...)
{
    char line[512];
    va_list args;
    va_start(args, format);
    int n = vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    assert(n >= 0 && (size_t)n < sizeof(line) && output_length + (size_t)n < sizeof(output));
    memcpy(&output[output_length], line, (size_t)n + 1U);
    output_length += (size_t)n;
    return n;
}

bool glove_clock_init(void) { return true; }
uint32_t glove_clock_ms(void)
{
    now_us += 100U;
    if (now_us >= end_us) { longjmp(finished, 1); }
    return ms_now();
}

void xbee_tx_init(void) {}
bool xbee_send(const uint8_t *data, size_t len)
{
    assert(len == FINGER_PKT_SIZE && packet_count < MAX_PACKETS);
    finger_packet_t p;
    for (size_t i = 0; i < len; i++) { assert(finger_parser_feed(&parser, data[i], &p) == (i + 1U == len)); }
    packets[packet_count].t = ms_now();
    packets[packet_count++].p = p;
    return true;
}

/* The user's finger closure now: copying the newest pose sent to the hand. */
static double user_closure(unsigned f)
{
    if (ms_now() >= user_moves_ms) { return user_spot[ms_now() >= user_moves_ms + 3000U]; }
    for (unsigned i = packet_count; i-- > 0U;) {
        if (packets[i].p.valid & (1U << f)) { return packets[i].p.closure[f] / (double)FINGER_CLOSED; }
    }
    return 0.0;
}

void glove_adc_init(void) {}
bool glove_adc_read(uint32_t raw[GLOVE_FINGERS])
{
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        double noise = 3.0 * sin(0.37 * (double)now_us + f);
        raw[f] = ms_now() >= fault[f].from_ms && ms_now() < fault[f].to_ms ? fault[f].value
               : (uint32_t)lround(sense(&sensors[f], hand_degrees(user_closure(f))) + noise);
    }
    return true;
}

uint32_t XMC_UART_CH_GetStatusFlag(XMC_USIC_CH_t *uart)
{
    assert(uart == &test_terminal_uart);
    return keys != NULL && keys[keys_used] != '\0' && ms_now() >= key_ms[keys_used] ?
           XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION : 0U;
}
void XMC_UART_CH_ClearStatusFlag(XMC_USIC_CH_t *uart, uint32_t flags) { (void)uart; (void)flags; }
uint16_t XMC_UART_CH_GetReceivedData(XMC_USIC_CH_t *uart) { (void)uart; return (uint16_t)keys[keys_used++]; }
void XMC_UART_CH_Transmit(XMC_USIC_CH_t *uart, uint16_t data) { (void)uart; (void)data; assert(0); }

static void run(uint32_t until_ms)
{
    now_us = 0;
    end_us = (uint64_t)until_ms * 1000U;
    packet_count = keys_used = 0;
    output_length = 0;
    output[0] = '\0';
    finger_parser_reset(&parser);
    if (setjmp(finished) == 0) { glove_run(); }
    keys = NULL;
}

/* All packets in [from, to) have these valid bits and closures within tol of
   closure[f] (per mille) for the valid fingers. */
static bool each_near(uint32_t from, uint32_t to, uint8_t valid, const double closure[GLOVE_FINGERS], unsigned tol)
{
    unsigned n = 0;
    for (unsigned i = 0; i < packet_count; i++) {
        if (packets[i].t < from || packets[i].t >= to) { continue; }
        if (packets[i].p.valid != valid) { return false; }
        for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
            if ((valid & (1U << f)) && abs((int)packets[i].p.closure[f] - (int)lround(closure[f] * FINGER_CLOSED)) > (int)tol) {
                return false;
            }
        }
        n++;
    }
    return n > 0U;
}

/* The same closure for every finger. */
static bool all_near(uint32_t from, uint32_t to, uint8_t valid, double closure, unsigned tol)
{
    const double each[GLOVE_FINGERS] = { closure, closure, closure, closure, closure };
    return each_near(from, to, valid, each, tol);
}

/* c, then Enter for each pose every 1.5 s, then Enter to follow. Returns when following starts. */
static uint32_t calibrate_and_follow(void)
{
    static char list[FLEX_CAL_POINTS + 3U];
    list[0] = 'c';
    memset(&list[1], '\r', FLEX_CAL_POINTS + 1U);
    list[FLEX_CAL_POINTS + 2U] = '\0';
    keys = list;
    for (unsigned i = 0; i < FLEX_CAL_POINTS + 2U; i++) { key_ms[i] = 1000U + 1500U * i; }
    return key_ms[FLEX_CAL_POINTS + 1U];
}

int main(void)
{
    /* Packets every 50 ms; nothing valid before calibrating. */
    run(3000);
    assert(packet_count >= 58U && packet_count <= 60U);
    for (unsigned i = 1; i < packet_count; i++) {
        assert(packets[i].t - packets[i - 1U].t == 50U && packets[i].p.seq == (uint8_t)(packets[i - 1U].p.seq + 1U));
        assert(packets[i].p.valid == 0U);
    }
    assert(strstr(output, "Not calibrated. c = calibrate, 1-5 = calibrate one finger (1 thumb .. 5 pinky), s = stop") && strstr(output, "press c to calibrate"));

    /* Enter before calibrating says so. */
    keys = "\r";
    key_ms[0] = 500;
    run(1000);
    assert(strstr(output, "Not calibrated yet: press c to calibrate."));

    /* Calibrate, then follow. */
    const uint32_t follow_ms = calibrate_and_follow();
    user_moves_ms = follow_ms;
    user_spot[0] = 0.3;
    user_spot[1] = 0.8;
    run(follow_ms + 6000U);
    for (unsigned i = 0; i < FLEX_CAL_POINTS; i++) {
        /* To the first pose after c (key 0), to the next after the Enter (key i) that saves pose i - 1. */
        assert(all_near(key_ms[i] + 700U, key_ms[i + 1U], FINGER_ALL_VALID, glove_cal_closure(i), 0));
    }
    assert(all_near(key_ms[FLEX_CAL_POINTS] + 700U, follow_ms, 0, 0.0, FINGER_CLOSED));   /* holds until Enter */
    assert(all_near(follow_ms + 600U, follow_ms + 3000U, FINGER_ALL_VALID, 0.3, 60));
    assert(all_near(follow_ms + 3600U, follow_ms + 6000U, FINGER_ALL_VALID, 0.8, 60));
    assert(strstr(output, "Calibration: the hand closes all five fingers in 7 steps, then opens them the same way (14 poses)."));
    assert(strstr(output, "Pose 1 of 14: hand 0% closed (closing). When it stops, bend your fingers to match"));
    assert(strstr(output, "Pose 7 of 14: hand 100% closed (closing).") && strstr(output, "Pose 14 of 14: hand 0% closed (opening)."));
    assert(strstr(output, "Saved. The sensors varied by ") && strstr(output, "Calibrated:\n  thumb  typical error "));
    assert(strstr(output, "-> calibrating, hand at pose 2 of 14 (17% closed)"));
    assert(strstr(output, "Following: the hand copies your fingers.") && strstr(output, "-> hand closed % T"));
    assert(!strstr(output, "Redo it") && !strstr(output, "failed") && !strstr(output, "not calibrated"));

    /* The printed line gives back the same curves. */
    const char *line = strstr(output, "#define FLEX_CALIBRATION {");
    assert(line != NULL);
    const char *at = line + strlen("#define FLEX_CALIBRATION");
    float saved[GLOVE_FINGERS][6];
    for (unsigned i = 0; i < 6U * GLOVE_FINGERS; i++) {
        while (*at == ' ' || *at == '{' || *at == ',' || *at == '}') { at++; }
        char *end;
        saved[i / 6U][i % 6U] = strtof(at, &end);
        assert(end != at);
        at = end;
    }
    while (*at == ' ' || *at == '}') { at++; }
    assert(*at == '\n');
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        flex_model_t m = { saved[f][0] != 0.0f, saved[f][1], saved[f][2], saved[f][3], saved[f][4], saved[f][5] };
        assert(m.valid);
        for (unsigned i = 0; i <= 10U; i++) {
            double c = i / 10.0;
            assert(fabsf(flex_closure(&m, sense(&sensors[f], hand_degrees(c))) - (float)c) < 0.06f);
        }
    }

    /* The index sensor's lead connects only before pose 12: the status line names it
       while it reads 0, and its readings are shown because they fit no curve. */
    set_fault(1, 0, key_ms[11] + 700U, 5);     /* until after pose 11 is saved */
    calibrate_and_follow();
    run(follow_ms + 3000U);
    set_fault(1, 0, 0, 0);
    assert(strstr(output, "[index read 0: loose wire?]"));
    assert(strstr(output, "  index  not calibrated: its sensor read 0 or 4095 at poses 1 2 3 4 5 6 7 8 9 10 11 "
                          "(loose wire?)\n"));
    assert(strstr(output, "  pinky  typical error ") && strstr(output, "\nTo calibrate one finger again, fix its "
                          "sensor and press its number: 1 thumb, 2 index, 3 middle, 4 ring, 5 pinky.\n"));
    assert(strstr(output, "Saved, but the index sensor read 0 or 4095 (loose wire?), so this pose cannot be "
                          "used for it: it would keep its previous calibration. Fix it and press b to redo the pose."));
    assert(all_near(follow_ms + 600U, follow_ms + 3000U, FINGER_ALL_VALID & ~(1U << 1), 0.3, 60));
    assert(strstr(output, " I-- "));

    /* A finger moving while a pose is saved is named. */
    set_fault(2, 0, key_ms[3] + 250U, 1500);   /* until partway through saving pose 3 */
    calibrate_and_follow();
    run(key_ms[4]);
    set_fault(2, 0, 0, 0);
    assert(strstr(output, "Saved, but the middle sensor varied by "));
    assert(strstr(output, " counts: the finger moved or a wire is loose. Press b to redo it."));

    /* The ring finger's sensor unplugged: the others calibrate, the hand holds the ring finger. */
    set_fault(3, 0, UINT32_MAX, 3000);
    calibrate_and_follow();
    run(follow_ms + 3000U);
    assert(strstr(output, "  ring   not calibrated: its reading changed only 0 counts, staying near 3000 "
                          "(sensor missing or loose?)"));
    assert(!strstr(output, "loose wire?]"));
    assert(strstr(output, " { 0, 0, 0, 0, 0, 0 }, { 1, "));
    assert(all_near(follow_ms + 600U, follow_ms + 3000U, FINGER_ALL_VALID & ~(1U << 3), 0.3, 60));
    assert(strstr(output, " R-- "));
    set_fault(3, 0, 0, 0);

    /* Calibrating again with the thumb stuck and the index lead off: both keep
       their curves from the first calibration. The index is not sent while its
       lead is off, then follows again. */
    static char twice[2U * FLEX_CAL_POINTS + 4U];
    twice[0] = twice[FLEX_CAL_POINTS + 1U] = 'c';
    memset(&twice[1], '\r', FLEX_CAL_POINTS);
    memset(&twice[FLEX_CAL_POINTS + 2U], '\r', FLEX_CAL_POINTS + 1U);
    twice[2U * FLEX_CAL_POINTS + 3U] = '\0';
    keys = twice;
    for (unsigned i = 0; i < 2U * FLEX_CAL_POINTS + 3U; i++) { key_ms[i] = 1000U + 1500U * i; }
    const uint32_t second = key_ms[FLEX_CAL_POINTS + 1U], again_ms = key_ms[2U * FLEX_CAL_POINTS + 2U];
    set_fault(0, second, UINT32_MAX, 3000);
    set_fault(1, second, again_ms + 3000U, 5);
    user_moves_ms = again_ms;
    run(again_ms + 6000U);
    set_fault(0, 0, 0, 0);
    set_fault(1, 0, 0, 0);
    user_moves_ms = follow_ms;
    assert(strstr(output, "  thumb  kept its previous calibration: its reading changed only 0 counts, "
                          "staying near 3000 (sensor missing or loose?)"));
    assert(strstr(output, "  index  kept its previous calibration: its sensor read 0 or 4095 at every pose "
                          "(loose wire?)"));
    /* The stuck thumb reads past its open end: open. */
    const double lead_off[GLOVE_FINGERS] = { 0.0, 0.0, 0.3, 0.3, 0.3 };
    const double lead_on[GLOVE_FINGERS] = { 0.0, 0.8, 0.8, 0.8, 0.8 };
    assert(each_near(again_ms + 600U, again_ms + 3000U, FINGER_ALL_VALID & ~(1U << 1), lead_off, 60));
    assert(each_near(again_ms + 3600U, again_ms + 6000U, FINGER_ALL_VALID, lead_on, 60));
    assert(strstr(output, "[index read 0: loose wire?]  -> hand closed % T0 I-- M"));

    /* Calibrating the middle finger alone: only it moves, the hand holds the
       others, and only its curve changes. */
    twice[FLEX_CAL_POINTS + 1U] = '3';
    keys = twice;
    for (unsigned i = 0; i < 2U * FLEX_CAL_POINTS + 3U; i++) { key_ms[i] = 1000U + 1500U * i; }
    user_moves_ms = again_ms;
    run(again_ms + 6000U);
    user_moves_ms = follow_ms;
    /* Valid bits: the middle finger only, until the last pose is saved. */
    assert(each_near(second + 700U, key_ms[2U * FLEX_CAL_POINTS + 1U], 1U << 2, lead_on, 1000));
    assert(all_near(again_ms + 3600U, again_ms + 6000U, FINGER_ALL_VALID, 0.8, 60));
    assert(strstr(output, "Calibrating the middle finger only: the hand closes it in 7 steps"));
    assert(strstr(output, "bend your middle finger to match, hold still"));
    assert(strstr(output, "-> calibrating the middle, hand at pose 2 of 14"));
    const char *alone = strstr(output, "Calibrating the middle finger only");
    assert(alone && strstr(alone, "Calibrated:\n  middle typical error ") && !strstr(alone, "  thumb  typical"));

    /* All unplugged: calibration fails. */
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) { set_fault(f, 0, UINT32_MAX, 3000); }
    calibrate_and_follow();
    run(key_ms[FLEX_CAL_POINTS] + 1000U);
    assert(strstr(output, "Calibration failed: no finger could be calibrated.") &&
           strstr(output, "Check the sensor wiring (P14.0..P14.4)"));

    printf("PASS: glove loop sends every 50 ms, calibrates with c and Enter, follows, prints a working "
           "calibration line, handles unplugged sensors, keeps their curves and holds a lead that is off\n");
    return 0;
}
