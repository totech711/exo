#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "glove_track.h"

#ifndef FLEX_CALIBRATION
/* Simulated glove: each flex sensor's resistance rises a little unevenly with
   bend and is read through a voltage divider (4095 = supply). The hand's finger
   bends unevenly with its servo travel, and the user matches it by eye. */

typedef struct { double r0, k, curve, rf, hysteresis; } sensor_t;

static const sensor_t sensors[GLOVE_FINGERS] = {
    { 30e3, 1.5, 1.10, 47e3, 0.04 },    /* thumb */
    { 25e3, 1.8, 1.15, 47e3, 0.04 },
    { 27e3, 2.2, 1.05, 33e3, 0.03 },
    { 24e3, 1.6, 1.20, 10e3, 0.05 },    /* divider resistor much smaller: a different curve */
    { 26e3, 1.9, 1.10, 47e3, 0.04 },
};

static uint32_t seed = 4321U;
static double uniform(void)
{
    seed = seed * 1664525U + 1013904223U;
    return ((seed >> 8) + 0.5) / 16777216.0;
}
static double gauss(void) { return sqrt(-2.0 * log(uniform())) * cos(2.0 * M_PI * uniform()); }

/* direction: +1 bending, -1 straightening, 0 in between. */
static float sense(const sensor_t *s, double degrees, int direction)
{
    double t = degrees / 90.0;
    double r = s->r0 * (1.0 + s->k * copysign(pow(fabs(t), s->curve), t)) * (1.0 + direction * s->hysteresis / 2.0);
    return (float)(4095.0 * s->rf / (s->rf + r));
}

static double hand_degrees(double closure) { return 90.0 * (closure + 0.15 * sin(M_PI * closure)); }

static void test_fit(void)
{
    flex_model_t m;
    float reading[40], closure[40];

    /* A plain divider with an even sensor and an even hand: exact. */
    const sensor_t even = { 25e3, 2.0, 1.0, 47e3, 0.0 };
    for (unsigned i = 0; i < 7U; i++) {
        closure[i] = (float)i / 6.0f;
        reading[i] = sense(&even, 90.0 * closure[i], 0);
    }
    assert(flex_fit(reading, closure, 7U, &m) && m.valid);
    for (unsigned i = 0; i <= 100U; i++) {
        double c = i / 100.0;
        assert(fabsf(flex_closure(&m, sense(&even, 90.0 * c, 0)) - (float)c) < 0.002f);
    }

    /* Each test sensor, with noise, hysteresis and the uneven hand: a few percent,
       and always one way (no turning back). */
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        unsigned n = 0;
        for (int dir = 1; dir >= -1; dir -= 2) {
            for (unsigned i = 0; i < 7U; i++) {
                double c = (dir > 0 ? i : 6U - i) / 6.0;
                closure[n] = (float)c;
                reading[n++] = sense(&sensors[f], hand_degrees(c) + 3.0 * gauss(), dir) + (float)(2.0 * gauss());
            }
        }
        assert(flex_fit(reading, closure, n, &m));
        float sum = 0.0f, worst = 0.0f, last = flex_closure(&m, sense(&sensors[f], 0.0, 0));
        int direction = 0;
        for (unsigned i = 0; i <= 100U; i++) {
            double c = i / 100.0;
            float x = sense(&sensors[f], hand_degrees(c), 0), e = fabsf(flex_closure(&m, x) - (float)c);
            sum += e * e;
            worst = fmaxf(worst, e);
            float now = flex_closure(&m, x);
            if (now != last) {
                int d = now > last ? 1 : -1;
                assert(direction == 0 || d == direction);
                direction = d;
            }
            last = now;
        }
        assert(sqrtf(sum / 101.0f) < 0.05f && worst < 0.10f);
    }

    /* Rejected: too few points, no change, a pole among the readings. */
    assert(!flex_fit(reading, closure, 2U, &m) && !m.valid);
    const float flat[4] = { 2000, 2000, 2000, 2000 }, c4[4] = { 0, 0.3f, 0.6f, 1 };
    assert(!flex_fit(flat, c4, 4U, &m));
    const float sharp_x[6] = { 1000, 1250, 1500, 1750, 1950, 2000 };
    const float sharp_c[6] = { 0.0f, 0.01f, 0.02f, 0.05f, 0.5f, 1.0f };
    assert(!flex_fit(sharp_x, sharp_c, 6U, &m));

    /* Readings past the calibrated range give the end values, not nonsense. */
    for (unsigned i = 0; i < 7U; i++) {
        closure[i] = (float)i / 6.0f;
        reading[i] = sense(&sensors[1], hand_degrees(closure[i]), 0);
    }
    assert(flex_fit(reading, closure, 7U, &m));
    assert(flex_closure(&m, 4095.0f) == 0.0f && flex_closure(&m, 0.0f) == 1.0f);
}

/* ---- Calibration steps ---- */

static bool connected[GLOVE_FINGERS] = { true, true, true, true, true };
static bool broken[GLOVE_FINGERS];      /* reads anything: no curve fits */
static double match_deg = 3.0;
static int stuck_at = -1;       /* at this point the user forgets to bend: fingers stay open */
static bool wire_off[GLOVE_FINGERS];            /* the flex lead is off: reads about 0 */
static unsigned wire_off_before[GLOVE_FINGERS]; /* calibration points before this have the lead off */
static uint8_t wire_off_now;                    /* what the glove loop would pass */
static unsigned dips[GLOVE_FINGERS];            /* the lead is off for this many of every 10 reads */
static unsigned read_count;

static void read_glove(double degrees, int direction, float reading[GLOVE_FINGERS])
{
    wire_off_now = 0;
    read_count++;
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        reading[f] = connected[f] ? sense(&sensors[f], degrees, direction) + (float)(2.0 * gauss())
                                  : 3000.0f + (float)(3.0 * gauss());   /* nothing connected */
        if (broken[f]) { reading[f] = 1000.0f + (float)(fmod(degrees * 97.0 + 13.0, 89.0) * 20.0); }
        if (wire_off[f] || read_count % 10U < dips[f]) {
            reading[f] = 5.0f;
            wire_off_now |= (uint8_t)(1U << f);
        }
    }
}

/* Saves points until something other than "saved" happens. */
static glove_event_t run_points(glove_state_t *s)
{
    finger_packet_t p;
    for (unsigned guard = 0; guard < 4U * FLEX_CAL_POINTS; guard++) {
        float reading[GLOVE_FINGERS];
        double closure = glove_cal_closure(s->point);
        int direction = strcmp(glove_cal_direction(s->point), "closing") == 0 ? 1 : -1;
        double degrees = (int)s->point == stuck_at ? 0.0 : hand_degrees(closure) + match_deg * gauss();
        for (unsigned f = 0; f < GLOVE_FINGERS; f++) { wire_off[f] = s->point < wire_off_before[f]; }

        read_glove(degrees, direction, reading);
        assert(glove_update(s, reading, true, wire_off_now, &p) == GLOVE_EVENT_NONE);
        assert(p.valid == s->cal_fingers);      /* only those move */
        for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
            if (s->cal_fingers & (1U << f)) { assert(p.closure[f] == lround(closure * FINGER_CLOSED)); }
        }

        glove_capture_point(s);
        glove_event_t event;
        unsigned updates = 0;
        do {
            read_glove(degrees, direction, reading);
            event = glove_update(s, reading, true, wire_off_now, &p);
            if (event == GLOVE_EVENT_NONE) { updates++; }
        } while (event == GLOVE_EVENT_NONE);
        assert(updates == FLEX_CAL_SAMPLES - 1U);
        assert(s->spread < 25.0f);
        if (event != GLOVE_EVENT_POINT_SAVED) { return event; }
    }
    assert(0);
    return GLOVE_EVENT_NONE;
}

static void test_steps(void)
{
    glove_state_t s;
    finger_packet_t p;
    float reading[GLOVE_FINGERS];

    glove_init(&s);
    assert(glove_calibrated(&s) == 0U && !glove_follow(&s) && s.mode == GLOVE_WAITING);
    read_glove(0.0, 0, reading);
    glove_update(&s, reading, true, wire_off_now, &p);
    assert(p.valid == 0U);

    /* The poses: open to closed, then back. */
    assert(glove_cal_closure(0) == 0.0f && glove_cal_closure(FLEX_CAL_LEVELS - 1U) == 1.0f);
    assert(glove_cal_closure(FLEX_CAL_LEVELS) == 1.0f && glove_cal_closure(FLEX_CAL_POINTS - 1U) == 0.0f);
    assert(strcmp(glove_cal_direction(1), "closing") == 0 &&
           strcmp(glove_cal_direction(FLEX_CAL_LEVELS + 1U), "opening") == 0);

    /* The hand goes to each pose even if the sensors cannot be read; then the
       point is not saved. Back works except at the first point. */
    glove_start_calibration(&s, FINGER_ALL_VALID);
    assert(!glove_previous_point(&s) && !glove_accept_calibration(&s));
    glove_capture_point(&s);
    glove_event_t event;
    unsigned updates = 0;
    while ((event = glove_update(&s, reading, false, wire_off_now, &p)) == GLOVE_EVENT_NONE) { updates++; }
    assert(event == GLOVE_EVENT_NOT_READ && updates + 1U == FLEX_CAL_MAX_POLLS && s.point == 0U);
    assert(p.valid == FINGER_ALL_VALID && p.closure[0] == 0U);
    glove_capture_point(&s);
    while ((event = glove_update(&s, reading, true, wire_off_now, &p)) == GLOVE_EVENT_NONE) {}
    assert(event == GLOVE_EVENT_POINT_SAVED && s.point == 1U);
    glove_update(&s, reading, true, wire_off_now, &p);
    assert(p.closure[2] == lround(FINGER_CLOSED / (FLEX_CAL_LEVELS - 1.0)));
    assert(glove_previous_point(&s) && s.point == 0U);
    glove_stop(&s);
    assert(s.mode == GLOVE_WAITING && glove_calibrated(&s) == 0U);

    /* All points, with the ring finger's sensor unplugged. */
    connected[3] = false;
    glove_start_calibration(&s, FINGER_ALL_VALID);
    event = run_points(&s);
    assert(event == GLOVE_EVENT_DONE && s.mode == GLOVE_WAITING);
    assert(glove_calibrated(&s) == (FINGER_ALL_VALID & ~(1U << 3)));
    assert(s.fit[3] == GLOVE_FIT_NO_SENSOR && fabsf(s.span[3]) < FLEX_MIN_SPAN);
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        if (f == 3U) { continue; }
        assert(s.fit[f] == GLOVE_FIT_OK && s.rms[f] < 0.07f && s.worst[f] <= FLEX_CAL_BAD && fabsf(s.span[f]) > 300.0f);
    }
    glove_update(&s, reading, true, wire_off_now, &p);
    assert(p.valid == 0U);
    glove_state_t good = s;

    /* Following: the first reading is used as it is, then smoothed. The ring
       finger is not sent (the hand holds it). */
    assert(glove_follow(&s) && s.mode == GLOVE_FOLLOWING);
    read_glove(hand_degrees(0.3), 0, reading);
    glove_update(&s, reading, true, wire_off_now, &p);
    assert(p.valid == (FINGER_ALL_VALID & ~(1U << 3)));
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        if (f != 3U) { assert(abs((int)p.closure[f] - 300) < 60); }
    }
    float before[GLOVE_FINGERS];
    memcpy(before, s.closure, sizeof(before));
    read_glove(hand_degrees(0.8), 0, reading);
    glove_update(&s, reading, true, wire_off_now, &p);
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        if (f == 3U) { continue; }
        float target = flex_closure(&s.model[f], reading[f]);
        assert(fabsf(s.closure[f] - (before[f] + (float)FLEX_EMA_ALPHA * (target - before[f]))) < 1e-5f);
    }
    for (unsigned i = 0; i < 30U; i++) { glove_update(&s, reading, true, wire_off_now, &p); }
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        if (f != 3U) { assert(abs((int)p.closure[f] - 800) < 60); }
    }
    /* Past fully open and closed: limited. */
    read_glove(-30.0, 0, reading);
    for (unsigned i = 0; i < 30U; i++) { glove_update(&s, reading, true, wire_off_now, &p); }
    assert(p.closure[1] == 0U);
    read_glove(150.0, 0, reading);
    for (unsigned i = 0; i < 30U; i++) { glove_update(&s, reading, true, wire_off_now, &p); }
    assert(p.closure[1] == FINGER_CLOSED);
    /* No new readings: the hand holds. */
    glove_update(&s, reading, false, wire_off_now, &p);
    assert(p.valid == 0U);

    /* Stopping a new calibration keeps the old one. */
    glove_start_calibration(&s, FINGER_ALL_VALID);
    glove_stop(&s);
    assert(memcmp(s.model, good.model, sizeof(s.model)) == 0);

    /* Forgetting to bend at a pose halfway: that pose is redone, then the
       calibration is used. */
    const unsigned middle = FLEX_CAL_LEVELS / 2U;
    connected[3] = true;
    stuck_at = (int)middle;
    glove_start_calibration(&s, FINGER_ALL_VALID);
    event = run_points(&s);
    /* With few poses every finger's fit fails; leaving each pose out finds it. */
    assert(event == GLOVE_EVENT_REDO && s.point == middle && s.redo);
    assert(s.has_fitted ? s.error[middle] > FLEX_CAL_BAD : s.fit[s.bad_finger] == GLOVE_FIT_FAILED);
    assert(!glove_previous_point(&s) && s.mode == GLOVE_CALIBRATING);
    stuck_at = -1;
    event = run_points(&s);
    assert(event == GLOVE_EVENT_DONE && glove_calibrated(&s) == FINGER_ALL_VALID);

    /* ...or used as it is, if there is a fit to use. */
    stuck_at = (int)middle;
    glove_start_calibration(&s, FINGER_ALL_VALID);
    assert(run_points(&s) == GLOVE_EVENT_REDO);
    if (s.has_fitted) {
        flex_model_t fitted[GLOVE_FINGERS];
        memcpy(fitted, s.fitted, sizeof(fitted));
        assert(glove_accept_calibration(&s) && s.mode == GLOVE_WAITING);
        assert(memcmp(s.model, fitted, sizeof(fitted)) == 0);
    } else {
        assert(!glove_accept_calibration(&s));
        glove_stop(&s);
    }
    stuck_at = -1;

    /* No sensor connected: failed, and the old calibration stays. */
    memcpy(&good, &s, sizeof(s));
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) { connected[f] = false; }
    glove_start_calibration(&s, FINGER_ALL_VALID);
    assert(run_points(&s) == GLOVE_EVENT_FAILED && s.mode == GLOVE_WAITING);
    assert(memcmp(s.model, good.model, sizeof(s.model)) == 0);
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        assert(s.fit[f] == GLOVE_FIT_NO_SENSOR && s.kept[f] == good.model[f].valid);
        connected[f] = true;
    }

    /* A sensor that reads nothing keeps its previous curve: the thumb's stuck at
       one value, the index's lead off for the closing poses. */
    glove_start_calibration(&s, FINGER_ALL_VALID);
    assert(run_points(&s) == GLOVE_EVENT_DONE && glove_calibrated(&s) == FINGER_ALL_VALID);
    memcpy(&good, &s, sizeof(s));
    connected[0] = false;
    wire_off_before[1] = FLEX_CAL_LEVELS;
    glove_start_calibration(&s, FINGER_ALL_VALID);
    event = run_points(&s);
    for (unsigned guard = 0; event == GLOVE_EVENT_REDO && guard < 3U; guard++) { event = run_points(&s); }
    assert(event == GLOVE_EVENT_DONE && glove_calibrated(&s) == FINGER_ALL_VALID);
    assert(s.fit[0] == GLOVE_FIT_NO_SENSOR && s.kept[0]);
    assert(s.fit[1] == GLOVE_FIT_WIRE_OFF && s.kept[1]);
    for (unsigned p2 = 0; p2 < FLEX_CAL_POINTS; p2++) { assert(((s.wire_off[p2] >> 1) & 1U) == (p2 < FLEX_CAL_LEVELS)); }
    assert(memcmp(&s.model[0], &good.model[0], 2U * sizeof(s.model[0])) == 0);
    for (unsigned f = 2; f < GLOVE_FINGERS; f++) {
        assert(s.fit[f] == GLOVE_FIT_OK && !s.kept[f] && memcmp(&s.model[f], &good.model[f], sizeof(s.model[f])) != 0);
    }
    connected[0] = true;
    wire_off_before[1] = 0;

    /* Following: a finger whose lead is off is not sent and holds its closure,
       then follows again. */
    assert(glove_follow(&s));
    read_glove(hand_degrees(0.3), 0, reading);
    glove_update(&s, reading, true, wire_off_now, &p);
    assert(p.valid == FINGER_ALL_VALID && abs((int)p.closure[1] - 300) < 60);
    const float index_before = s.closure[1];
    wire_off[1] = true;
    read_glove(hand_degrees(0.8), 0, reading);
    for (unsigned i = 0; i < 5U; i++) { glove_update(&s, reading, true, wire_off_now, &p); }
    assert(p.valid == (FINGER_ALL_VALID & ~(1U << 1)) && s.closure[1] == index_before);
    wire_off[1] = false;
    read_glove(hand_degrees(0.8), 0, reading);
    for (unsigned i = 0; i < 30U; i++) { glove_update(&s, reading, true, wire_off_now, &p); }
    assert(p.valid == FINGER_ALL_VALID && abs((int)p.closure[1] - 800) < 60);
    glove_stop(&s);

    /* A lead that flickers: off for 6 of every 10 reads leaves too few clean
       samples at every pose, so the index keeps its curve however the mixed
       readings would fit. Off for 1 of 10 (at most one sample per pose): that
       sample is left out and the index calibrates normally. */
    memcpy(&good, &s, sizeof(s));
    dips[1] = 6;
    glove_start_calibration(&s, FINGER_ALL_VALID);
    event = run_points(&s);
    for (unsigned guard = 0; event == GLOVE_EVENT_REDO && guard < 3U; guard++) { event = run_points(&s); }
    assert(event == GLOVE_EVENT_DONE && s.fit[1] == GLOVE_FIT_WIRE_OFF && s.kept[1]);
    assert(memcmp(&s.model[1], &good.model[1], sizeof(s.model[1])) == 0);
    dips[1] = 1;
    glove_start_calibration(&s, FINGER_ALL_VALID);
    assert(run_points(&s) == GLOVE_EVENT_DONE && s.fit[1] == GLOVE_FIT_OK && !s.kept[1] && s.rms[1] < 0.07f);
    dips[1] = 0;

    /* One finger: only it moves and gets a new curve; the others keep theirs. */
    memcpy(&good, &s, sizeof(s));
    glove_start_calibration(&s, 1U << 2);
    assert(run_points(&s) == GLOVE_EVENT_DONE && glove_calibrated(&s) == FINGER_ALL_VALID);
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        bool same = memcmp(&s.model[f], &good.model[f], sizeof(s.model[f])) == 0;
        if (f == 2U) { assert(s.fit[f] == GLOVE_FIT_OK && s.rms[f] < 0.07f && !same); }
        else { assert(s.fit[f] == GLOVE_FIT_SKIPPED && same); }
    }
    /* ...with its sensor missing: failed, and its curve stays. */
    memcpy(&good, &s, sizeof(s));
    connected[4] = false;
    glove_start_calibration(&s, 1U << 4);
    assert(run_points(&s) == GLOVE_EVENT_FAILED && s.fit[4] == GLOVE_FIT_NO_SENSOR && s.kept[4]);
    assert(memcmp(s.model, good.model, sizeof(s.model)) == 0);
    connected[4] = true;
    /* Out-of-range bits: all fingers. */
    glove_start_calibration(&s, 0xE0U);
    assert(s.cal_fingers == FINGER_ALL_VALID);
    glove_stop(&s);

    /* A sensor that reads nonsense is left out; the others calibrate. */
    broken[2] = true;
    glove_start_calibration(&s, FINGER_ALL_VALID);
    event = run_points(&s);
    assert(event == GLOVE_EVENT_DONE && s.fit[2] == GLOVE_FIT_FAILED && fabsf(s.span[2]) >= FLEX_MIN_SPAN);
    assert(!s.kept[2]);     /* it read something: its old curve is dropped */
    assert(glove_calibrated(&s) == (FINGER_ALL_VALID & ~(1U << 2)));
    broken[2] = false;

    /* Dropping the calibration. */
    glove_forget_calibration(&s);
    assert(glove_calibrated(&s) == 0U && !glove_follow(&s));

    /* Sloppier matching still calibrates. */
    match_deg = 8.0;
    glove_start_calibration(&s, FINGER_ALL_VALID);
    event = run_points(&s);
    if (event == GLOVE_EVENT_REDO) { assert(glove_accept_calibration(&s)); }
    else { assert(event == GLOVE_EVENT_DONE); }
    assert(glove_calibrated(&s) == FINGER_ALL_VALID);
    match_deg = 3.0;
}

#else
static void test_saved(void)
{
    const float saved[GLOVE_FINGERS][6] = FLEX_CALIBRATION;
    glove_state_t s;
    glove_init(&s);
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        assert(s.model[f].valid == (saved[f][0] != 0.0f && saved[f][5] > 0.0f));   /* no range: not used */
        if (s.model[f].valid) {
            assert(s.model[f].a == saved[f][1] && s.model[f].b == saved[f][2] && s.model[f].d == saved[f][3] &&
                   s.model[f].mid == saved[f][4] && s.model[f].half == saved[f][5]);
        }
    }
    assert(glove_follow(&s));
    printf("PASS: saved flex calibration loads at startup\n");
}
#endif

/* A calibration line, as the board prints it and the terminal sends it to load one. */
#define FINGER_0 "{ 1, 0.5, -0.45, 0.1, 2000, 400 }"
#define FINGERS_1_TO_3 "{ 0, 0, 0, 0, 0, 0 }, { 1, 2.5e-05, -1e+10, 0.3, 1800, 350.5 }, { 1, 0, 0, 0, 0, 0 }"
#define FINGER_4 "{1,0.4,-0.5,0,2500,300}"
#define LOAD "#define FLEX_CALIBRATION { "

static void test_load_line(void)
{
    const char *line = LOAD FINGER_0 ", " FINGERS_1_TO_3 ", " FINGER_4 " }";
    flex_model_t m[GLOVE_FINGERS];
    assert(glove_parse_calibration(line, m));
    assert(m[0].valid && m[0].a == 0.5f && m[0].b == -0.45f && m[0].d == 0.1f && m[0].mid == 2000.0f &&
           m[0].half == 400.0f);
    assert(!m[1].valid && m[2].valid && m[2].a == 2.5e-05f && m[2].b == -1e10f && m[2].half == 350.5f);
    assert(!m[3].valid);            /* no range: not used */
    assert(m[4].valid && m[4].mid == 2500.0f && m[4].half == 300.0f);
    assert(glove_parse_calibration(LOAD FINGER_0 ", " FINGERS_1_TO_3 ", " FINGER_4 " }   ", m));

    /* Anything incomplete or extra changes nothing. */
    const char *bad[] = {
        LOAD FINGER_0 ", " FINGERS_1_TO_3 ", " FINGER_4,                         /* cut off */
        LOAD FINGER_0 ", " FINGERS_1_TO_3 " }",                                  /* four fingers */
        LOAD FINGER_0 ", " FINGERS_1_TO_3 ", " FINGER_4 ", " FINGER_4 " }",      /* six */
        LOAD "{ 1, 0.5, -0.45, 0.1, 2000 }, " FINGERS_1_TO_3 ", " FINGER_4 " }", /* five numbers */
        LOAD "{ 1, 0.5, -0.45, 0.1, 2000, 400, 1 }, " FINGERS_1_TO_3 ", " FINGER_4 " }",
        LOAD "{ 2, 0.5, -0.45, 0.1, 2000, 400 }, " FINGERS_1_TO_3 ", " FINGER_4 " }",   /* valid 0 or 1 */
        LOAD "{ 1, 0.5x, -0.45, 0.1, 2000, 400 }, " FINGERS_1_TO_3 ", " FINGER_4 " }",
        LOAD "{ 1, nan, -0.45, 0.1, 2000, 400 }, " FINGERS_1_TO_3 ", " FINGER_4 " }",
        LOAD FINGER_0 ", " FINGERS_1_TO_3 ", " FINGER_4 " } x",                  /* something after */
        "#define FLEX_CAL { " FINGER_0 ", " FINGERS_1_TO_3 ", " FINGER_4 " }",
        "#calibrate",
        "",
    };
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        m[0].a = 7.0f;
        assert(!glove_parse_calibration(bad[i], m) && m[0].a == 7.0f);
    }

    /* Loading during a calibration ends it; the loaded curves are in use. */
    glove_state_t s;
    glove_init(&s);
    glove_start_calibration(&s, FINGER_ALL_VALID);
    glove_capture_point(&s);
    assert(glove_parse_calibration(line, m));
    glove_set_calibration(&s, m);
    assert(s.mode == GLOVE_WAITING && !s.capturing && glove_calibrated(&s) == 0x15U);
    assert(s.model[2].b == -1e10f);
    assert(glove_follow(&s) && s.mode == GLOVE_FOLLOWING);
    printf("PASS: calibration lines from the terminal load only when complete\n");
}

int main(void)
{
    test_load_line();
#ifdef FLEX_CALIBRATION
    test_saved();
#else
    test_fit();
    test_steps();
    printf("PASS: flex divider curve fit, glove calibration (%u poses), missing sensors keep their curves, "
           "flickering leads, one finger, redo, following, a lead off holds\n",
           FLEX_CAL_POINTS);
#endif
    return 0;
}
