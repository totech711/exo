/*
 * Host test: roll with the band order (TRACK_BAND_ORDER). The band balls are
 * taken as evenly spaced in that order, so one angle is learned for the band.
 * Build like camera/Makefile does for our band: colors S1 S2 S4 S5 S6, knuckle
 * balls S7 (top) and S3 (bottom), order S2 S5 S1 S6 S4 (orange, cyan, red, blue,
 * green), and once more with -DTRACK_ORIENT_CALIBRATION set to a calibration
 * saved before the order was set.
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "hand_track.h"

#if TRACK_BAND_ORDER != 25164
#error "build with -DTRACK_BAND_ORDER=25164 (and colors S1 S2 S4 S5 S6, knuckles S7 and S3)"
#endif

static const unsigned order[5] = { 2, 5, 1, 6, 4 };     /* around the band */
#define BLUE 6U

static double wrap(double degrees) { return degrees - 360.0 * floor((degrees + 180.0) / 360.0); }

/* Ball angle palm down for the k-th ball of the order. */
static double true_deg(double start, double way, unsigned k) { return wrap(start + way * 72.0 * k); }

/* What the orientation poses measure for a band at start, going way round,
   turning gain degrees per degree of roll; balls in hide are never seen; each
   ball's angle off by off[k] degrees (an unevenly placed ball). */
static void measure(double start, double way, double gain, unsigned hide, const double off[5],
                    track_orient_raw_t pose[TRACK_ORIENT_POSES])
{
    memset(pose, 0, sizeof(track_orient_raw_t) * TRACK_ORIENT_POSES);
    for (unsigned p = 0; p < TRACK_ORIENT_POSES; p++) {
        float roll, pitch;
        track_orient_pose(p, &roll, &pitch);
        if (pitch != 0.0f) { continue; }
        for (unsigned k = 0; k < 5U; k++) {
            const unsigned s = order[k] - 1U;
            if (hide & (1U << s)) { continue; }
            pose[p].wrist |= (uint8_t)(1U << s);
            pose[p].ball_deg[s] = (float)wrap(true_deg(start, way, k) + (off ? off[k] : 0.0) + gain * roll);
        }
    }
}

static void assert_even(const track_orient_cal_t *cal, double start, double way, double tolerance)
{
    for (unsigned k = 0; k < 5U; k++) {
        const float got = cal->ball_deg[order[k] - 1U];
        assert(got != TRACK_ORIENT_UNKNOWN);
        assert(fabs(wrap(got - true_deg(start, way, k))) < tolerance);
    }
    assert(track_orient_in_band_order(cal));
}

/* Roll when the camera sees only ball sig, with the hand turned roll degrees. */
static float roll_from(const track_orient_cal_t *cal, unsigned sig, double start, double way, double gain,
                       double roll)
{
    unsigned k = 0;
    while (order[k] != sig) { k++; }
    track_orient_raw_t raw;
    memset(&raw, 0, sizeof(raw));
    raw.wrist = (uint8_t)(1U << (sig - 1U));
    raw.ball_deg[sig - 1U] = (float)wrap(true_deg(start, way, k) + gain * roll);
    float got;
    assert(track_orient_roll(cal, &raw, &got));
    return got;
}

static void test_fit(void)
{
    /* Either way round, blue (under the wrist) never seen: all five come out
       evenly spaced, blue included, and blue alone gives the roll. */
    for (int w = -1; w <= 1; w += 2) {
        track_orient_raw_t pose[TRACK_ORIENT_POSES];
        measure(35.0, w, 1.15, 1U << (BLUE - 1U), NULL, pose);
        track_orient_cal_t cal;
        track_orient_result_t fit;
        assert(track_orient_fit(pose, &cal, &fit));
        assert(fabsf(cal.roll_gain - 1.15f) < 0.01f && fit.roll.rms < 0.1f);
        assert_even(&cal, 35.0, w, 0.1);
        assert(fabsf(roll_from(&cal, BLUE, 35.0, w, 1.15, 60.0) - 60.0f) < 0.2f);
    }

    /* Cyan placed 25 degrees off: still evenly spaced; the typical error
       reported includes cyan's offset. */
    const double off[5] = { 0, 25, 0, 0, 0 };
    track_orient_raw_t pose[TRACK_ORIENT_POSES];
    measure(35.0, -1.0, 1.15, 0U, off, pose);
    track_orient_cal_t cal;
    track_orient_result_t fit;
    assert(track_orient_fit(pose, &cal, &fit));
    assert_even(&cal, 35.0 + 25.0 / 5.0, -1.0, 0.1);
    assert(fit.roll.rms > 5.0f && fit.roll.rms < 15.0f);

    /* A wrong order (the balls really go orange, red, cyan, blue, green): the
       learned angles do not fit it, so each ball keeps its own. */
    const double swapped[5] = { 0, 72, -72, 0, 0 };
    measure(35.0, -1.0, 1.15, 0U, swapped, pose);
    assert(track_orient_fit(pose, &cal, &fit));
    assert(!track_orient_in_band_order(&cal));
    assert(fabsf((float)wrap(cal.ball_deg[5 - 1] - true_deg(35.0, -1.0, 1) - 72.0)) < 0.1f);
    assert(fit.roll.rms < 0.1f);
}

static void test_noise(void)
{
    /* Each ball's angle learned with 8 degrees of noise: the evenly spaced ones
       are closer to where the balls are. */
    unsigned seed = 99U;
    double before = 0.0, after = 0.0;
    for (int trial = 0; trial < 200; trial++) {
        track_orient_cal_t cal;
        memset(&cal, 0, sizeof(cal));
        cal.roll_gain = 1.0f;
        for (unsigned c = 0; c < TRACK_ORIENT_SIGS; c++) { cal.ball_deg[c] = TRACK_ORIENT_UNKNOWN; }
        const double start = trial * 7.0;
        for (unsigned k = 0; k < 5U; k++) {
            double g = 0.0;
            for (int i = 0; i < 12; i++) {
                seed = seed * 1103515245U + 12345U;
                g += (double)((seed >> 8) & 0xFFFFU) / 65536.0;
            }
            cal.ball_deg[order[k] - 1U] = (float)wrap(true_deg(start, 1.0, k) + 8.0 * (g - 6.0));
            const double e = wrap(cal.ball_deg[order[k] - 1U] - true_deg(start, 1.0, k));
            before += e * e;
        }
        float spread;
        assert(track_orient_use_band_order(&cal, NULL, &spread));
        assert(spread > 0.0f);
        for (unsigned k = 0; k < 5U; k++) {
            const double e = wrap(cal.ball_deg[order[k] - 1U] - true_deg(start, 1.0, k));
            after += e * e;
        }
    }
    before = sqrt(before / 1000.0);
    after = sqrt(after / 1000.0);
    printf("  each ball learned with 8 degree noise: %.1f degrees off, evenly spaced %.1f\n", before, after);
    assert(after < 0.6 * before);
}

static void test_not_used(void)
{
    track_orient_cal_t cal;
    memset(&cal, 0, sizeof(cal));
    for (unsigned c = 0; c < TRACK_ORIENT_SIGS; c++) { cal.ball_deg[c] = TRACK_ORIENT_UNKNOWN; }
    float spread;

    /* Roll not calibrated */
    cal.ball_deg[1] = 10.0f;
    cal.ball_deg[4] = -60.0f;
    assert(!track_orient_use_band_order(&cal, NULL, &spread) && !track_orient_in_band_order(&cal));

    /* Only one band ball learned: which way round is not known */
    cal.roll_gain = 1.0f;
    cal.ball_deg[4] = TRACK_ORIENT_UNKNOWN;
    assert(!track_orient_use_band_order(&cal, NULL, &spread));
    assert(cal.ball_deg[1] == 10.0f && cal.ball_deg[0] == TRACK_ORIENT_UNKNOWN);

    /* A ball that counts for nothing is left out */
    cal.ball_deg[4] = -60.0f;
    const unsigned weight[TRACK_ORIENT_SIGS] = { 0, 3, 0, 0, 0, 0, 0 };
    assert(!track_orient_use_band_order(&cal, weight, &spread));
}

/* Our 03:28 calibration, saved before the order was set: orange 27, cyan -6,
   red -129, green 104, blue not learned. */
#define SAVED_0328 { 1.15958011, -128.786148, 27.0539322, 1000, 104.236618, -5.7797761, 1000, 1000, \
    0.604937196, 37.1936111, -34.4553452, 14.1452761, 29.6166954, 51.9114494 }

static void check_saved(const track_orient_cal_t *o)
{
    /* Evenly spaced, going down the order, orange at about 35: blue under the
       wrist and the middle of orange and cyan straight up. */
    assert_even(o, 35.0, -1.0, 1.0);
    assert(fabs(wrap(0.5 * (o->ball_deg[2 - 1] + o->ball_deg[5 - 1]))) < 2.0);
    assert(fabsf(fabsf(o->ball_deg[BLUE - 1U]) - 180.0f) < 3.0f);
    /* Everything else as saved */
    assert(o->roll_gain == 1.15958011f && o->pitch_gain == 0.604937196f);
    assert(o->top_deg == 37.1936111f && o->bottom_deg == -34.4553452f);
    assert(o->ball_deg[3 - 1] == TRACK_ORIENT_UNKNOWN && o->ball_deg[7 - 1] == TRACK_ORIENT_UNKNOWN);
}

static void test_loading(void)
{
    track_state_t s;
    track_init(&s);
    s.cal.valid = true;
    track_orient_cal_t saved;
    assert(track_parse_orientation("#define TRACK_ORIENT_CALIBRATION { 1.15958011, -128.786148, 27.0539322, "
                                   "1000, 104.236618, -5.7797761, 1000, 1000, 0.604937196, 37.1936111, "
                                   "-34.4553452, 14.1452761, 29.6166954, 51.9114494 }", &saved));
    assert(saved.ball_deg[2 - 1] == 27.0539322f);     /* parsing reads it as saved */
    assert(track_load_orientation(&s, &saved));
    check_saved(&s.orient);
    printf("  03:28 calibration: orange %.0f, cyan %.0f, red %.0f, blue %.0f, green %.0f degrees\n",
           (double)s.orient.ball_deg[1], (double)s.orient.ball_deg[4], (double)s.orient.ball_deg[0],
           (double)s.orient.ball_deg[5], (double)s.orient.ball_deg[3]);

    /* Saving it again and loading that gives the same */
    track_orient_cal_t again = s.orient;
    assert(track_load_orientation(&s, &again));
    for (unsigned c = 0; c < TRACK_ORIENT_SIGS; c++) { assert(fabsf(s.orient.ball_deg[c] - again.ball_deg[c]) < 0.01f); }
}

int main(void)
{
    test_fit();
    test_noise();
    test_not_used();
    test_loading();
    printf("PASS: roll with the band order: evenly spaced either way round, a ball never seen, an uneven "
           "ball, a wrong order, noise, too few balls, loading an older calibration\n");
#ifdef TRACK_ORIENT_CALIBRATION
    static const float saved[] = SAVED_0328;
    static const float built[] = TRACK_ORIENT_CALIBRATION;
    assert(sizeof(saved) == sizeof(built) && memcmp(saved, built, sizeof(saved)) == 0);
    track_state_t s;
    track_init(&s);
    check_saved(&s.orient);
    printf("PASS: a calibration built in from before the band order is evenly spaced at startup\n");
#endif
    return 0;
}
