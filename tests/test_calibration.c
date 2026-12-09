#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hand_track.h"

/* Calibration with simulated cameras that are turned (one by 90 degrees),
   tilted, not at 90 degrees to each other and with lens distortion, and a user
   whose hand area is bigger than the arm's, scaled differently per axis and
   turned. */

#ifndef TRACK_CALIBRATION
typedef struct { double c[3], r[3], d[3], f[3], k1; } cam_t;

static double dot(const double *a, const double *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

/* Camera at c looking at t, turned roll degrees about its view direction. */
static cam_t look(double cx, double cy, double cz, double tx, double ty, double tz, double roll, double k1)
{
    cam_t k;
    memset(&k, 0, sizeof(k));
    k.c[0] = cx; k.c[1] = cy; k.c[2] = cz;
    k.f[0] = tx - cx; k.f[1] = ty - cy; k.f[2] = tz - cz;
    double n = sqrt(dot(k.f, k.f));
    for (int i = 0; i < 3; i++) { k.f[i] /= n; }
    double r[3] = { k.f[1], -k.f[0], 0.0 };     /* f x up, with up = +z */
    n = sqrt(dot(r, r));
    for (int i = 0; i < 3; i++) { r[i] /= n; }
    double d[3] = { k.f[1] * r[2] - k.f[2] * r[1], k.f[2] * r[0] - k.f[0] * r[2], k.f[0] * r[1] - k.f[1] * r[0] };
    double t = roll * M_PI / 180.0;
    for (int i = 0; i < 3; i++) {
        k.r[i] = cos(t) * r[i] + sin(t) * d[i];
        k.d[i] = -sin(t) * r[i] + cos(t) * d[i];
    }
    k.k1 = k1;
    return k;
}

static cam_t cams[2];

static void view(int cam, const double hand[3], float px[2])
{
    const cam_t *k = &cams[cam];
    double q[3] = { hand[0] - k->c[0], hand[1] - k->c[1], hand[2] - k->c[2] };
    double z = dot(q, k->f);
    double xn = dot(q, k->r) / z, yn = dot(q, k->d) / z, f = 1.0 + k->k1 * (xn * xn + yn * yn);
    px[0] = (float)(157.5 + 273.7 * xn * f);
    px[1] = (float)(103.5 + 285.7 * yn * f);
    assert(z > 0.0 && px[0] >= 0.0f && px[0] <= 315.0f && px[1] >= 0.0f && px[1] <= 207.0f);
}

/* The user's hand area: the arm's, scaled per axis and turned 10 degrees. */
static void hand_of(const float arm[3], double hand[3])
{
    const double sx = 1.8, sy = 1.4, sz = 1.6, t = 10.0 * M_PI / 180.0;
    double x = sx * (arm[0] - TRACK_HOME_X_MM), y = sy * (arm[1] - TRACK_HOME_Y_MM);
    hand[0] = cos(t) * x - sin(t) * y;
    hand[1] = sin(t) * x + cos(t) * y;
    hand[2] = sz * (arm[2] - TRACK_HOME_Z_MM);
}

static uint32_t seed = 12345U;
static double gauss(void)
{
    seed = seed * 1664525U + 1013904223U;
    double u = ((seed >> 8) + 0.5) / 16777216.0;
    seed = seed * 1664525U + 1013904223U;
    double v = ((seed >> 8) + 0.5) / 16777216.0;
    return sqrt(-2.0 * log(u)) * cos(2.0 * M_PI * v);
}

static float distance(const float a[3], const float b[3])
{
    return sqrtf((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}

/* Fits both cameras to points seen with placement noise (hand mm) and pixel noise. */
static bool fit_points(unsigned count, double place_mm, double pixel_noise, track_calibration_t *cal,
                       float error_mm[], float point[][3], float pa[][2], float pb[][2])
{
    for (unsigned i = 0; i < count; i++) {
        track_cal_target(i, point[i]);
        double hand[3];
        hand_of(point[i], hand);
        for (int k = 0; k < 3; k++) { hand[k] += place_mm * gauss(); }
        view(0, hand, pa[i]);
        view(1, hand, pb[i]);
        for (int k = 0; k < 2; k++) {
            pa[i][k] += (float)(pixel_noise * gauss());
            pb[i][k] += (float)(pixel_noise * gauss());
        }
    }
    return track_fit(point, pa, pb, count, cal, error_mm);
}

/* RMS and largest error over a grid filling the whole tracking range. */
static void range_error(const track_calibration_t *cal, double pixel_noise, float *rms, float *worst)
{
    float sum = 0.0f;
    unsigned n = 0;
    *worst = 0.0f;
    for (int i = 0; i <= 4; i++) {
        for (int j = 0; j <= 4; j++) {
            for (int l = 0; l <= 4; l++) {
                const float arm[3] = { TRACK_X_MIN_MM + (TRACK_X_MAX_MM - TRACK_X_MIN_MM) * i / 4.0f,
                                       TRACK_Y_MIN_MM + (TRACK_Y_MAX_MM - TRACK_Y_MIN_MM) * j / 4.0f,
                                       TRACK_Z_MIN_MM + (TRACK_Z_MAX_MM - TRACK_Z_MIN_MM) * l / 4.0f };
                double hand[3];
                float pixel[2][2], found[3];
                hand_of(arm, hand);
                view(0, hand, pixel[0]);
                view(1, hand, pixel[1]);
                for (int c = 0; c < 2; c++) {
                    for (int k = 0; k < 2; k++) { pixel[c][k] += (float)(pixel_noise * gauss()); }
                }
                assert(track_triangulate(cal, pixel, found, NULL));
                float e = distance(found, arm);
                sum += e * e;
                n++;
                *worst = fmaxf(*worst, e);
            }
        }
    }
    *rms = sqrtf(sum / (float)n);
}

static void test_exact_fit(void)
{
    float point[TRACK_CAL_MAX_POINTS][3], pa[TRACK_CAL_MAX_POINTS][2], pb[TRACK_CAL_MAX_POINTS][2];
    float error_mm[TRACK_CAL_MAX_POINTS], rms, worst;
    track_calibration_t cal;

    /* No noise or distortion: the model is exact. */
    cams[0] = look(650, 60, 160, 0, 0, 0, 90, 0.0);
    cams[1] = look(120, -570, -90, 20, 0, 30, -35, 0.0);
    assert(fit_points(TRACK_CAL_SPOTS, 0.0, 0.0, &cal, error_mm, point, pa, pb) && cal.valid);
    for (unsigned i = 0; i < TRACK_CAL_SPOTS; i++) {
        float px[2];
        assert(track_project(cal.cam[0], point[i], px));
        assert(fabsf(px[0] - pa[i][0]) < 0.01f && fabsf(px[1] - pa[i][1]) < 0.01f);
        assert(error_mm[i] < 0.05f);
    }
    range_error(&cal, 0.0, &rms, &worst);
    assert(worst < 0.1f);

    /* r3 . X is the distance in front of the camera, in arm mm: camera A is
       about 650 mm from the hand area, which is 1.4 to 1.8 times the arm's. */
    const float home[3] = { TRACK_HOME_X_MM, TRACK_HOME_Y_MM, TRACK_HOME_Z_MM };
    float ahead = cal.cam[0][8] * home[0] + cal.cam[0][9] * home[1] + cal.cam[0][10] * home[2] + cal.cam[0][11];
    assert(ahead > 650.0f / 1.8f - 30.0f && ahead < 690.0f / 1.4f);

    /* Pixels that match one place agree; moving camera B's pixel does not. */
    const float arm[3] = { 130.0f, -40.0f, 60.0f };
    double hand[3];
    float pixel[2][2], found[3], mismatch, most = 0.0f;
    hand_of(arm, hand);
    view(0, hand, pixel[0]);
    view(1, hand, pixel[1]);
    assert(track_triangulate(&cal, pixel, found, &mismatch) && distance(found, arm) < 0.05f && mismatch < 0.01f);
    for (int k = 0; k < 2; k++) {
        float moved[2][2] = { { pixel[0][0], pixel[0][1] }, { pixel[1][0], pixel[1][1] } };
        moved[1][k] += 40.0f;
        assert(track_triangulate(&cal, moved, found, &mismatch));
        most = fmaxf(most, mismatch);
    }
    assert(most > TRACK_MISMATCH_WARN_PX);
}

static void test_bad_input(void)
{
    float point[TRACK_CAL_MAX_POINTS][3], pa[TRACK_CAL_MAX_POINTS][2], pb[TRACK_CAL_MAX_POINTS][2];
    float error_mm[TRACK_CAL_MAX_POINTS], matrix[12];
    track_calibration_t cal;
    cams[0] = look(650, 60, 160, 0, 0, 0, 90, 0.0);
    cams[1] = look(120, -570, -90, 20, 0, 30, -35, 0.0);
    assert(fit_points(TRACK_CAL_SPOTS, 0.0, 0.0, &cal, error_mm, point, pa, pb));

    assert(!track_fit_camera(point, pa, TRACK_CAL_MIN_POINTS - 1U, matrix));

    /* All points on one plane (z = home) cannot fix the matrix. */
    float flat[8][3], flat_px[8][2];
    for (unsigned i = 0; i < 8U; i++) {
        flat[i][0] = point[1U + i][0];
        flat[i][1] = point[1U + i][1];
        flat[i][2] = TRACK_HOME_Z_MM;
        double hand[3];
        hand_of(flat[i], hand);
        view(0, hand, flat_px[i]);
    }
    assert(!track_fit_camera(flat, flat_px, 8U, matrix));

    /* Behind the camera. */
    const float behind[3] = { 2000.0f, 0.0f, 43.0f };
    float px[2];
    assert(!track_project(cal.cam[0], behind, px));
}

static void test_noise(void)
{
    float point[TRACK_CAL_MAX_POINTS][3], pa[TRACK_CAL_MAX_POINTS][2], pb[TRACK_CAL_MAX_POINTS][2];
    float error_mm[TRACK_CAL_MAX_POINTS], rms, worst, rms_sum[3] = { 0 };
    track_calibration_t cal;

    /* With lens distortion, 1 px noise and the user's hand off by 5 mm (each
       axis, hand mm) at each point. More points average it out. */
    cams[0] = look(650, 60, 160, 0, 0, 0, 90, -0.15);
    cams[1] = look(120, -570, -90, 20, 0, 30, -35, -0.15);
    const unsigned counts[3] = { TRACK_CAL_SPOTS, 2U * TRACK_CAL_SPOTS, 3U * TRACK_CAL_SPOTS };
    for (unsigned trial = 0; trial < 40U; trial++) {
        for (unsigned c = 0; c < 3U; c++) {
            assert(fit_points(counts[c], 5.0, 1.0, &cal, error_mm, point, pa, pb));
            range_error(&cal, 0.5, &rms, &worst);
            rms_sum[c] += rms / 40.0f;
            assert(worst < 40.0f);
            assert(track_find_bad_point(point, pa, pb, counts[c], true, error_mm, TRACK_CAL_BAD_MM) == counts[c]);
        }
    }
    assert(rms_sum[0] < 6.0f && rms_sum[1] < 4.5f && rms_sum[2] < 4.0f);
    assert(rms_sum[1] < rms_sum[0] && rms_sum[2] < rms_sum[1]);
    printf("  arm error over the range with 5 mm placement errors: %.1f mm (9 points), %.1f mm (18), %.1f mm (27)\n",
           rms_sum[0], rms_sum[1], rms_sum[2]);
}

static void test_bad_point(void)
{
    float point[TRACK_CAL_MAX_POINTS][3], pa[TRACK_CAL_MAX_POINTS][2], pb[TRACK_CAL_MAX_POINTS][2];
    float error_mm[TRACK_CAL_MAX_POINTS];
    track_calibration_t cal;
    cams[0] = look(650, 60, 160, 0, 0, 0, 90, -0.15);
    cams[1] = look(120, -570, -90, 20, 0, 30, -35, -0.15);

    /* The user forgot to move for one point: its pixels are the previous point's. */
    const unsigned count = 2U * TRACK_CAL_SPOTS;
    unsigned found = 0, tries = 0;
    for (unsigned bad = 1; bad < count; bad++) {
        bool fitted = fit_points(count, 5.0, 1.0, &cal, error_mm, point, pa, pb);
        bool fitted_again;
        memcpy(pa[bad], pa[bad - 1U], sizeof(pa[bad]));
        memcpy(pb[bad], pb[bad - 1U], sizeof(pb[bad]));
        fitted_again = track_fit(point, pa, pb, count, &cal, error_mm);
        assert(fitted);
        found += track_find_bad_point(point, pa, pb, count, fitted_again, error_mm, TRACK_CAL_BAD_MM) == bad;
        /* Without a fit, leaving each point out finds it. */
        assert(track_find_bad_point(point, pa, pb, count, false, error_mm, TRACK_CAL_BAD_MM) == bad);
        tries++;
    }
    assert(found >= tries - 1U);
}

/* ---- The calibration steps in hand_track ---- */

static track_cam_point_t seen_by(int cam, const double hand[3])
{
    float px[2];
    view(cam, hand, px);
    return (track_cam_point_t){ true, true, px[0], px[1] };
}

static track_event_t show(track_state_t *s, const double hand[3], track_position_t *p)
{
    return track_update(s, seen_by(0, hand), seen_by(1, hand), p);
}

static bool targets(const track_position_t *p, const float xyz[3])
{
    return (p->flags & TRACK_POS_VALID) != 0U && p->x_mm == lroundf(xyz[0]) &&
           p->y_mm == lroundf(xyz[1]) && p->z_mm == lroundf(xyz[2]);
}

static int forgot_at = -1;      /* point where the user leaves the band at the previous point */
static float last_target[3];

/* Captures points until something other than "saved" happens. */
static track_event_t run_points(track_state_t *s)
{
    track_position_t p;
    for (unsigned guard = 0; guard < 4U * TRACK_CAL_POINTS; guard++) {
        float target[3];
        double hand[3];
        track_cal_target(s->cal_point, target);
        if ((int)s->cal_point == forgot_at) { hand_of(last_target, hand); }
        else { hand_of(target, hand); }
        memcpy(last_target, target, sizeof(target));
        for (int k = 0; k < 3; k++) { hand[k] += 3.0 * gauss(); }

        assert(show(s, hand, &p) == TRACK_EVENT_NONE && targets(&p, target));
        track_capture_point(s);
        track_event_t event;
        unsigned updates = 0;
        while ((event = show(s, hand, &p)) == TRACK_EVENT_NONE) { updates++; }
        assert(updates == TRACK_ORIGIN_SAMPLES - 1U && targets(&p, target));
        assert(s->cal_spread_px < 0.01f);
        if (event != TRACK_EVENT_CAL_POINT_SAVED) { return event; }
    }
    assert(0);
    return TRACK_EVENT_NONE;
}

static void test_steps(void)
{
    track_state_t s;
    track_position_t p;
    cams[0] = look(650, 60, 160, 0, 0, 0, 90, -0.15);
    cams[1] = look(120, -570, -90, 20, 0, 30, -35, -0.15);

    track_init(&s);
    assert(!s.cal.valid && !track_follow(&s) && s.mode == TRACK_WAITING);

    /* The points: home, then the box corners, in every round. */
    const float home[3] = { TRACK_HOME_X_MM, TRACK_HOME_Y_MM, TRACK_HOME_Z_MM };
    float xyz[3];
    track_cal_target(0, xyz);
    assert(distance(xyz, home) == 0.0f && strcmp(track_cal_name(0), "home (middle)") == 0);
    track_cal_target(1, xyz);
    assert(xyz[0] == 137.0f && xyz[1] == 70.0f && xyz[2] == 76.0f && strcmp(track_cal_name(1), "forward, left, up") == 0);
    track_cal_target(TRACK_CAL_SPOTS + 6U, xyz);
    assert(xyz[0] == 97.0f && xyz[1] == -70.0f && xyz[2] == 10.0f && strcmp(track_cal_name(6), "back, right, down") == 0);
    for (unsigned i = 0; i < TRACK_CAL_POINTS; i++) {
        track_cal_target(i, xyz);
        assert(track_in_range((int)xyz[0], (int)xyz[1], (int)xyz[2]));
    }

    /* The arm goes to each point even when the band is not seen. Back works
       except at the first point. */
    track_start_calibration(&s);
    assert(!track_previous_point(&s) && !track_accept_calibration(&s));
    track_cal_target(0, xyz);
    assert(track_update(&s, (track_cam_point_t){ 0 }, (track_cam_point_t){ 0 }, &p) == TRACK_EVENT_NONE);
    assert(targets(&p, xyz) && (p.flags & (TRACK_POS_CAM_A | TRACK_POS_CAM_B)) == 0U);

    /* Not seen by camera B: not saved, and the arm stays. */
    double hand[3];
    hand_of(xyz, hand);
    track_capture_point(&s);
    track_event_t event;
    unsigned updates = 0;
    while ((event = track_update(&s, seen_by(0, hand), (track_cam_point_t){ 0 }, &p)) == TRACK_EVENT_NONE) { updates++; }
    assert(event == TRACK_EVENT_CAL_NOT_SEEN && updates + 1U == TRACK_ORIGIN_MAX_POLLS);
    assert(s.mode == TRACK_CALIBRATING && s.cal_point == 0U && !s.cal_capturing && targets(&p, xyz));

    /* Save one, then go back to it. */
    track_capture_point(&s);
    while ((event = show(&s, hand, &p)) == TRACK_EVENT_NONE) {}
    assert(event == TRACK_EVENT_CAL_POINT_SAVED && s.cal_point == 1U);
    track_cal_target(1, xyz);
    show(&s, hand, &p);
    assert(targets(&p, xyz));
    assert(track_previous_point(&s) && s.cal_point == 0U);

    /* Stopping keeps no calibration. */
    track_stop(&s);
    assert(s.mode == TRACK_WAITING && !s.cal.valid);
    show(&s, hand, &p);
    assert(!(p.flags & TRACK_POS_VALID));

    /* All points. */
    track_start_calibration(&s);
    event = run_points(&s);
    assert(event == TRACK_EVENT_CAL_DONE && s.cal.valid && s.mode == TRACK_WAITING);
    assert(s.cal_rms_mm < 5.0f && s.cal_worst_mm < 12.0f);
    show(&s, hand, &p);
    assert(!(p.flags & TRACK_POS_VALID));
    track_calibration_t good = s.cal;

    /* Following: the first reading is used as it is, then smoothed, and
       limited to the range. */
    assert(track_follow(&s) && s.mode == TRACK_FOLLOWING);
    const float spot1[3] = { 130.0f, -40.0f, 60.0f }, spot2[3] = { 100.0f, 50.0f, 20.0f };
    hand_of(spot1, hand);
    show(&s, hand, &p);
    assert((p.flags & TRACK_POS_VALID) && s.located && s.mismatch_px < 3.0f);
    float now[3] = { s.x, s.y, s.z };
    assert(distance(now, spot1) < 6.0f && distance(&s.hand.x, spot1) < 6.0f);
    hand_of(spot2, hand);
    show(&s, hand, &p);
    for (int k = 0; k < 3; k++) {
        float expected = now[k] + (float)TRACK_EMA_ALPHA * ((&s.hand.x)[k] - now[k]);
        assert(fabsf((&s.x)[k] - expected) < 0.01f);
    }
    for (unsigned i = 0; i < 40U; i++) { show(&s, hand, &p); }
    now[0] = s.x; now[1] = s.y; now[2] = s.z;
    assert(distance(now, spot2) < 6.0f);
    const float far[3] = { 170.0f, 0.0f, -30.0f };
    hand_of(far, hand);
    for (unsigned i = 0; i < 40U; i++) { show(&s, hand, &p); }
    /* 53 mm past the points in x and 40 mm below them: a few mm off sideways. */
    assert(p.x_mm == TRACK_X_MAX_MM && p.z_mm == TRACK_Z_MIN_MM && abs(p.y_mm) <= 8);

    /* A camera that misses the band: the arm goes on with the other one for
       TRACK_ONE_CAM_MS, at the point on that camera's line of sight nearest to
       the last position both cameras gave, then holds. */
    const float before_at[3] = { 117.0f, 30.0f, 50.0f }, moved[3] = { 127.0f, -10.0f, 60.0f };
    hand_of(before_at, hand);
    for (unsigned i = 0; i < 40U; i++) { show(&s, hand, &p); }
    const float before[3] = { s.hand.x, s.hand.y, s.hand.z };
    hand_of(moved, hand);
    const track_cam_point_t a_only = seen_by(0, hand), none = { 0 };
    const unsigned allowed = TRACK_ONE_CAM_MS / TRACK_PERIOD_MS;
    assert(allowed >= 1U);
    for (unsigned i = 0; i < allowed; i++) {
        assert(track_update(&s, a_only, none, &p) == TRACK_EVENT_NONE);
        assert((p.flags & TRACK_POS_VALID) && (p.flags & TRACK_POS_CAM_A) && !(p.flags & TRACK_POS_CAM_B));
        assert(!s.located && s.one_cam == 0 && !(p.flags & (TRACK_POS_ROLL | TRACK_POS_PITCH)));
    }
    float pixel[2];
    assert(track_project(s.cal.cam[0], &s.hand.x, pixel));
    assert(fabsf(pixel[0] - a_only.x) < 0.5f && fabsf(pixel[1] - a_only.y) < 0.5f);   /* on A's line of sight */
    const float gone = distance(&s.hand.x, before), moved_by = distance(moved, before);
    const float missed = distance(&s.hand.x, moved);
    assert(gone <= moved_by + 6.0f);        /* nearest to the last position, up to the calibration error */
    assert(missed < 0.5f * moved_by);       /* most of this move is across A's view */
    printf("  camera B lost: a %.0f mm move followed to within %.0f mm on camera A alone\n", (double)moved_by,
           (double)missed);
    assert(track_update(&s, a_only, none, &p) == TRACK_EVENT_NONE);
    assert(!(p.flags & TRACK_POS_VALID) && (p.flags & TRACK_POS_CAM_A) && !s.located && s.one_cam < 0);

    /* Both again, then B alone: following again, on B. Neither: holds. */
    show(&s, hand, &p);
    assert((p.flags & TRACK_POS_VALID) && s.located && s.one_cam < 0);
    assert(track_update(&s, none, seen_by(1, hand), &p) == TRACK_EVENT_NONE);
    assert((p.flags & TRACK_POS_VALID) && (p.flags & TRACK_POS_CAM_B) && s.one_cam == 1);
    assert(track_update(&s, none, none, &p) == TRACK_EVENT_NONE);
    assert(!(p.flags & TRACK_POS_VALID) && s.one_cam < 0);

    /* Stopped: the last position is forgotten, so following starts on both. */
    track_stop(&s);
    assert(track_follow(&s));
    assert(track_update(&s, a_only, none, &p) == TRACK_EVENT_NONE);
    assert(!(p.flags & TRACK_POS_VALID) && s.one_cam < 0);

    /* Stopping a new calibration keeps the old one. */
    track_start_calibration(&s);
    show(&s, hand, &p);
    track_stop(&s);
    assert(s.cal.valid && memcmp(&s.cal, &good, sizeof(good)) == 0);

    /* A forgotten move: that point is redone, then the calibration is used. */
    forgot_at = 6;
    track_start_calibration(&s);
    event = run_points(&s);
    assert(event == TRACK_EVENT_CAL_REDO && s.cal_point == 6U && s.cal_redo && s.fitted.valid);
    assert(s.cal_error_mm[6] > TRACK_CAL_BAD_MM && s.mode == TRACK_CALIBRATING);
    assert(!track_previous_point(&s));
    forgot_at = -1;
    event = run_points(&s);
    assert(event == TRACK_EVENT_CAL_DONE && s.cal.valid && s.cal_rms_mm < 5.0f);

    /* ...or used as it is. */
    forgot_at = 6;
    track_start_calibration(&s);
    assert(run_points(&s) == TRACK_EVENT_CAL_REDO);
    track_calibration_t fitted = s.fitted;
    assert(track_accept_calibration(&s) && s.mode == TRACK_WAITING && memcmp(&s.cal, &fitted, sizeof(fitted)) == 0);
    forgot_at = -1;

    /* Dropping the calibration goes back to the origin. */
    track_forget_calibration(&s);
    assert(!s.cal.valid && s.mode == TRACK_WAITING && !track_follow(&s));
}

#else
static void test_saved(void)
{
    const float saved[2][12] = TRACK_CALIBRATION;
    track_state_t s;
    track_init(&s);
    assert(s.cal.valid && memcmp(s.cal.cam, saved, sizeof(saved)) == 0 && s.mode == TRACK_WAITING);
    assert(track_follow(&s));
    printf("PASS: saved calibration loads at startup\n");
}
#endif

/* The lines scripts/camera-terminal.py sends to load a saved calibration, as the
   board printed them: only complete ones are read. */
static void test_parsing(void)
{
    static const char line[] =
        "#define TRACK_CALIBRATION { { 0.912345678, -0.0123456789, 0.25, 157.5, 0.01, 0.987654321, -0.3, 103.5, "
        "2.5e-05, -1e-05, 0.00123, 1 }, { -0.5, 0.75, 0.125, 160.25, 0.2, -0.1, 0.95, 99.75, -3.5e-06, 4e-06, "
        "0.0011, 1 } }";
    static const char orient_line[] =
        "#define TRACK_ORIENT_CALIBRATION { 1.0625, 12.5, 80, 150.25, -145, 1000, -70, 1000, 1.125, 9.5, -9.25, "
        "20.5, 52.25, 51 }";
    track_calibration_t cal = { 0 };
    assert(track_parse_calibration(line, &cal) && cal.valid);
    assert(cal.cam[0][0] == 0.912345678f && cal.cam[0][8] == 2.5e-05f && cal.cam[1][3] == 160.25f &&
           cal.cam[1][8] == -3.5e-06f && cal.cam[1][11] == 1.0f);
    char text[400];
    snprintf(text, sizeof(text), "%s  ", line);
    assert(track_parse_calibration(text, &cal));        /* spaces after it */

    track_orient_cal_t orient;
    assert(track_parse_orientation(orient_line, &orient));
    assert(orient.roll_gain == 1.0625f && orient.ball_deg[0] == 12.5f && orient.ball_deg[6] == 1000.0f &&
           orient.pitch_gain == 1.125f && orient.top_deg == 9.5f && orient.bottom_deg == -9.25f &&
           orient.distance_mm[0] == 20.5f && orient.distance_mm[2] == 51.0f);

    /* Not complete: nothing is changed. */
    const track_calibration_t before = cal;
    const char *edits[][2] = {
        { ", 160.25", "" },                     /* 11 numbers */
        { "{ -0.5", "{ 7, -0.5" },              /* 13 numbers */
        { "0.125", "0.12x" },
        { "0.125", "nan" },
        { "0.125", "inf" },
        { " } }", " }" },                       /* cut off */
        { " } }", " } } x" },                   /* more after it */
        { "#define TRACK_CALIBRATION {", "#define TRACK_CALIBRATIONS {" },
        { "#define TRACK_CALIBRATION {", "#define TRACK_ORIENT_CALIBRATION {" },
        { "#define", "To keep it, #define" },
    };
    for (unsigned i = 0; i < sizeof(edits) / sizeof(edits[0]); i++) {
        const char *at = strstr(line, edits[i][0]);
        assert(at != NULL);
        snprintf(text, sizeof(text), "%.*s%s%s", (int)(at - line), line, edits[i][1], at + strlen(edits[i][0]));
        assert(!track_parse_calibration(text, &cal));
        assert(memcmp(&cal, &before, sizeof(cal)) == 0);
    }
    const char *not_lines[] = { "#define TRACK_CALIBRATION_END", "#define TRACK_CALIBRATION", "#", "" };
    for (unsigned i = 0; i < sizeof(not_lines) / sizeof(not_lines[0]); i++) {
        assert(!track_parse_calibration(not_lines[i], &cal) && !track_parse_orientation(not_lines[i], &orient));
    }
    assert(!track_parse_orientation(line, &orient) && !track_parse_calibration(orient_line, &cal));
    snprintf(text, sizeof(text), "%.*s }", (int)(strlen(orient_line) - 6U), orient_line);   /* 13 numbers */
    assert(!track_parse_orientation(text, &orient));
    snprintf(text, sizeof(text), "%.*s, 7 }", (int)(strlen(orient_line) - 2U), orient_line); /* 15 */
    assert(!track_parse_orientation(text, &orient));

    /* Loading: the camera line follows at once and drops the orientation, which
       the orientation line then sets. */
    static track_state_t s;
    track_init(&s);
    track_forget_calibration(&s);                       /* in case one is built in */
    assert(!track_load_orientation(&s, &orient));        /* needs the cameras first */
    track_parse_calibration(line, &cal);
    track_load_calibration(&s, &cal);
    assert(s.cal.valid && s.cal.cam[1][3] == 160.25f && track_follow(&s) && !s.cal_unsaved);
    assert(track_load_orientation(&s, &orient) && s.orient.pitch_gain == 1.125f);
    track_load_calibration(&s, &cal);
    assert(s.orient.roll_gain == 0.0f && s.orient.pitch_gain == 0.0f);
    printf("PASS: saved calibration lines are read only when complete, and load\n");
}

int main(void)
{
    test_parsing();
#ifdef TRACK_CALIBRATION
    test_saved();
#else
    test_exact_fit();
    test_bad_input();
    test_noise();
    test_bad_point();
    test_steps();
    printf("PASS: calibration (turned and tilted cameras, noise, bad points, steps, redo, following)\n");
#endif
    return 0;
}
