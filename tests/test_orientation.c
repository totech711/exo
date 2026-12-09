#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hand_track.h"

/* Hand orientation: the math alone (hand_orient.c), then calibration (end of c,
   and o alone) and following in hand_track.c with simulated cameras, and the
   ball readings in track_add_image. A ball is seen by a camera only when it
   faces it. Build with band colors S1 S2 S3 S4 S6 and knuckle balls S5 (top),
   S7 (bottom). */

#if TRACK_KNUCKLE_TOP != 5 || TRACK_KNUCKLE_BOTTOM != 7 || TRACK_SIGMAP != 0x2FU
#error "build with -DTRACK_S1=1 -DTRACK_S2=1 -DTRACK_S3=1 -DTRACK_S4=1 -DTRACK_S6=1 -DTRACK_KNUCKLE_TOP=5 -DTRACK_KNUCKLE_BOTTOM=7"
#endif

#define RING_MM  30.0   /* band center to each wrist ball */
#define REACH_MM 90.0   /* band center to the knuckle */
#define HALF_MM  15.0   /* knuckle center to each knuckle ball */

static const unsigned wrist_sig[5] = { 1, 2, 3, 4, 6 };
static const double wrist_deg[5] = { 10, 80, 150, 215, 290 };   /* around the band, unevenly, any order */

typedef struct { double wrist[5][3], normal[5][3], top[3], bottom[3], up[3]; } hand_pose_t;

static double dot(const double *a, const double *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

/* The balls with the band center at c and the forearm along +x: the hand turned
   roll and tilted pitch degrees. mirror -1: the user turns the other way. */
static void pose_hand(const double c[3], double roll, double pitch, double mirror, hand_pose_t *h)
{
    const double r = mirror * roll * M_PI / 180.0, p = pitch * M_PI / 180.0;
    for (int k = 0; k < 5; k++) {
        double a = wrist_deg[k] * M_PI / 180.0 + r;
        const double n[3] = { 0.0, sin(a), cos(a) };
        for (int i = 0; i < 3; i++) { h->wrist[k][i] = c[i] + RING_MM * n[i]; h->normal[k][i] = n[i]; }
    }
    const double d[3] = { cos(p), 0.0, sin(p) }, up0[3] = { -sin(p), 0.0, cos(p) }, side[3] = { 0.0, 1.0, 0.0 };
    for (int i = 0; i < 3; i++) {
        h->up[i] = cos(r) * up0[i] + sin(r) * side[i];
        double knuckle = c[i] + REACH_MM * d[i];
        h->top[i] = knuckle + HALF_MM * h->up[i];
        h->bottom[i] = knuckle - HALF_MM * h->up[i];
    }
}

static uint32_t seed = 4321U;
static double gauss(void)
{
    seed = seed * 1664525U + 1013904223U;
    double u = ((seed >> 8) + 0.5) / 16777216.0;
    seed = seed * 1664525U + 1013904223U;
    double v = ((seed >> 8) + 0.5) / 16777216.0;
    return sqrt(-2.0 * log(u)) * cos(2.0 * M_PI * v);
}
static double uniform(double low, double high)
{
    seed = seed * 1664525U + 1013904223U;
    return low + (high - low) * ((seed >> 8) / 16777216.0);
}

static double wrap(double degrees) { return degrees - 360.0 * floor((degrees + 180.0) / 360.0); }

#ifndef TRACK_ORIENT_CALIBRATION

/* ---- The math alone, in arm millimeters ---- */

#define HIDE_TOP    0x20U
#define HIDE_BOTTOM 0x40U   /* bits 0..4: wrist balls */

static void raw_of(const hand_pose_t *h, unsigned hide, double noise_mm, track_orient_raw_t *raw)
{
    static const float center[3] = { TRACK_HOME_X_MM, TRACK_HOME_Y_MM, TRACK_HOME_Z_MM };
    float ball[TRACK_ORIENT_SIGS][3] = { { 0 } }, top[3], bottom[3];
    uint8_t wrist = 0;
    for (int k = 0; k < 5; k++) {
        if (hide & (1U << k)) { continue; }
        for (int i = 0; i < 3; i++) { ball[wrist_sig[k] - 1U][i] = (float)(h->wrist[k][i] + noise_mm * gauss()); }
        wrist |= (uint8_t)(1U << (wrist_sig[k] - 1U));
    }
    for (int i = 0; i < 3; i++) {
        top[i] = (float)(h->top[i] + noise_mm * gauss());
        bottom[i] = (float)(h->bottom[i] + noise_mm * gauss());
    }
    track_orient_measure(center, (const float (*)[3])ball, wrist, (hide & HIDE_TOP) ? NULL : top,
                         (hide & HIDE_BOTTOM) ? NULL : bottom, raw);
}

static void fit_poses(double mirror, double noise_mm, double user_deg, bool turn, bool tilt,
                      track_orient_cal_t *cal, bool *ok, track_orient_result_t *fit)
{
    const double c[3] = { TRACK_HOME_X_MM, TRACK_HOME_Y_MM, TRACK_HOME_Z_MM };
    track_orient_raw_t poses[TRACK_ORIENT_POSES];
    for (unsigned i = 0; i < TRACK_ORIENT_POSES; i++) {
        float roll, pitch;
        track_orient_pose(i, &roll, &pitch);
        hand_pose_t h;
        pose_hand(c, turn ? roll + user_deg * gauss() : 0.0, tilt ? pitch + user_deg * gauss() : 0.0, mirror, &h);
        raw_of(&h, 0U, noise_mm, &poses[i]);
    }
    *ok = track_orient_fit(poses, cal, fit);
}

/* RMS and worst errors following random poses with random hidden balls. */
static void follow_errors(const track_orient_cal_t *cal, double mirror, double noise_mm, double *roll_rms,
                          double *pitch_rms, double *roll_worst, double *pitch_worst)
{
    const double c[3] = { TRACK_HOME_X_MM, TRACK_HOME_Y_MM, TRACK_HOME_Z_MM };
    double rs = 0.0, ps = 0.0;
    *roll_worst = *pitch_worst = 0.0;
    const unsigned trials = 2000U;
    for (unsigned t = 0; t < trials; t++) {
        double roll = uniform(-90.0, 60.0), pitch = uniform(-50.0, 50.0);  /* the turns calibrated, and a bit more */
        hand_pose_t h;
        pose_hand(c, roll, pitch, mirror, &h);
        unsigned hide = (unsigned)(uniform(0.0, 128.0));
        if ((hide & 0x1FU) == 0x1FU) { hide &= ~1U; }                       /* at least one wrist ball */
        if ((hide & (HIDE_TOP | HIDE_BOTTOM)) == (HIDE_TOP | HIDE_BOTTOM)) { hide &= ~HIDE_TOP; }
        track_orient_raw_t raw;
        raw_of(&h, hide, noise_mm, &raw);
        float r, p;
        assert(track_orient_roll(cal, &raw, &r));
        assert(track_orient_pitch(cal, &raw, r, &p));
        double er = r - roll, ep = p - pitch;
        rs += er * er;
        ps += ep * ep;
        *roll_worst = fmax(*roll_worst, fabs(er));
        *pitch_worst = fmax(*pitch_worst, fabs(ep));
    }
    *roll_rms = sqrt(rs / trials);
    *pitch_rms = sqrt(ps / trials);
}

static void test_math(void)
{
    /* The poses: palm down and level first; four turns (both ways), four tilts. */
    float roll, pitch;
    track_orient_pose(0, &roll, &pitch);
    assert(roll == 0.0f && pitch == 0.0f && strcmp(track_orient_pose_name(0), "palm down, level") == 0);
    track_orient_pose(1, &roll, &pitch);
    assert(roll == -30.0f && pitch == 0.0f &&
           strcmp(track_orient_pose_name(1), "hand turned 30 degrees counterclockwise") == 0);
    track_orient_pose(3, &roll, &pitch);
    assert(roll == -80.0f && pitch == 0.0f);
    track_orient_pose(4, &roll, &pitch);
    assert(roll == 45.0f && pitch == 0.0f && strcmp(track_orient_pose_name(4), "hand turned 45 degrees clockwise") == 0);
    track_orient_pose(8, &roll, &pitch);
    assert(roll == 0.0f && pitch == -40.0f && strcmp(track_orient_pose_name(8), "fingers down 40 degrees") == 0);

    /* Exact balls: the fit finds each ball's place on the band, which way the
       user turns, and each knuckle ball's angle; following is then exact up to
       the knuckle correction for roll. */
    for (int m = 0; m < 2; m++) {
        const double mirror = m ? -1.0 : 1.0;
        track_orient_cal_t cal;
        bool ok;
        track_orient_result_t fit;
        fit_poses(mirror, 0.0, 0.0, true, true, &cal, &ok, &fit);
        assert(ok && fabsf(cal.roll_gain - (float)mirror) < 0.001f && fit.roll.rms < 0.01f);
        assert(fit.roll.fit == TRACK_ORIENT_FIT_OK && fit.roll.gain == cal.roll_gain);
        assert(fit.pitch.fit == TRACK_ORIENT_FIT_OK && fit.pitch.gain == cal.pitch_gain);
        for (int k = 0; k < 5; k++) { assert(fabs(wrap(cal.ball_deg[wrist_sig[k] - 1U] - wrist_deg[k])) < 0.01); }
        assert(cal.ball_deg[4] == TRACK_ORIENT_UNKNOWN && cal.ball_deg[6] == TRACK_ORIENT_UNKNOWN);
        const double knuckle_deg = atan(HALF_MM / REACH_MM) * 180.0 / M_PI;
        assert(fabsf(cal.pitch_gain - 1.0f) < 0.001f && fit.pitch.rms < 0.01f);
        assert(fabs(cal.top_deg - knuckle_deg) < 0.01 && fabs(cal.bottom_deg + knuckle_deg) < 0.01);
        double rr, pr, rw, pw;
        follow_errors(&cal, mirror, 0.0, &rr, &pr, &rw, &pw);
        assert(rw < 0.01 && pw < 1.5);
        printf("  exact balls (%s): following error roll %.2f, pitch %.2f degrees at most\n",
               m ? "mirrored" : "same way", rw, pw);
    }

    /* Noise: balls 2 mm off, the user's hand 4 degrees off at each pose. */
    track_orient_cal_t cal;
    bool ok;
    track_orient_result_t fit;
    fit_poses(1.0, 2.0, 4.0, true, true, &cal, &ok, &fit);
    assert(ok && cal.roll_gain > 0.8f && cal.roll_gain < 1.2f && cal.pitch_gain > 0.8f && cal.pitch_gain < 1.2f);
    double rr, pr, rw, pw;
    follow_errors(&cal, 1.0, 2.0, &rr, &pr, &rw, &pw);
    printf("  2 mm, 4 degree noise: fit %.1f / %.1f degrees; following roll %.1f (worst %.0f), pitch %.1f "
           "(worst %.0f) degrees\n", (double)fit.roll.rms, (double)fit.pitch.rms, rr, rw, pr, pw);
    assert(rr < 8.0 && pr < 6.0);

    /* The user does not turn the hand: no roll (the hand moved too little),
       pitch still fits. Neither: fails, and both say why. */
    fit_poses(1.0, 0.0, 0.0, false, true, &cal, &ok, &fit);
    assert(ok && cal.roll_gain == 0.0f && cal.pitch_gain != 0.0f);
    assert(fit.roll.fit == TRACK_ORIENT_FIT_GAIN && fabsf(fit.roll.gain) < 0.01f);
    assert(fit.pitch.fit == TRACK_ORIENT_FIT_OK);
    fit_poses(1.0, 0.0, 0.0, false, false, &cal, &ok, &fit);
    assert(!ok && cal.roll_gain == 0.0f && cal.pitch_gain == 0.0f);
    assert(fit.roll.fit == TRACK_ORIENT_FIT_GAIN && fit.pitch.fit == TRACK_ORIENT_FIT_GAIN);

    /* Pose 5 turned the same way as pose 2 instead of the other way: the turns
       do not line up, so roll is not used and says why; pitch still fits. */
    {
        const double c[3] = { TRACK_HOME_X_MM, TRACK_HOME_Y_MM, TRACK_HOME_Z_MM };
        track_orient_raw_t poses[TRACK_ORIENT_POSES];
        for (unsigned i = 0; i < TRACK_ORIENT_POSES; i++) {
            float roll, pitch;
            track_orient_pose(i, &roll, &pitch);
            hand_pose_t h;
            pose_hand(c, -fabsf(roll), pitch, 1.0, &h);
            raw_of(&h, 0U, 0.0, &poses[i]);
        }
        assert(track_orient_fit(poses, &cal, &fit) && cal.roll_gain == 0.0f && cal.pitch_gain != 0.0f);
        assert(fit.roll.fit == TRACK_ORIENT_FIT_SCATTER && fit.roll.rms > TRACK_ORIENT_MAX_ROLL_RMS);
        assert(fit.roll.gain > TRACK_ORIENT_MIN_GAIN && fit.pitch.fit == TRACK_ORIENT_FIT_OK);
        printf("  pose 5 turned the wrong way: roll typical error %.0f degrees, not used\n", (double)fit.roll.rms);

        /* No ball measured at the poses: nothing to fit. */
        for (unsigned i = 0; i < TRACK_ORIENT_POSES; i++) { poses[i].wrist = 0U; }
        assert(track_orient_fit(poses, &cal, &fit) && cal.roll_gain == 0.0f);
        assert(fit.roll.fit == TRACK_ORIENT_FIT_UNSEEN && fit.roll.gain == 0.0f && fit.roll.rms == 0.0f);
        for (unsigned i = 0; i < TRACK_ORIENT_POSES; i++) { poses[i].top = poses[i].bottom = false; }
        assert(!track_orient_fit(poses, &cal, &fit) && fit.pitch.fit == TRACK_ORIENT_FIT_UNSEEN);
    }

    /* Not calibrated, or nothing known measured: no value. */
    fit_poses(1.0, 0.0, 0.0, true, true, &cal, &ok, &fit);
    track_orient_raw_t raw = { 0 };
    raw.wrist = 1U << 4;    /* a signature that is not on the band */
    raw.top = false;
    float value;
    assert(!track_orient_roll(&cal, &raw, &value) && !track_orient_pitch(&cal, &raw, 0.0f, &value));
    track_orient_cal_t none = cal;
    none.roll_gain = none.pitch_gain = 0.0f;
    raw.wrist = 1U;
    raw.top = true;
    assert(!track_orient_roll(&none, &raw, &value) && !track_orient_pitch(&none, &raw, 0.0f, &value));
}

/* ---- Calibration and following in hand_track, with simulated cameras ---- */

typedef struct { double c[3], r[3], d[3], f[3], k1; } cam_t;
static cam_t cams[2];

/* As in test_calibration.c: camera at c looking at t, turned roll degrees. */
static cam_t look(double cx, double cy, double cz, double tx, double ty, double tz, double roll, double k1)
{
    cam_t k;
    memset(&k, 0, sizeof(k));
    k.c[0] = cx; k.c[1] = cy; k.c[2] = cz;
    k.f[0] = tx - cx; k.f[1] = ty - cy; k.f[2] = tz - cz;
    double n = sqrt(dot(k.f, k.f));
    for (int i = 0; i < 3; i++) { k.f[i] /= n; }
    double r[3] = { k.f[1], -k.f[0], 0.0 };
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

static track_cam_point_t seen_by(int cam, const double point[3])
{
    const cam_t *k = &cams[cam];
    double q[3] = { point[0] - k->c[0], point[1] - k->c[1], point[2] - k->c[2] };
    double z = dot(q, k->f);
    double xn = dot(q, k->r) / z, yn = dot(q, k->d) / z, f = 1.0 + k->k1 * (xn * xn + yn * yn);
    track_cam_point_t p = { true, true, (float)(157.5 + 273.7 * xn * f), (float)(103.5 + 285.7 * yn * f) };
    assert(z > 0.0 && p.x >= 0.0f && p.x <= 315.0f && p.y >= 0.0f && p.y <= 207.0f);
    return p;
}

/* A ball is seen by a camera only when its side faces the camera. */
static bool faces(int cam, const double point[3], const double normal[3])
{
    double v[3] = { cams[cam].c[0] - point[0], cams[cam].c[1] - point[1], cams[cam].c[2] - point[2] };
    return dot(normal, v) > 0.0;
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

static unsigned hidden;     /* HIDE_* bits: balls covered from both cameras */
static double mirror = 1.0;

/* One reading: the band where the user matches the arm position arm, the hand
   turned and tilted. */
static track_event_t show(track_state_t *s, const float arm[3], double roll, double pitch, track_position_t *p)
{
    double c[3];
    hand_of(arm, c);
    hand_pose_t h;
    pose_hand(c, roll, pitch, mirror, &h);
    track_cam_point_t balls[2][TRACK_NUM_SIGS];
    memset(balls, 0, sizeof(balls));
    const double down[3] = { -h.up[0], -h.up[1], -h.up[2] };
    for (int cam = 0; cam < 2; cam++) {
        for (int k = 0; k < 5; k++) {
            if (!(hidden & (1U << k)) && faces(cam, h.wrist[k], h.normal[k])) {
                balls[cam][wrist_sig[k] - 1U] = seen_by(cam, h.wrist[k]);
            }
        }
        if (!(hidden & HIDE_TOP) && faces(cam, h.top, h.up)) { balls[cam][4] = seen_by(cam, h.top); }
        if (!(hidden & HIDE_BOTTOM) && faces(cam, h.bottom, down)) { balls[cam][6] = seen_by(cam, h.bottom); }
    }
    track_set_balls(s, balls[0], balls[1]);
    return track_update(s, seen_by(0, c), seen_by(1, c), p);
}

/* Saves each point with the hand level, until something other than "saved". */
static track_event_t run_points(track_state_t *s)
{
    track_position_t p;
    for (unsigned guard = 0; guard < 4U * TRACK_CAL_POINTS; guard++) {
        float target[3];
        track_cal_target(s->cal_point, target);
        assert(show(s, target, 0.0, 0.0, &p) == TRACK_EVENT_NONE);
        assert((p.flags & (TRACK_POS_ROLL | TRACK_POS_PITCH)) == (TRACK_POS_ROLL | TRACK_POS_PITCH));
        assert(p.roll_ddeg == 0 && p.pitch_ddeg == 0);    /* the arm's hand stays level */
        track_capture_point(s);
        track_event_t event;
        while ((event = show(s, target, 0.0, 0.0, &p)) == TRACK_EVENT_NONE) {}
        if (event != TRACK_EVENT_CAL_POINT_SAVED) { return event; }
    }
    assert(0);
    return TRACK_EVENT_NONE;
}

static const float home[3] = { TRACK_HOME_X_MM, TRACK_HOME_Y_MM, TRACK_HOME_Z_MM };

/* The user matches each pose, off by user_deg; still: the hand does not move.
   Returns the first event other than "pose saved". */
static int not_seen_at = -1;    /* that pose is first tried with the knuckle balls covered */

static track_event_t run_poses(track_state_t *s, double user_deg, bool still)
{
    track_position_t p;
    for (unsigned guard = 0; guard < 4U * TRACK_ORIENT_POSES; guard++) {
        float roll, pitch;
        track_orient_pose(s->orient_pose, &roll, &pitch);
        double r = still ? 0.0 : roll + user_deg * gauss(), q = still ? 0.0 : pitch + user_deg * gauss();
        assert(show(s, home, r, q, &p) == TRACK_EVENT_NONE);
        /* The arm shows the pose at home. */
        assert(p.x_mm == TRACK_HOME_X_MM && p.y_mm == TRACK_HOME_Y_MM && p.z_mm == TRACK_HOME_Z_MM);
        assert((p.flags & (TRACK_POS_VALID | TRACK_POS_ROLL | TRACK_POS_PITCH)) ==
               (TRACK_POS_VALID | TRACK_POS_ROLL | TRACK_POS_PITCH));
        assert(p.roll_ddeg == lroundf(roll * 10.0f) && p.pitch_ddeg == lroundf(pitch * 10.0f));

        const bool cover = (int)s->orient_pose == not_seen_at;
        if (cover) { hidden |= HIDE_TOP | HIDE_BOTTOM; }
        track_capture_point(s);
        track_event_t event;
        while ((event = show(s, home, r, q, &p)) == TRACK_EVENT_NONE) {}
        if (cover) {
            hidden &= ~(HIDE_TOP | HIDE_BOTTOM);
            not_seen_at = -1;
            assert(event == TRACK_EVENT_ORIENT_NOT_SEEN);
            continue;
        }
        if (event != TRACK_EVENT_ORIENT_POSE_SAVED) { return event; }
    }
    assert(0);
    return TRACK_EVENT_NONE;
}

/* Follows random poses all over the range; each is held until the smoothing
   settles. Returns how many readings gave roll and pitch. */
static unsigned follow_poses(track_state_t *s, double *roll_rms, double *pitch_rms)
{
    track_position_t p;
    double rs = 0.0, ps = 0.0;
    unsigned with_roll = 0, with_pitch = 0;
    const unsigned trials = 300U;
    for (unsigned t = 0; t < trials; t++) {
        const float arm[3] = { (float)uniform(TRACK_X_MIN_MM + 10, TRACK_X_MAX_MM - 10),
                               (float)uniform(TRACK_Y_MIN_MM + 20, TRACK_Y_MAX_MM - 20),
                               (float)uniform(TRACK_Z_MIN_MM + 10, TRACK_Z_MAX_MM - 10) };
        const double roll = uniform(-80.0, 60.0), pitch = uniform(-40.0, 40.0);
        for (int i = 0; i < 20; i++) { show(s, arm, roll, pitch, &p); }
        assert(p.flags & TRACK_POS_VALID);
        if (p.flags & TRACK_POS_ROLL) {
            double e = p.roll_ddeg / 10.0 - roll;
            rs += e * e;
            with_roll++;
        }
        if (p.flags & TRACK_POS_PITCH) {
            double e = p.pitch_ddeg / 10.0 - pitch;
            ps += e * e;
            with_pitch++;
        }
    }
    *roll_rms = with_roll ? sqrt(rs / with_roll) : 0.0;
    *pitch_rms = with_pitch ? sqrt(ps / with_pitch) : 0.0;
    return with_roll < with_pitch ? with_roll : with_pitch;
}

static void test_calibration_steps(void)
{
    /* Both cameras above hand height, so both see the knuckle ball facing up. */
    cams[0] = look(650, 60, 160, 0, 0, 0, 90, -0.15);
    cams[1] = look(120, -570, 150, 20, 0, 30, -35, -0.15);
    static track_state_t s;
    track_position_t p;
    track_init(&s);
    assert(!track_start_orientation(&s));       /* needs the camera calibration */

    /* c: the points, then the orientation poses. */
    track_start_calibration(&s);
    assert(run_points(&s) == TRACK_EVENT_CAL_DONE);
    assert(s.cal.valid && s.mode == TRACK_CALIBRATING && s.cal_orient && s.orient_pose == 0U);
    assert(!track_previous_point(&s));          /* not back into the points */
    not_seen_at = 5;                            /* a tilt with the knuckle balls covered: not saved */
    assert(run_poses(&s, 3.0, false) == TRACK_EVENT_ORIENT_DONE);
    assert(s.mode == TRACK_WAITING && !s.cal_orient);
    assert(s.orient.roll_gain > 0.7f && s.orient.roll_gain < 1.3f && s.orient_fit.roll.rms < 10.0f);
    assert(s.orient.pitch_gain > 0.7f && s.orient.pitch_gain < 1.5f && s.orient_fit.pitch.rms < 8.0f);
    assert(s.orient_fit.roll.fit == TRACK_ORIENT_FIT_OK && s.orient_fit.pitch.fit == TRACK_ORIENT_FIT_OK);
    printf("  c: fit %.1f / %.1f degrees, roll gain %.2f, pitch gain %.2f\n", (double)s.orient_fit.roll.rms,
           (double)s.orient_fit.pitch.rms, (double)s.orient.roll_gain, (double)s.orient.pitch_gain);

    /* Following: roll and pitch with the position, all over the range. */
    assert(track_follow(&s));
    double rr, pr;
    unsigned measured = follow_poses(&s, &rr, &pr);
    printf("  following %u poses: roll %.1f, pitch %.1f degrees RMS\n", measured, rr, pr);
    assert(measured > 250U && rr < 10.0 && pr < 8.0);

    /* Covered balls: no roll without wrist balls, no pitch without knuckle
       balls; the position goes on. */
    hidden = 0x1FU;
    for (int i = 0; i < 3; i++) { show(&s, home, -45.0, 20.0, &p); }
    assert((p.flags & TRACK_POS_VALID) && !(p.flags & TRACK_POS_ROLL) && (p.flags & TRACK_POS_PITCH));
    hidden = HIDE_TOP | HIDE_BOTTOM;
    for (int i = 0; i < 3; i++) { show(&s, home, -45.0, 20.0, &p); }
    assert((p.flags & TRACK_POS_VALID) && (p.flags & TRACK_POS_ROLL) && !(p.flags & TRACK_POS_PITCH));
    hidden = 0;

    /* Back works within the poses. */
    assert(track_start_orientation(&s) && !track_previous_point(&s));
    show(&s, home, 0.0, 0.0, &p);
    track_capture_point(&s);
    while (show(&s, home, 0.0, 0.0, &p) == TRACK_EVENT_NONE) {}
    assert(s.orient_pose == 1U && track_previous_point(&s) && s.orient_pose == 0U);

    /* o alone, with a user who turns the other way: only the orientation changes. */
    const track_calibration_t cameras = s.cal;
    mirror = -1.0;
    track_stop(&s);
    assert(track_start_orientation(&s) && s.cal_orient);
    assert(run_poses(&s, 3.0, false) == TRACK_EVENT_ORIENT_DONE);
    assert(memcmp(&s.cal, &cameras, sizeof(cameras)) == 0);
    assert(s.orient.roll_gain < -0.7f && s.orient.roll_gain > -1.3f);
    assert(track_follow(&s));
    measured = follow_poses(&s, &rr, &pr);
    assert(measured > 250U && rr < 10.0 && pr < 8.0);

    /* A user who does not move: fails, and the last orientation stays. */
    const track_orient_cal_t before = s.orient;
    assert(track_start_orientation(&s));
    assert(run_poses(&s, 0.0, true) == TRACK_EVENT_ORIENT_FAILED);
    assert(s.mode == TRACK_WAITING && memcmp(&s.orient, &before, sizeof(before)) == 0);

    /* Stopping during the poses after c: the new camera calibration is in use,
       the orientation is unchanged. */
    mirror = 1.0;
    track_start_calibration(&s);
    assert(run_points(&s) == TRACK_EVENT_CAL_DONE && s.cal_orient);
    track_stop(&s);
    assert(s.mode == TRACK_WAITING && s.cal.valid && memcmp(&s.orient, &before, sizeof(before)) == 0);
    assert(track_follow(&s));

    /* Dropping the calibration drops the orientation too. */
    track_forget_calibration(&s);
    assert(!s.cal.valid && s.orient.roll_gain == 0.0f && s.orient.pitch_gain == 0.0f && !track_start_orientation(&s));
}

/* ---- Each ball's pixels in track_add_image ---- */

static pixy_block_t block(uint16_t sig, uint16_t x, uint16_t y, uint16_t size)
{
    pixy_block_t b;
    memset(&b, 0, sizeof(b));
    b.sig = sig; b.x = x; b.y = y; b.w = size; b.h = size;
    return b;
}

static void test_ball_readings(void)
{
    static track_band_t band;
    memset(&band, 0, sizeof(band));
    const float band_px = 61.0f;
    uint32_t t = 1000U;
    /* Band S1 and S3; top knuckle S5 near, a bigger S5 far away, a smaller S5
       near; bottom knuckle S7 at the image edge. */
    const pixy_block_t first[] = {
        block(1, 150, 100, 10), block(3, 170, 100, 10), block(5, 200, 80, 9), block(5, 30, 30, 20),
        block(5, 210, 90, 5), block(7, 314, 100, 10),
    };
    assert(track_add_image(&band, band_px, first, 6, t));
    const pixy_block_t second[] = { block(1, 152, 100, 10), block(3, 172, 100, 10), block(5, 204, 82, 9) };
    assert(track_add_image(&band, band_px, second, 3, t + 17U));
    track_read_band(&band, t + 20U);
    const track_cam_point_t *b = band.sig_point;
    assert(b[0].seen && b[0].fresh && b[0].x == 151.0f && b[2].seen && b[2].x == 171.0f);
    assert(b[4].seen && b[4].x == 202.0f && b[4].y == 81.0f);   /* the near one, averaged */
    assert(!b[6].seen && !b[1].seen && !b[3].seen);

    /* No new image yet: still seen, not fresh. New images without a ball: not seen. */
    track_read_band(&band, t + 40U);
    assert(b[0].seen && !b[0].fresh && b[4].seen && !b[4].fresh);
    const pixy_block_t third[] = { block(1, 152, 100, 10), block(3, 172, 100, 10) };
    assert(track_add_image(&band, band_px, third, 2, t + 50U));
    track_read_band(&band, t + 60U);
    assert(b[0].seen && b[0].fresh && !b[4].seen);
    /* No images for longer than TRACK_STALE_MS: nothing is seen. */
    track_read_band(&band, t + 60U + TRACK_STALE_MS + 1U);
    assert(!b[0].seen && !b[2].seen);
}

int main(void)
{
    test_math();
    test_calibration_steps();
    test_ball_readings();
    printf("PASS: hand orientation fit and following (roll from %u wrist balls, pitch from knuckle balls), "
           "calibration after c and with o, covered balls, ball readings (%u readings per pose)\n",
           5U, (unsigned)TRACK_ORIGIN_SAMPLES);
    return 0;
}

#else

int main(void)
{
    /* The saved orientation line loads at startup. */
    static const float saved[14] = TRACK_ORIENT_CALIBRATION;
    static track_state_t s;
    track_init(&s);
    assert(s.orient.roll_gain == saved[0] && s.orient.pitch_gain == saved[8]);
    for (unsigned c = 0; c < 7U; c++) { assert(s.orient.ball_deg[c] == saved[1U + c]); }
    assert(s.orient.top_deg == saved[9] && s.orient.bottom_deg == saved[10]);
    for (unsigned k = 0; k < 3U; k++) { assert(s.orient.distance_mm[k] == saved[11U + k]); }
    (void)gauss; (void)uniform; (void)wrap; (void)pose_hand; (void)wrist_sig; (void)dot;
    printf("PASS: saved orientation calibration loads at startup\n");
    return 0;
}

#endif
