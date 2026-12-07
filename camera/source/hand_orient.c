#include "hand_orient.h"
#include <math.h>
#include <stddef.h>

#define DEG_PER_RAD 57.2957795f
#define MIN_RADIUS_MM 5.0f      /* a wrist ball this close to the band's axis gives no angle */
#define MIN_REACH_MM  20.0f     /* a knuckle ball this close to the band center gives no angle */

static const struct { int16_t roll, pitch; const char *name; } poses[TRACK_ORIENT_POSES] = {
    { 0, 0, "palm down, level" },
    { 45, 0, "hand turned 45 degrees" },
    { 90, 0, "hand turned 90 degrees" },
    { 135, 0, "hand turned 135 degrees" },
    { 0, 40, "fingers up 40 degrees" },
    { 0, 20, "fingers up 20 degrees" },
    { 0, -20, "fingers down 20 degrees" },
    { 0, -40, "fingers down 40 degrees" },
};

void track_orient_pose(unsigned pose, float *roll_deg, float *pitch_deg)
{
    pose %= TRACK_ORIENT_POSES;
    *roll_deg = (float)poses[pose].roll;
    *pitch_deg = (float)poses[pose].pitch;
}

const char *track_orient_pose_name(unsigned pose)
{
    return poses[pose % TRACK_ORIENT_POSES].name;
}

/* The same angle in -180..180. */
static float wrap(float degrees)
{
    return degrees - 360.0f * floorf((degrees + 180.0f) / 360.0f);
}

void track_orient_measure(const float center[3], const float ball[][3], uint8_t wrist,
                          const float *top, const float *bottom, track_orient_raw_t *raw)
{
    raw->wrist = 0;
    for (unsigned s = 0; s < TRACK_ORIENT_SIGS; s++) {
        raw->ball_deg[s] = 0.0f;
        if (!(wrist & (1U << s))) { continue; }
        float dy = ball[s][1] - center[1], dz = ball[s][2] - center[2];
        if (dy * dy + dz * dz < MIN_RADIUS_MM * MIN_RADIUS_MM) { continue; }
        raw->ball_deg[s] = atan2f(dy, dz) * DEG_PER_RAD;
        raw->wrist |= (uint8_t)(1U << s);
    }

    const float *knuckle[2] = { top, bottom };
    bool *seen[2] = { &raw->top, &raw->bottom };
    float *angle[2] = { &raw->top_deg, &raw->bottom_deg };
    for (unsigned k = 0; k < 2U; k++) {
        *seen[k] = false;
        *angle[k] = 0.0f;
        if (knuckle[k] == NULL) { continue; }
        float dx = knuckle[k][0] - center[0], dy = knuckle[k][1] - center[1], dz = knuckle[k][2] - center[2];
        float across = sqrtf(dx * dx + dy * dy);
        if (across * across + dz * dz < MIN_REACH_MM * MIN_REACH_MM) { continue; }
        *angle[k] = atan2f(dz, across) * DEG_PER_RAD;
        *seen[k] = true;
    }
}

/* Least squares with one shared slope and one offset per series:
   value = offset[series] + gain * pose. Fills offset (or TRACK_ORIENT_UNKNOWN for
   a series never measured) and returns the gain, or 0 if no series was measured
   at two different poses. */
typedef struct { unsigned count; float pose[TRACK_ORIENT_POSES], value[TRACK_ORIENT_POSES]; } series_t;

static float fit_series(const series_t *series, unsigned n, float offset[], float *rms, bool angles)
{
    double sxy = 0.0, sxx = 0.0;
    for (unsigned k = 0; k < n; k++) {
        const series_t *s = &series[k];
        if (s->count < 2U) { continue; }
        double mx = 0.0, my = 0.0;
        for (unsigned i = 0; i < s->count; i++) { mx += s->pose[i]; my += s->value[i]; }
        mx /= s->count;
        my /= s->count;
        for (unsigned i = 0; i < s->count; i++) {
            sxy += (s->pose[i] - mx) * (s->value[i] - my);
            sxx += (s->pose[i] - mx) * (s->pose[i] - mx);
        }
    }
    *rms = 0.0f;
    if (!(sxx > 1.0)) { return 0.0f; }
    const float gain = (float)(sxy / sxx);

    double squares = 0.0;
    unsigned used = 0;
    for (unsigned k = 0; k < n; k++) {
        const series_t *s = &series[k];
        offset[k] = TRACK_ORIENT_UNKNOWN;
        if (s->count == 0U) { continue; }
        double sum = 0.0;
        for (unsigned i = 0; i < s->count; i++) { sum += s->value[i] - gain * s->pose[i]; }
        offset[k] = (float)(sum / s->count);
        for (unsigned i = 0; i < s->count; i++) {
            float e = s->value[i] - gain * s->pose[i] - offset[k];
            squares += (double)e * e;
            used++;
        }
        if (angles) { offset[k] = wrap(offset[k]); }
    }
    *rms = (float)sqrt(squares / used);
    return gain;
}

static bool gain_ok(float gain)
{
    return fabsf(gain) >= TRACK_ORIENT_MIN_GAIN && fabsf(gain) <= TRACK_ORIENT_MAX_GAIN;
}

bool track_orient_fit(const track_orient_raw_t pose[TRACK_ORIENT_POSES], track_orient_cal_t *cal,
                      float *roll_rms, float *pitch_rms)
{
    /* Roll: the poses that only turn the hand, in order of roll, so each ball's
       angle can be unwrapped from one pose to the next. */
    series_t wrist[TRACK_ORIENT_SIGS] = { { 0 } };
    for (unsigned p = 0; p < TRACK_ORIENT_POSES; p++) {
        float roll, pitch;
        track_orient_pose(p, &roll, &pitch);
        if (pitch != 0.0f) { continue; }
        for (unsigned s = 0; s < TRACK_ORIENT_SIGS; s++) {
            if (!(pose[p].wrist & (1U << s))) { continue; }
            series_t *w = &wrist[s];
            float angle = pose[p].ball_deg[s];
            if (w->count > 0U) { angle = w->value[w->count - 1U] + wrap(angle - w->value[w->count - 1U]); }
            w->pose[w->count] = roll;
            w->value[w->count++] = angle;
        }
    }
    float ball_deg[TRACK_ORIENT_SIGS];
    float roll_gain = fit_series(wrist, TRACK_ORIENT_SIGS, ball_deg, roll_rms, true);
    if (!gain_ok(roll_gain) || *roll_rms > TRACK_ORIENT_MAX_ROLL_RMS) { roll_gain = 0.0f; }
    cal->roll_gain = roll_gain;
    for (unsigned s = 0; s < TRACK_ORIENT_SIGS; s++) {
        cal->ball_deg[s] = roll_gain != 0.0f ? ball_deg[s] : TRACK_ORIENT_UNKNOWN;
    }

    /* Pitch: the poses that only tilt the hand. */
    series_t knuckle[2] = { { 0 } };
    for (unsigned p = 0; p < TRACK_ORIENT_POSES; p++) {
        float roll, pitch;
        track_orient_pose(p, &roll, &pitch);
        if (roll != 0.0f) { continue; }
        const bool seen[2] = { pose[p].top, pose[p].bottom };
        const float angle[2] = { pose[p].top_deg, pose[p].bottom_deg };
        for (unsigned k = 0; k < 2U; k++) {
            if (!seen[k]) { continue; }
            knuckle[k].pose[knuckle[k].count] = pitch;
            knuckle[k].value[knuckle[k].count++] = angle[k];
        }
    }
    float offset[2];
    float pitch_gain = fit_series(knuckle, 2U, offset, pitch_rms, false);
    if (!gain_ok(pitch_gain) || *pitch_rms > TRACK_ORIENT_MAX_PITCH_RMS) { pitch_gain = 0.0f; }
    cal->pitch_gain = pitch_gain;
    cal->top_deg = pitch_gain != 0.0f ? offset[0] : TRACK_ORIENT_UNKNOWN;
    cal->bottom_deg = pitch_gain != 0.0f ? offset[1] : TRACK_ORIENT_UNKNOWN;

    if (roll_gain == 0.0f) { *roll_rms = 0.0f; }
    if (pitch_gain == 0.0f) { *pitch_rms = 0.0f; }
    return roll_gain != 0.0f || pitch_gain != 0.0f;
}

static bool known(float angle) { return angle != TRACK_ORIENT_UNKNOWN; }

bool track_orient_roll(const track_orient_cal_t *cal, const track_orient_raw_t *raw, float *roll_deg)
{
    if (cal->roll_gain == 0.0f) { return false; }
    float estimate[TRACK_ORIENT_SIGS];
    unsigned n = 0;
    for (unsigned s = 0; s < TRACK_ORIENT_SIGS; s++) {
        if (!(raw->wrist & (1U << s)) || !known(cal->ball_deg[s])) { continue; }
        estimate[n++] = wrap(raw->ball_deg[s] - cal->ball_deg[s]) / cal->roll_gain;
    }
    if (n == 0U) { return false; }

    /* With three or more, the middle value: one mistaken ball does not move it. */
    for (unsigned i = 1; i < n; i++) {
        float v = estimate[i];
        unsigned j = i;
        for (; j > 0U && estimate[j - 1U] > v; j--) { estimate[j] = estimate[j - 1U]; }
        estimate[j] = v;
    }
    *roll_deg = n % 2U ? estimate[n / 2U] : 0.5f * (estimate[n / 2U - 1U] + estimate[n / 2U]);
    return true;
}

bool track_orient_pitch(const track_orient_cal_t *cal, const track_orient_raw_t *raw, float roll_deg,
                        float *pitch_deg)
{
    if (cal->pitch_gain == 0.0f) { return false; }
    const bool both = known(cal->top_deg) && known(cal->bottom_deg);
    const float middle = both ? 0.5f * (cal->top_deg + cal->bottom_deg) : 0.0f;
    const float turn = cosf(roll_deg / DEG_PER_RAD);
    const bool seen[2] = { raw->top, raw->bottom };
    const float angle[2] = { raw->top_deg, raw->bottom_deg };
    const float level[2] = { cal->top_deg, cal->bottom_deg };

    float sum = 0.0f;
    unsigned n = 0;
    for (unsigned k = 0; k < 2U; k++) {
        if (!seen[k] || !known(level[k])) { continue; }
        /* Turning the hand moves the ball around the knuckle: palm down it is
           above (or below) it, turned 90 degrees beside it. */
        float offset = both ? middle + (level[k] - middle) * turn : level[k];
        sum += (angle[k] - offset) / cal->pitch_gain;
        n++;
    }
    if (n == 0U) { return false; }
    *pitch_deg = sum / (float)n;
    return true;
}
