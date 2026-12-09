#include "hand_orient.h"
#include <math.h>
#include <stddef.h>

#define DEG_PER_RAD 57.2957795f
#define MIN_RADIUS_MM 5.0f      /* a wrist ball this close to the band's axis gives no angle */
#define MIN_REACH_MM  20.0f     /* a knuckle ball this close to the band center gives no angle */

/* Roll: + turns servo 2 up, which the user sees as clockwise (December 9, 2026).
   The user turns counterclockwise first, so poses 2 to 4 turn the arm's hand that
   way (servo 2 down) and pose 5 clockwise. Servo 2 goes only 85 degrees down from
   palm down (ARM_HAND_FORWARD_ROLL_DEG, modules/arm_config.h), so pose 4 stops at 80. */
static const struct { int16_t roll, pitch; const char *name; } poses[TRACK_ORIENT_POSES] = {
    { 0, 0, "palm down, level" },
    { -30, 0, "hand turned 30 degrees counterclockwise" },
    { -60, 0, "hand turned 60 degrees counterclockwise" },
    { -80, 0, "hand turned 80 degrees counterclockwise" },
    { 45, 0, "hand turned 45 degrees clockwise" },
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
   a series never measured), gain and rms. Returns false, with gain and rms 0, if
   no series was measured at two different poses. */
typedef struct { unsigned count; float pose[TRACK_ORIENT_POSES], value[TRACK_ORIENT_POSES]; } series_t;

static bool fit_series(const series_t *series, unsigned n, float offset[], float *gain_out, float *rms,
                       bool angles)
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
    *gain_out = 0.0f;
    *rms = 0.0f;
    if (!(sxx > 1.0)) {
        for (unsigned k = 0; k < n; k++) { offset[k] = TRACK_ORIENT_UNKNOWN; }
        return false;
    }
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
    *gain_out = gain;
    *rms = (float)sqrt(squares / used);
    return true;
}

static bool known(float angle) { return angle != TRACK_ORIENT_UNKNOWN; }

static bool gain_ok(float gain)
{
    return fabsf(gain) >= TRACK_ORIENT_MIN_GAIN && fabsf(gain) <= TRACK_ORIENT_MAX_GAIN;
}

/* Whether a fit of one part can be used, and if not, why. */
static track_orient_fit_t judge(bool measured, float gain, float rms, float max_rms)
{
    if (!measured) { return TRACK_ORIENT_FIT_UNSEEN; }
    if (!gain_ok(gain)) { return TRACK_ORIENT_FIT_GAIN; }
    if (rms > max_rms) { return TRACK_ORIENT_FIT_SCATTER; }
    return TRACK_ORIENT_FIT_OK;
}

bool track_orient_fit(const track_orient_raw_t pose[TRACK_ORIENT_POSES], track_orient_cal_t *cal,
                      track_orient_result_t *result)
{
    /* Roll: the poses that only turn the hand, in order of roll, so each ball's
       angle can be unwrapped from one pose to the next. */
    unsigned turned[TRACK_ORIENT_POSES], turns = 0;
    float turned_roll[TRACK_ORIENT_POSES];
    for (unsigned p = 0; p < TRACK_ORIENT_POSES; p++) {
        float roll, pitch;
        track_orient_pose(p, &roll, &pitch);
        if (pitch != 0.0f) { continue; }
        unsigned k = turns++;
        for (; k > 0U && turned_roll[k - 1U] > roll; k--) {
            turned[k] = turned[k - 1U];
            turned_roll[k] = turned_roll[k - 1U];
        }
        turned[k] = p;
        turned_roll[k] = roll;
    }
    series_t wrist[TRACK_ORIENT_SIGS] = { { 0 } };
    for (unsigned t = 0; t < turns; t++) {
        const unsigned p = turned[t];
        const float roll = turned_roll[t];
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
    track_orient_part_t *roll_fit = &result->roll;
    const bool turned_seen = fit_series(wrist, TRACK_ORIENT_SIGS, ball_deg, &roll_fit->gain, &roll_fit->rms, true);
    roll_fit->fit = judge(turned_seen, roll_fit->gain, roll_fit->rms, TRACK_ORIENT_MAX_ROLL_RMS);
    const float roll_gain = roll_fit->fit == TRACK_ORIENT_FIT_OK ? roll_fit->gain : 0.0f;
    cal->roll_gain = roll_gain;
    unsigned weight[TRACK_ORIENT_SIGS];
    for (unsigned s = 0; s < TRACK_ORIENT_SIGS; s++) {
        cal->ball_deg[s] = roll_gain != 0.0f ? ball_deg[s] : TRACK_ORIENT_UNKNOWN;
        weight[s] = wrist[s].count;
    }
    float spread;
    if (track_orient_use_band_order(cal, weight, &spread)) {
        /* The typical error with the evenly spaced angles in use */
        double squares = 0.0;
        unsigned used = 0;
        for (unsigned s = 0; s < TRACK_ORIENT_SIGS; s++) {
            for (unsigned i = 0; i < wrist[s].count; i++) {
                float e = wrap(wrist[s].value[i] - roll_gain * wrist[s].pose[i] - cal->ball_deg[s]);
                squares += (double)e * e;
                used++;
            }
        }
        if (used > 0U) { roll_fit->rms = (float)sqrt(squares / used); }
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
    track_orient_part_t *pitch_fit = &result->pitch;
    const bool tilted_seen = fit_series(knuckle, 2U, offset, &pitch_fit->gain, &pitch_fit->rms, false);
    pitch_fit->fit = judge(tilted_seen, pitch_fit->gain, pitch_fit->rms, TRACK_ORIENT_MAX_PITCH_RMS);
    const float pitch_gain = pitch_fit->fit == TRACK_ORIENT_FIT_OK ? pitch_fit->gain : 0.0f;
    cal->pitch_gain = pitch_gain;
    cal->top_deg = pitch_gain != 0.0f ? offset[0] : TRACK_ORIENT_UNKNOWN;
    cal->bottom_deg = pitch_gain != 0.0f ? offset[1] : TRACK_ORIENT_UNKNOWN;

    return roll_gain != 0.0f || pitch_gain != 0.0f;
}

/* The band's signatures (0-based) in TRACK_BAND_ORDER, one digit each. The
   digits are read from the last, which only reverses the order: either way
   round is fine. Returns how many. */
static unsigned band_order(unsigned sig[TRACK_ORIENT_SIGS])
{
    unsigned n = 0;
#ifdef TRACK_BAND_ORDER
    for (unsigned long v = (unsigned long)(TRACK_BAND_ORDER); v > 0UL && n < TRACK_ORIENT_SIGS; v /= 10UL) {
        unsigned d = (unsigned)(v % 10UL);
        if (d >= 1U && d <= TRACK_ORIENT_SIGS) { sig[n++] = d - 1U; }
    }
#else
    (void)sig;
#endif
    return n;
}

bool track_orient_use_band_order(track_orient_cal_t *cal, const unsigned weight[TRACK_ORIENT_SIGS],
                                 float *spread)
{
    *spread = 0.0f;
    unsigned sig[TRACK_ORIENT_SIGS];
    const unsigned n = band_order(sig);
    if (n < 2U || cal->roll_gain == 0.0f) { return false; }
    const float step = 360.0f / (float)n;

    /* Either way round: the start (ball sig[0]'s angle) is the weighted mean of
       what each learned ball puts it at; the way that fits better is used. */
    float best_start = 0.0f, best_rms = 0.0f;
    float best_way = 0.0f;
    for (int w = -1; w <= 1; w += 2) {
        const float way = (float)w;
        double sx = 0.0, sy = 0.0, total = 0.0;
        unsigned learned = 0;
        for (unsigned k = 0; k < n; k++) {
            const double count = weight != NULL ? (double)weight[sig[k]] : 1.0;
            if (!known(cal->ball_deg[sig[k]]) || !(count > 0.0)) { continue; }
            const double start = (cal->ball_deg[sig[k]] - way * step * (float)k) / DEG_PER_RAD;
            sx += count * sin(start);
            sy += count * cos(start);
            total += count;
            learned++;
        }
        if (learned < 2U) { return false; }
        const float start = (float)atan2(sx, sy) * DEG_PER_RAD;
        double squares = 0.0;
        for (unsigned k = 0; k < n; k++) {
            const double count = weight != NULL ? (double)weight[sig[k]] : 1.0;
            if (!known(cal->ball_deg[sig[k]]) || !(count > 0.0)) { continue; }
            const float e = wrap(cal->ball_deg[sig[k]] - way * step * (float)k - start);
            squares += count * e * e;
        }
        const float rms = (float)sqrt(squares / total);
        if (best_way == 0.0f || rms < best_rms) {
            best_way = way;
            best_start = start;
            best_rms = rms;
        }
    }
    *spread = best_rms;
    if (best_rms > TRACK_ORIENT_MAX_ORDER_RMS) { return false; }
    for (unsigned k = 0; k < n; k++) { cal->ball_deg[sig[k]] = wrap(best_start + best_way * step * (float)k); }
    return true;
}

bool track_orient_in_band_order(const track_orient_cal_t *cal)
{
    unsigned sig[TRACK_ORIENT_SIGS];
    const unsigned n = band_order(sig);
    if (n < 2U || cal->roll_gain == 0.0f) { return false; }
    for (unsigned k = 0; k < n; k++) {
        if (!known(cal->ball_deg[sig[k]])) { return false; }
    }
    const float step = 360.0f / (float)n;
    const float way = wrap(cal->ball_deg[sig[1]] - cal->ball_deg[sig[0]]) > 0.0f ? 1.0f : -1.0f;
    for (unsigned k = 1; k < n; k++) {
        if (fabsf(wrap(cal->ball_deg[sig[k]] - cal->ball_deg[sig[0]] - way * step * (float)k)) > 0.5f) {
            return false;
        }
    }
    return true;
}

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
