#include "hand_tilt.h"

#include <math.h>

#define DEG_PER_RAD 57.2957795f

static float dot(const float a[3], const float b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

/* out = v / |v|. False if v is zero. */
static bool unit(const float v[3], float out[3])
{
    const float n = sqrtf(dot(v, v));
    if (!(n > 0.0f)) { return false; }
    for (unsigned i = 0; i < 3U; i++) { out[i] = v[i] / n; }
    return true;
}

static void cross(const float a[3], const float b[3], float out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

/* Rows x, z given (unit, at right angles); y = z cross x. */
static void set_axes(const float x[3], const float z[3], tilt_mount_t *mount)
{
    float y[3];
    cross(z, x, y);
    for (unsigned i = 0; i < 3U; i++) {
        mount->axis[0][i] = x[i];
        mount->axis[1][i] = y[i];
        mount->axis[2][i] = z[i];
    }
}

void tilt_mount_default(tilt_mount_t *mount)
{
    const float along[3] = { TILT_FINGERS_X, TILT_FINGERS_Y, 0.0f }, z[3] = { 0.0f, 0.0f, 1.0f };
    float x[3];
    if (!unit(along, x)) { x[0] = 1.0f; x[1] = x[2] = 0.0f; }
    set_axes(x, z, mount);
}

static float angle_deg(const float a[3], const float b[3])     /* both unit */
{
    float c = dot(a, b);
    c = c > 1.0f ? 1.0f : (c < -1.0f ? -1.0f : c);
    return acosf(c) * DEG_PER_RAD;
}

static bool fail(tilt_fit_t *fit, tilt_fit_result_t result, tilt_pose_t pose, float off)
{
    fit->result = result;
    fit->pose = pose;
    fit->off_deg = off;
    return false;
}

bool tilt_mount_fit(const float up[TILT_POSES][3], tilt_pose_t through, tilt_mount_t *mount, tilt_fit_t *fit)
{
    for (unsigned p = 0; p < TILT_POSES; p++) { fit->tilt_deg[p] = 0.0f; }
    fit->result = TILT_FIT_OK;
    fit->pose = TILT_POSE_LEVEL;
    fit->off_deg = 0.0f;

    /* Level is z. In each tilted pose up moves away from z: toward the fingers
       when they tilt up, away from them when they tilt down, toward the hand's
       left when that side goes up. dir[p]: that move, as a unit vector at right
       angles to z. */
    float z[3], dir[TILT_POSES][3];
    if (!unit(up[TILT_POSE_LEVEL], z)) { return fail(fit, TILT_FIT_NO_READING, TILT_POSE_LEVEL, 0.0f); }
    for (unsigned p = TILT_POSE_FINGERS_UP; p <= (unsigned)through && p < TILT_POSES; p++) {
        float u[3], v[3];
        if (!unit(up[p], u)) { return fail(fit, TILT_FIT_NO_READING, (tilt_pose_t)p, 0.0f); }
        const float d = dot(u, z);
        for (unsigned i = 0; i < 3U; i++) { v[i] = u[i] - d * z[i]; }
        fit->tilt_deg[p] = atan2f(sqrtf(dot(v, v)), d) * DEG_PER_RAD;
        if (fit->tilt_deg[p] < TILT_MIN_TILT_DEG || !unit(v, dir[p])) {
            return fail(fit, TILT_FIT_TOO_LITTLE, (tilt_pose_t)p, 0.0f);
        }
    }
    if (through < TILT_POSE_FINGERS_DOWN) { return true; }

    /* The fingers' direction from each tilted pose (the turn's left cross z is
       the fingers' direction: y cross z = x). */
    float x_from[3][3];
    for (unsigned i = 0; i < 3U; i++) {
        x_from[0][i] = dir[TILT_POSE_FINGERS_UP][i];
        x_from[1][i] = -dir[TILT_POSE_FINGERS_DOWN][i];
    }
    float off = angle_deg(x_from[1], x_from[0]);
    if (off > 45.0f) { return fail(fit, TILT_FIT_WRONG_WAY, TILT_POSE_FINGERS_DOWN, off); }
    if (through < TILT_POSE_LEFT_UP) { return true; }

    float pitched[3], sum[3], x[3];
    for (unsigned i = 0; i < 3U; i++) { sum[i] = x_from[0][i] + x_from[1][i]; }
    (void)unit(sum, pitched);           /* the two are within 45 degrees, so not opposite */
    cross(dir[TILT_POSE_LEFT_UP], z, x_from[2]);
    off = angle_deg(x_from[2], pitched);
    if (off > 45.0f) { return fail(fit, TILT_FIT_WRONG_WAY, TILT_POSE_LEFT_UP, off); }

    for (unsigned i = 0; i < 3U; i++) { sum[i] = x_from[0][i] + x_from[1][i] + x_from[2][i]; }
    (void)unit(sum, x);
    float worst = 0.0f;
    tilt_pose_t worst_pose = TILT_POSE_FINGERS_UP;
    for (unsigned k = 0; k < 3U; k++) {
        const float a = angle_deg(x_from[k], x);
        if (a > worst) {
            worst = a;
            worst_pose = (tilt_pose_t)(TILT_POSE_FINGERS_UP + k);
        }
    }
    if (worst > TILT_FIT_MAX_DEG) { return fail(fit, TILT_FIT_DISAGREE, worst_pose, worst); }
    fit->off_deg = worst;
    set_axes(x, z, mount);
    return true;
}

void tilt_filter_init(tilt_filter_t *filter)
{
    filter->up[0] = filter->up[1] = 0.0f;
    filter->up[2] = 1.0f;
    filter->g = 0.0f;
    filter->started = false;
}

void tilt_filter_update(tilt_filter_t *filter, const float reading[3], float dt_ms)
{
    float r[3];
    const float size = sqrtf(dot(reading, reading));
    if (!unit(reading, r)) { return; }
    if (!filter->started) {
        for (unsigned i = 0; i < 3U; i++) { filter->up[i] = r[i]; }
        filter->g = size;
        filter->started = true;
        return;
    }
    if (dt_ms < 0.0f) { dt_ms = 0.0f; }
    filter->g += (size - filter->g) * dt_ms / (TILT_G_MS + dt_ms);

    /* Trust a reading less the farther it is from 1 g. */
    const float trust = 1.0f - fabsf(size / filter->g - 1.0f) / TILT_MAX_ACCEL;
    if (!(trust > 0.0f)) { return; }
    const float k = trust * dt_ms / (TILT_FILTER_MS + dt_ms);
    float up[3];
    for (unsigned i = 0; i < 3U; i++) { up[i] = filter->up[i] + k * (r[i] - filter->up[i]); }
    (void)unit(up, filter->up);
}

bool tilt_angles(const tilt_mount_t *mount, const float up[3], tilt_angles_t *angles)
{
    float h[3], u[3];
    for (unsigned i = 0; i < 3U; i++) { h[i] = dot(mount->axis[i], up); }
    if (!unit(h, u)) { return false; }
    const float s = u[0] > 1.0f ? 1.0f : u[0] < -1.0f ? -1.0f : u[0];
    angles->pitch_deg = asinf(s) * DEG_PER_RAD;
    /* Up seen across the fingers: palm down it is along z; the left side up
       moves it toward y. */
    const float side = sqrtf(u[1] * u[1] + u[2] * u[2]);
    angles->roll_ok = side >= cosf(TILT_ROLL_MAX_PITCH_DEG / DEG_PER_RAD);
    angles->roll_deg = angles->roll_ok ? atan2f(u[1], u[2]) * DEG_PER_RAD : 0.0f;
    return true;
}
