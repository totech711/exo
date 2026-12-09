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

/* x = the part of along at right angles to z, as a unit vector. False if it is
   under min (along nearly parallel to z). */
static bool across(const float along[3], const float z[3], float min, float x[3])
{
    const float d = dot(along, z);
    float v[3];
    for (unsigned i = 0; i < 3U; i++) { v[i] = along[i] - d * z[i]; }
    if (!(sqrtf(dot(v, v)) >= min)) { return false; }
    return unit(v, x);
}

bool tilt_mount_from_level(const float up_level[3], const tilt_mount_t *base, tilt_mount_t *mount)
{
    float z[3], x[3];
    if (!unit(up_level, z) || !across(base->axis[0], z, 0.3f, x)) { return false; }
    set_axes(x, z, mount);
    return true;
}

bool tilt_mount_from_poses(const float up_level[3], const float up_tilted[3], tilt_mount_t *mount,
                           float *tilt_deg)
{
    float z[3], t[3], x[3];
    *tilt_deg = 0.0f;
    if (!unit(up_level, z) || !unit(up_tilted, t)) { return false; }
    /* Tilting the fingers up moves up toward the fingers: the change is along x. */
    float v[3];
    const float d = dot(t, z);
    for (unsigned i = 0; i < 3U; i++) { v[i] = t[i] - d * z[i]; }
    *tilt_deg = atan2f(sqrtf(dot(v, v)), d) * DEG_PER_RAD;
    if (*tilt_deg < TILT_MIN_TILT_DEG || !across(t, z, 1e-3f, x)) { return false; }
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
