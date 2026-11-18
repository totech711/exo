#include "kinematics.h"
#include "arm_config.h"
#include <math.h>

#define KIN_PI 3.14159265f

typedef struct {
    float units_at_ref;
    float ref_deg;
    int dir;
    float units_min;
    float units_max;
} joint_cal_t;

static const joint_cal_t calibration[KIN_JOINTS] = {
    [KIN_BASE] = { ARM_BASE_UNITS_FORWARD, 0.0f, ARM_BASE_DIR,
                   ARM_BASE_UNITS_MIN, ARM_BASE_UNITS_MAX },
    [KIN_SHOULDER] = { ARM_SHOULDER_UNITS_VERTICAL, 90.0f, ARM_SHOULDER_DIR,
                       ARM_SHOULDER_UNITS_MIN, ARM_SHOULDER_UNITS_MAX },
    [KIN_ELBOW] = { ARM_ELBOW_UNITS_STRAIGHT, 0.0f, ARM_ELBOW_DIR,
                    ARM_ELBOW_UNITS_MIN, ARM_ELBOW_UNITS_MAX }
};

static float to_deg(float radians) { return radians * (180.0f / KIN_PI); }
static float to_rad(float degrees) { return degrees * (KIN_PI / 180.0f); }

static float clamp_unit(float value)
{
    if (value > 1.0f) { return 1.0f; }
    if (value < -1.0f) { return -1.0f; }
    return value;
}

static float angle_to_units(const joint_cal_t *cal, float angle)
{
    return cal->units_at_ref + (float)cal->dir * (to_deg(angle) - cal->ref_deg) * ARM_UNITS_PER_DEG;
}

static float units_to_angle(const joint_cal_t *cal, float units)
{
    return to_rad(cal->ref_deg + (units - cal->units_at_ref) / ((float)cal->dir * ARM_UNITS_PER_DEG));
}

kin_polar_t kin_cartesian_to_polar(float x, float y, float z)
{
    float horizontal = sqrtf(x * x + y * y);
    kin_polar_t polar = {
        .r = sqrtf(horizontal * horizontal + z * z),
        .theta = atan2f(y, x),
        .phi = atan2f(z, horizontal)
    };
    return polar;
}

void kin_polar_to_cartesian(kin_polar_t polar, float *x, float *y, float *z)
{
    float horizontal = polar.r * cosf(polar.phi);
    *x = horizontal * cosf(polar.theta);
    *y = horizontal * sinf(polar.theta);
    *z = polar.r * sinf(polar.phi);
}

kin_status_t kin_joints_to_units(const kin_joints_t *joints, kin_units_t *units)
{
    float values[KIN_JOINTS];
    for (int joint = 0; joint < KIN_JOINTS; ++joint) {
        const joint_cal_t *cal = &calibration[joint];
        values[joint] = angle_to_units(cal, joints->angle[joint]);
        if (values[joint] < cal->units_min || values[joint] > cal->units_max) {
            return (kin_status_t)(KIN_BASE_LIMIT + joint);
        }
    }
    for (int joint = 0; joint < KIN_JOINTS; ++joint) {
        units->value[joint] = (uint16_t)(values[joint] + 0.5f);
    }
    return KIN_OK;
}

kin_status_t kin_solve(kin_polar_t target, kin_joints_t *joints, kin_units_t *units)
{
    const float upper = ARM_UPPER_ARM_MM;
    const float fore = ARM_FOREARM_MM;

    if (target.r > upper + fore) { return KIN_TOO_FAR; }
    if (target.r < kin_limits().r_min || target.r <= 0.0f) { return KIN_TOO_CLOSE; }

    float bend = KIN_PI - acosf(clamp_unit(
        (upper * upper + fore * fore - target.r * target.r) / (2.0f * upper * fore)));
    float offset = acosf(clamp_unit(
        (upper * upper + target.r * target.r - fore * fore) / (2.0f * upper * target.r)));

    kin_status_t first_status = KIN_OK;
    for (int sign = 1; sign >= -1; sign -= 2) {
        kin_joints_t candidate = { .angle = {
            [KIN_BASE] = target.theta,
            [KIN_SHOULDER] = target.phi + (float)sign * offset,
            [KIN_ELBOW] = (float)sign * bend
        } };
        kin_units_t candidate_units;
        kin_status_t status = kin_joints_to_units(&candidate, &candidate_units);
        if (status == KIN_OK) {
            *joints = candidate;
            *units = candidate_units;
            return KIN_OK;
        }
        if (sign == 1) { first_status = status; }
    }
    return first_status;
}

void kin_forward(const kin_joints_t *joints, float *x, float *y, float *z)
{
    float shoulder = joints->angle[KIN_SHOULDER];
    float forearm = shoulder - joints->angle[KIN_ELBOW];
    float horizontal = ARM_UPPER_ARM_MM * cosf(shoulder) + ARM_FOREARM_MM * cosf(forearm);
    *x = horizontal * cosf(joints->angle[KIN_BASE]);
    *y = horizontal * sinf(joints->angle[KIN_BASE]);
    *z = ARM_UPPER_ARM_MM * sinf(shoulder) + ARM_FOREARM_MM * sinf(forearm);
}

kin_limits_t kin_limits(void)
{
    const float upper = ARM_UPPER_ARM_MM;
    const float fore = ARM_FOREARM_MM;
    kin_limits_t limits = { .r_max = upper + fore };
    for (int joint = 0; joint < KIN_JOINTS; ++joint) {
        const joint_cal_t *cal = &calibration[joint];
        float a = units_to_angle(cal, cal->units_min);
        float b = units_to_angle(cal, cal->units_max);
        limits.angle_min[joint] = (a < b) ? a : b;
        limits.angle_max[joint] = (a < b) ? b : a;
    }

    /* The tightest fold the elbow servo allows sets the minimum reach. */
    float max_bend = fmaxf(fabsf(limits.angle_min[KIN_ELBOW]), fabsf(limits.angle_max[KIN_ELBOW]));
    if (max_bend > KIN_PI) { max_bend = KIN_PI; }
    limits.r_min = sqrtf(fmaxf(0.0f, upper * upper + fore * fore + 2.0f * upper * fore * cosf(max_bend)));
    return limits;
}

const char *kin_status_text(kin_status_t status)
{
    switch (status) {
    case KIN_OK: return "ok";
    case KIN_TOO_FAR: return "out of reach (r too large)";
    case KIN_TOO_CLOSE: return "too close to the shoulder (r too small)";
    case KIN_BASE_LIMIT: return "base servo (6) out of range";
    case KIN_SHOULDER_LIMIT: return "shoulder servo (5) out of range";
    case KIN_ELBOW_LIMIT: return "elbow servo (4) out of range";
    }
    return "unknown";
}
