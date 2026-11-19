#include "arm_calibration.h"
#include "arm_config.h"
#include <math.h>
#include <stddef.h>

typedef struct { uint16_t units; float degrees; } point_t;
typedef struct {
    const point_t *points;
    size_t count;
    uint16_t minimum, maximum;
} calibration_t;

/* Raw measurements and regression summaries: context/servo-calibration.md. */
static const point_t gripper[] = {{0, 0}, {1000, 240}}; /* Unmeasured fallback. */
static const point_t roll[] = {{0, 0}, {100, 18}, {300, 68}, {500, 116}, {750, 176}, {1000, 236}};
static const point_t wrist[] = {{0, -120}, {100, -95}, {250, -59}, {500, 0}, {700, 50}, {800, 75}, {945, 110}};
static const point_t elbow[] = {{0, 120}, {250, 57}, {483, 0}, {600, -27}, {700, -50}, {750, -65}, {800, -75}, {1000, -125}};
static const point_t shoulder[] = {{140, 180}, {200, 165}, {300, 140}, {400, 115}, {500, 90}, {840, 0}};
static const point_t base[] = {{0, -120}, {250, -60}, {500, 0}, {750, 60}, {1000, 120}};

#define CAL(points_, min_, max_) {points_, sizeof(points_) / sizeof((points_)[0]), min_, max_}
static const calibration_t calibration[7] = {
    [1] = CAL(gripper, 0, 1000),
    [ARM_ROLL_ID] = CAL(roll, ARM_ROLL_UNITS_MIN, ARM_ROLL_UNITS_MAX),
    [ARM_WRIST_ID] = CAL(wrist, ARM_WRIST_UNITS_MIN, ARM_WRIST_UNITS_MAX),
    [ARM_ELBOW_ID] = CAL(elbow, ARM_ELBOW_UNITS_MIN, ARM_ELBOW_UNITS_MAX),
    [ARM_SHOULDER_ID] = CAL(shoulder, ARM_SHOULDER_UNITS_MIN, ARM_SHOULDER_UNITS_MAX),
    [ARM_BASE_ID] = CAL(base, ARM_BASE_UNITS_MIN, ARM_BASE_UNITS_MAX)
};

bool arm_servo_units_limits(uint8_t id, uint16_t *minimum, uint16_t *maximum)
{
    if (id < 1U || id > 6U) { return false; }
    *minimum = calibration[id].minimum;
    *maximum = calibration[id].maximum;
    return true;
}

bool arm_servo_angle(uint8_t id, uint16_t units, float *degrees)
{
    uint16_t minimum, maximum;
    if (!arm_servo_units_limits(id, &minimum, &maximum) || units < minimum || units > maximum) { return false; }
    const calibration_t *cal = &calibration[id];
    for (size_t i = 1; i < cal->count; ++i) {
        point_t a = cal->points[i - 1], b = cal->points[i];
        if (units >= a.units && units <= b.units) {
            *degrees = a.degrees + (units - a.units) * (b.degrees - a.degrees) / (b.units - a.units);
            return true;
        }
    }
    return false;
}

bool arm_servo_position(uint8_t id, float degrees, uint16_t *units)
{
    uint16_t minimum, maximum;
    float at_min, at_max;
    if (!isfinite(degrees) || !arm_servo_units_limits(id, &minimum, &maximum) ||
        !arm_servo_angle(id, minimum, &at_min) || !arm_servo_angle(id, maximum, &at_max)) { return false; }
    float low = fminf(at_min, at_max), high = fmaxf(at_min, at_max);
    /* Tolerate only floating-point roundoff at an exact angular endpoint. */
    if (degrees < low - 0.0001f || degrees > high + 0.0001f) { return false; }
    degrees = fmaxf(low, fminf(high, degrees));
    const calibration_t *cal = &calibration[id];
    for (size_t i = 1; i < cal->count; ++i) {
        point_t a = cal->points[i - 1], b = cal->points[i];
        if (degrees >= fminf(a.degrees, b.degrees) && degrees <= fmaxf(a.degrees, b.degrees)) {
            float value = a.units + (degrees - a.degrees) * (b.units - a.units) / (b.degrees - a.degrees);
            uint16_t rounded = (uint16_t)lroundf(value);
            if (rounded < minimum || rounded > maximum) { return false; }
            *units = rounded;
            return true;
        }
    }
    return false;
}

bool arm_servo_speed_distance(uint8_t id, uint16_t from, uint16_t to, float *degrees)
{
    uint16_t minimum, maximum;
    if (!arm_servo_units_limits(id, &minimum, &maximum) ||
        from < minimum || from > maximum || to < minimum || to > maximum) { return false; }
    uint16_t low = from < to ? from : to, high = from > to ? from : to;
    float max_slope = 0.0f;
    const calibration_t *cal = &calibration[id];
    for (size_t i = 1; i < cal->count; ++i) {
        point_t a = cal->points[i - 1], b = cal->points[i];
        if (low < b.units && high > a.units) {
            float slope = fabsf((b.degrees - a.degrees) / (b.units - a.units));
            max_slope = fmaxf(max_slope, slope);
        }
    }
    *degrees = (high - low) * max_slope;
    return true;
}
