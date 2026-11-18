#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <stdint.h>

enum { KIN_BASE, KIN_SHOULDER, KIN_ELBOW, KIN_JOINTS };

/* r in mm; theta (azimuth from +x toward +y) and phi (elevation above the
   horizontal plane) in radians. */
typedef struct { float r; float theta; float phi; } kin_polar_t;

/* Joint angles in radians, using the conventions in arm_config.h. */
typedef struct { float angle[KIN_JOINTS]; } kin_joints_t;

/* Servo positions, 0..1000. */
typedef struct { uint16_t value[KIN_JOINTS]; } kin_units_t;

typedef struct {
    float r_min;
    float r_max;
    float angle_min[KIN_JOINTS];
    float angle_max[KIN_JOINTS];
} kin_limits_t;

typedef enum {
    KIN_OK,
    KIN_TOO_FAR,
    KIN_TOO_CLOSE,
    KIN_BASE_LIMIT,
    KIN_SHOULDER_LIMIT,
    KIN_ELBOW_LIMIT
} kin_status_t;

kin_polar_t kin_cartesian_to_polar(float x, float y, float z);
void kin_polar_to_cartesian(kin_polar_t polar, float *x, float *y, float *z);

/* Elbow-up is tried first, then elbow-down. On failure, returns the elbow-up
   reason and leaves joints and units unchanged. */
kin_status_t kin_solve(kin_polar_t target, kin_joints_t *joints, kin_units_t *units);

kin_status_t kin_joints_to_units(const kin_joints_t *joints, kin_units_t *units);
void kin_forward(const kin_joints_t *joints, float *x, float *y, float *z);
kin_limits_t kin_limits(void);
const char *kin_status_text(kin_status_t status);

#endif
