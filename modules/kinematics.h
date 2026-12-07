#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <stdint.h>

enum { KIN_BASE, KIN_SHOULDER, KIN_ELBOW, KIN_JOINTS };

/* Target is the wrist (servo 3) axis. Origin: base rotation center in XY,
   shoulder rotation-center height in Z (assumes shoulder lies on base axis).
   r in mm; theta (azimuth from +x toward +y) and phi (elevation above the
   horizontal plane) in radians. */
typedef struct { float r; float theta; float phi; } kin_polar_t;

/* Joint angles in radians, using the conventions in arm_config.h. */
typedef struct { float angle[KIN_JOINTS]; } kin_joints_t;

/* Servo positions, 0..1000. */
typedef struct { uint16_t value[KIN_JOINTS]; } kin_units_t;

/* Wrist pitch relative to the forearm (positive tips the hand upward). */
typedef struct { float angle; uint16_t units; } kin_wrist_t;

/* Forward/backward are relative to the base's current forward direction. */
typedef enum { KIN_HAND_FORWARD, KIN_HAND_BACKWARD } kin_hand_orientation_t;
typedef struct {
    kin_wrist_t wrist;
    uint16_t roll_units;
    kin_hand_orientation_t orientation;
} kin_hand_t;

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
    KIN_ELBOW_LIMIT,
    KIN_WRIST_LIMIT,
    KIN_ROLL_LIMIT
} kin_status_t;

kin_polar_t kin_cartesian_to_polar(float x, float y, float z);
void kin_polar_to_cartesian(kin_polar_t polar, float *x, float *y, float *z);

/* Tries elbow-up, then elbow-down at the supplied base azimuth, then both
   with the base turned by pi and the arm reaching backward. On failure,
   returns the first candidate's reason and leaves joints and units unchanged. */
kin_status_t kin_solve(kin_polar_t target, kin_joints_t *joints, kin_units_t *units);

/* Also requires horizontal hand pitch: shoulder + elbow + wrist = 0.
   Tries alternate IK candidates when wrist travel prevents leveling. Outputs
   are unchanged on failure. Requires calibrated wrist pitch and neutral roll. */
kin_status_t kin_solve_level(kin_polar_t target, kin_joints_t *joints,
                             kin_units_t *units, kin_wrist_t *wrist);

/* Try every IK candidate with the preferred horizontal hand orientation
   before trying the other orientation. Forward uses pitch/roll 0/0 degrees;
   backward uses 180/180 to keep the palm down. All outputs are unchanged on
   failure. The caller remembers orientation only after completing the move. */
kin_status_t kin_solve_level_preferred(kin_polar_t target, kin_hand_orientation_t preferred,
                                       kin_joints_t *joints, kin_units_t *units, kin_hand_t *hand);

/* kin_solve_level_preferred, then the hand turned roll_deg (servo 2, from palm
   down) and tilted pitch_deg (servo 3, from level, + = fingers up). Each is
   limited to its servo's range instead of failing. Only the forward hand
   orientation is turned and tilted; backward stays level and palm down. */
kin_status_t kin_solve_hand(kin_polar_t target, kin_hand_orientation_t preferred, float roll_deg,
                            float pitch_deg, kin_joints_t *joints, kin_units_t *units, kin_hand_t *hand);

kin_status_t kin_joints_to_units(const kin_joints_t *joints, kin_units_t *units);
void kin_forward(const kin_joints_t *joints, float *x, float *y, float *z);
kin_limits_t kin_limits(void);
const char *kin_status_text(kin_status_t status);

#endif
