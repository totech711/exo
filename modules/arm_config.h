#ifndef ARM_CONFIG_H
#define ARM_CONFIG_H

/*
 * Arm geometry and servo calibration for inverse kinematics.
 *
 * Coordinate frame: the origin is the shoulder (servo 5) pivot, on the base
 * (servo 6) rotation axis. +x points forward when the base is at
 * ARM_BASE_UNITS_FORWARD, +y is to the arm's left, +z is up. Lengths are mm.
 *
 * Joint angles:
 *   base     - rotation from +x toward +y, seen from above (0 = forward)
 *   shoulder - upper arm elevation above horizontal, toward the base's
 *              forward direction (90 = straight up)
 *   elbow    - forearm bend relative to the upper arm (0 = straight,
 *              positive = forearm tips down/forward)
 *
 * Servo position units are 0..1000, about 0..240 degrees. Each joint's _DIR is
 * +1 if increasing units increases that joint's angle, -1 if it decreases it.
 */

/* Shoulder (servo 5) axis to elbow (servo 4) axis. */
#ifndef ARM_UPPER_ARM_MM
#define ARM_UPPER_ARM_MM 100.0f
#endif

/* Elbow (servo 4) axis to the tool point, with the wrist (servo 3) straight. */
#ifndef ARM_FOREARM_MM
#define ARM_FOREARM_MM 160.0f
#endif

#define ARM_BASE_ID     6U
#define ARM_SHOULDER_ID 5U
#define ARM_ELBOW_ID    4U

/* The wrist is held straight at startup so ARM_FOREARM_MM stays valid. */
#define ARM_WRIST_ID             3U
#define ARM_WRIST_UNITS_STRAIGHT 500U

#define ARM_UNITS_PER_DEG (1000.0f / 240.0f)

#define ARM_BASE_UNITS_FORWARD 500.0f
#define ARM_BASE_DIR           1
#define ARM_BASE_UNITS_MIN     0.0f
#define ARM_BASE_UNITS_MAX     1000.0f

#define ARM_SHOULDER_UNITS_VERTICAL 500.0f
#define ARM_SHOULDER_DIR            1
#define ARM_SHOULDER_UNITS_MIN      0.0f
#define ARM_SHOULDER_UNITS_MAX      1000.0f

#define ARM_ELBOW_UNITS_STRAIGHT 500.0f
#define ARM_ELBOW_DIR            1
#define ARM_ELBOW_UNITS_MIN      0.0f
#define ARM_ELBOW_UNITS_MAX      1000.0f

/* Servo travel time for each commanded target. */
#ifndef ARM_IK_MOVE_MS
#define ARM_IK_MOVE_MS 1000U
#endif

#endif
