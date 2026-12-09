#ifndef ARM_CONFIG_H
#define ARM_CONFIG_H

/*
 * Arm geometry and servo calibration for inverse kinematics.
 *
 * Origin: XY is the base (servo 6) rotation center; Z is the height of the
 * shoulder (servo 5) rotation center. The model assumes servo 5 lies on the
 * base rotation axis. +x is the direction at ID6=500, ID5=840; +y is CCW
 * from +x when viewed from above; +z is up (ID5=500). Lengths are mm.
 * X/Y/Z targets the center of the wrist (servo 3) rotation axis.
 *
 * Joint angles:
 *   base     - rotation from +x toward +y, seen from above (0 = forward)
 *   shoulder - upper arm elevation above horizontal, toward the base's
 *              forward direction (90 = straight up)
 *   elbow    - forearm relative to upper arm (0 = aligned, positive tips up)
 *   wrist    - hand pitch relative to forearm (0 = aligned, positive tips up)
 *   roll     - at shoulder=90, elbow=wrist=0: 0 means palm toward +x;
 *              positive rotates CCW about +z like the base
 *
 * All measured mappings are in arm_calibration.c. Servo 5 and servo 4 angles
 * DECREASE as raw position increases. See context/servo-calibration.md.
 */

/* Shoulder (servo 5) axis to elbow (servo 4) axis; confirmed center-to-center. */
#ifndef ARM_UPPER_ARM_MM
#define ARM_UPPER_ARM_MM 100.0f
#endif

/* Elbow (servo 4) axis to wrist (servo 3) axis; reported axis-to-axis length. */
#ifndef ARM_FOREARM_MM
#define ARM_FOREARM_MM 95.0f
#endif

#define ARM_BASE_ID     6U
#define ARM_SHOULDER_ID 5U
#define ARM_ELBOW_ID    4U

/* Wrist pitch does not change the modeled wrist-axis position. */
#define ARM_WRIST_ID             3U
#define ARM_WRIST_UNITS_STRAIGHT 500U
#define ARM_WRIST_UNITS_MIN      0U
#define ARM_WRIST_UNITS_MAX      945U

#define ARM_ROLL_ID              2U
#define ARM_ROLL_UNITS_MIN       0U
#define ARM_ROLL_UNITS_MAX       1000U
/* Servo 2's angle with the palm down, for the two horizontal hand-pitch
   orientations. Since December 8, 2026 the hand is mounted turned 90 degrees
   from palm down at servo 2 = 0, so palm down is near 90 degrees. Servo 2 going
   up turns the hand clockwise as the user sees it when calibrating (December 9).
   At 90 (about 392) the palm sat about 5 degrees clockwise (December 9), so it is
   85, about 371: the hand turns 85 degrees counterclockwise (to servo 2 = 0) and
   about 151 clockwise (to 1000). Orientation pose 4 turns 80 degrees
   counterclockwise (camera/source/hand_orient.c), so keep this at 80 or more. If
   the palm is not flat at home (117 0 43), set this to the servo 2 angle where it
   is: lower turns it counterclockwise. The backward orientation needs palm
   down 180 degrees further, beyond servo 2's travel (0..236 degrees), so the arm
   does not use it: a target only it reaches fails with KIN_ROLL_LIMIT. */
#ifndef ARM_HAND_FORWARD_ROLL_DEG
#define ARM_HAND_FORWARD_ROLL_DEG  85.0f
#endif
#ifndef ARM_HAND_BACKWARD_ROLL_DEG
#define ARM_HAND_BACKWARD_ROLL_DEG (ARM_HAND_FORWARD_ROLL_DEG + 180.0f)
#endif
/* How far servo 3 tilts the hand from level for palm down (degrees, + = up,
   - = down), when following the cameras (DEMO=track); the hand's roll and pitch
   are measured from palm down. 0 for the robotic hand as mounted since
   December 6, 2026 (turned on servo 2 on December 8): palm parallel to servo 2's
   axis, palm down when level and servo 2 is at ARM_HAND_FORWARD_ROLL_DEG. Servo 2 then turns the hand like a
   forearm. A hand whose palm faces along servo 2's axis would need -90, and
   servo 2 could then only spin it about the palm (context/dual-board-debug.md). */
#ifndef ARM_HAND_PALM_DOWN_PITCH_DEG
#define ARM_HAND_PALM_DOWN_PITCH_DEG 0.0f
#endif
/* The glove IMU's roll (library/hand_tilt.h: + = the thumb side up) times this
   is the arm's roll (+ = servo 2 up), for ORIENT=glove and ORIENT=imu. 1: the
   same sign. -1 turns the arm's hand the other way, if it turns opposite to
   yours with the IMU calibrated. Set in the root Makefile; only the arm needs
   flashing. */
#ifndef IMU_ROLL_SIGN
#define IMU_ROLL_SIGN 1
#endif
#if IMU_ROLL_SIGN != 1 && IMU_ROLL_SIGN != -1
#error "IMU_ROLL_SIGN must be 1 or -1"
#endif

#define ARM_BASE_UNITS_FORWARD 500.0f
#define ARM_BASE_UNITS_MIN     0U
#define ARM_BASE_UNITS_MAX     1000U

#define ARM_SHOULDER_UNITS_VERTICAL 500.0f
#define ARM_SHOULDER_UNITS_MIN      140U
#define ARM_SHOULDER_UNITS_MAX      840U

#define ARM_ELBOW_UNITS_STRAIGHT 483.0f
#define ARM_ELBOW_UNITS_MIN      0U
#define ARM_ELBOW_UNITS_MAX      1000U

/* Maximum commanded joint speed; Makefile passes this for DEMO=ik.
   At least 10 deg/s lets the worst calibrated startup budget (300 degrees
   for ID4's steepest segment over full raw travel) fit the protocol's
   30000 ms duration limit. Use whole degrees/second. */
#ifndef ARM_SPEED_DEG_S
#define ARM_SPEED_DEG_S 30
#endif
#if ARM_SPEED_DEG_S < 10 || ARM_SPEED_DEG_S > 240
#error "ARM_SPEED_DEG_S must be a whole number from 10 to 240 degrees/second"
#endif

#endif
