#include "kinematics.h"
#include "arm_config.h"
#include "arm_calibration.h"
#include <math.h>
#include <stddef.h>

#define KIN_PI 3.14159265f

static const uint8_t joint_ids[KIN_JOINTS] = {
    ARM_BASE_ID, ARM_SHOULDER_ID, ARM_ELBOW_ID
};

static float to_deg(float radians) { return radians * (180.0f / KIN_PI); }
static float to_rad(float degrees) { return degrees * (KIN_PI / 180.0f); }

static float clamp_unit(float value)
{
    if (value > 1.0f) { return 1.0f; }
    if (value < -1.0f) { return -1.0f; }
    return value;
}


// horizontal: horizontal distance from the base axis
// r: straight line distance from shoulder to target
// theta: horizontal rotation angle (azimuth)
// phi: elevation angle of the target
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
    kin_units_t candidate;
    for (int joint = 0; joint < KIN_JOINTS; ++joint) {
        if (!arm_servo_position(joint_ids[joint], to_deg(joints->angle[joint]), &candidate.value[joint])) {
            return (kin_status_t)(KIN_BASE_LIMIT + joint);
        }
    }
    *units = candidate;
    return KIN_OK;
}

// Takes in the target coordinates in polar form as the input
// updates the joint angles, joint angle (servo units), the wrist rotation and hand orientation
static kin_status_t solve(kin_polar_t target, kin_joints_t *joints,
                           kin_units_t *units, kin_wrist_t *wrist, float hand_pitch)
{
    // shoulder to elbow
    const float upper = ARM_UPPER_ARM_MM;

    // elbow to wrist
    const float fore = ARM_FOREARM_MM;

    // check that the motion range is reasonable
    if (target.r > upper + fore) { return KIN_TOO_FAR; }
    if (target.r < kin_limits().r_min || target.r <= 0.0f) { return KIN_TOO_CLOSE; }

    // elbow defines 0 deg as a straight arm
    // This finds how much the elbow has to bend to reach target position
    float bend = KIN_PI - acosf(clamp_unit(
        (upper * upper + fore * fore - target.r * target.r) / (2.0f * upper * fore)));

    // offset is the angle between the upper arm and the line from shoulder to target
    // KEY: This is not the shoulder angle. Should angle is the elevation angle (phi) + the offset
    float offset = acosf(clamp_unit(
        (upper * upper + target.r * target.r - fore * fore) / (2.0f * upper * target.r)));
    
    // status is good
    kin_status_t first_status = KIN_OK;

    // 0: Base faces towards target
    // 1: Base faces away from the target -> arm reaches backward
    for (int reversed = 0; reversed < 2; ++reversed) {
        /* Turning the base by pi and reflecting elevation about pi/2
           preserves XYZ while allowing the arm to reach behind the base. */

        // When reversed = 0: theta_base = theta_targ
        // When reversed = 1: theta_base = theta_targ + 180
        float base = reversed ? remainderf(target.theta + KIN_PI, 2.0f * KIN_PI) : target.theta;

        // Reversing the base direction means reflecting the elevation angle
        float elevation = reversed ? KIN_PI - target.phi : target.phi;

        // sign = 1: elbow up
        // sign = -1: elbow down
        for (int sign = 1; sign >= -1; sign -= 2) {
            kin_joints_t candidate = { .angle = {
                [KIN_BASE] = base,
                [KIN_SHOULDER] = elevation + (float)sign * offset,
                [KIN_ELBOW] = -(float)sign * bend
            } };

            // candidate has the joint angles in radians 

            // kin_joints_to_units converts the angles to servo position units
            // kin_joints_to_units checks if the angles are in the servo limits
            kin_units_t candidate_units;
            kin_status_t status = kin_joints_to_units(&candidate, &candidate_units);
            kin_wrist_t candidate_wrist = {0};

            
            if (status == KIN_OK && wrist != NULL) {
                candidate_wrist.angle = hand_pitch - (candidate.angle[KIN_SHOULDER] + candidate.angle[KIN_ELBOW]);
                if (!arm_servo_position(ARM_WRIST_ID, to_deg(candidate_wrist.angle), &candidate_wrist.units)) {
                    status = KIN_WRIST_LIMIT;
                }
            }
            if (status == KIN_OK) {
                *joints = candidate;
                *units = candidate_units;
                if (wrist != NULL) { *wrist = candidate_wrist; }
                return KIN_OK;
            }
            if (reversed == 0 && sign == 1) { first_status = status; }

            // Output
            // joint angles
            // joint units
            // wrist
        }
    }
    return first_status;
}

kin_status_t kin_solve(kin_polar_t target, kin_joints_t *joints, kin_units_t *units)
{
    return solve(target, joints, units, NULL, 0.0f);
}

kin_status_t kin_solve_level(kin_polar_t target, kin_joints_t *joints,
                             kin_units_t *units, kin_wrist_t *wrist)
{
    return solve(target, joints, units, wrist, 0.0f);
}

// target is the xyz target position of the wrist servo
// preferred (the palm down and pointing in the direction of the base or down and pointing in the direction opposite to the base)
// joints give the angles for BASE, SHOULDER, ELBOW
// units is joints in servo units 
// hand gives wrist angle, the units of rotation and the orientation of the hand with respect to the base
kin_status_t kin_solve_level_preferred(kin_polar_t target, kin_hand_orientation_t preferred,
                                       kin_joints_t *joints, kin_units_t *units, kin_hand_t *hand)
{   

    // Initially OK
    kin_status_t first_status = KIN_OK;

    // Two attemps
    for (unsigned attempt = 0; attempt < 2U; ++attempt) {

        // if preferred hand orientation fails after 1st attempt use the opposite of preferred
        kin_hand_orientation_t orientation = attempt == 0U ? preferred :
            (preferred == KIN_HAND_FORWARD ? KIN_HAND_BACKWARD : KIN_HAND_FORWARD);

        // pitch is hand orientation with respect to the base's current forward direction
        // if backwards it will be pointing towards the base itself
        // if KIN_HAND_FORWARD it points in the same direction as the base
        float pitch = orientation == KIN_HAND_BACKWARD ? KIN_PI : 0.0f;

        // roll here is the rotation of the hand wrt to the axis from wrist to the fingertips
        float roll = orientation == KIN_HAND_BACKWARD ? ARM_HAND_BACKWARD_ROLL_DEG : ARM_HAND_FORWARD_ROLL_DEG;

        kin_joints_t candidate;
        kin_units_t candidate_units;
        kin_hand_t candidate_hand = {.orientation = orientation};

        // Find the joint angles, servo units, and wrist struct
        kin_status_t status = solve(target, &candidate, &candidate_units, &candidate_hand.wrist, pitch);

        // check if the roll is a valid angle and check if the solved angles for the joints are valid
        if (status == KIN_OK && !arm_servo_position(ARM_ROLL_ID, roll, &candidate_hand.roll_units)) {
            status = KIN_ROLL_LIMIT;
        }

        // Update everything and return
        if (status == KIN_OK) {
            *joints = candidate;
            *units = candidate_units;
            *hand = candidate_hand;
            return KIN_OK;
        }
        if (attempt == 0U) { first_status = status; }
    }
    return first_status;
}

void kin_forward(const kin_joints_t *joints, float *x, float *y, float *z)
{
    float shoulder = joints->angle[KIN_SHOULDER];
    float forearm = shoulder + joints->angle[KIN_ELBOW];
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
        uint16_t minimum, maximum;
        float at_min, at_max;
        arm_servo_units_limits(joint_ids[joint], &minimum, &maximum);
        arm_servo_angle(joint_ids[joint], minimum, &at_min);
        arm_servo_angle(joint_ids[joint], maximum, &at_max);
        float a = to_rad(at_min), b = to_rad(at_max);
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
    case KIN_WRIST_LIMIT: return "wrist servo (3) cannot keep the hand level within its range";
    case KIN_ROLL_LIMIT: return "hand roll servo (2) out of range";
    }
    return "unknown";
}
