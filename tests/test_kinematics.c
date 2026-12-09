#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "modules/arm_config.h"
#include "modules/arm_calibration.h"
#include "modules/kinematics.h"

#define PI 3.14159265f

static int near(float a, float b, float tolerance) { return fabsf(a - b) <= tolerance; }
static float deg(float radians) { return radians * 180.0f / PI; }

static float folded_reach(void)
{
    kin_limits_t limits = kin_limits();
    return limits.r_min + (limits.r_max - limits.r_min) / 12.0f;
}

static void test_cartesian_to_polar(void)
{
    kin_polar_t p = kin_cartesian_to_polar(100.0f, 0.0f, 0.0f);
    assert(near(p.r, 100.0f, 1e-3f) && near(p.theta, 0.0f, 1e-5f) && near(p.phi, 0.0f, 1e-5f));

    p = kin_cartesian_to_polar(0.0f, 100.0f, 0.0f);
    assert(near(deg(p.theta), 90.0f, 1e-3f) && near(p.phi, 0.0f, 1e-5f));

    p = kin_cartesian_to_polar(0.0f, 0.0f, 100.0f);
    assert(near(p.r, 100.0f, 1e-3f) && near(deg(p.phi), 90.0f, 1e-3f));

    p = kin_cartesian_to_polar(-100.0f, 0.0f, 0.0f);
    assert(near(deg(p.theta), 180.0f, 1e-3f));

    p = kin_cartesian_to_polar(30.0f, 40.0f, 120.0f);
    assert(near(p.r, 130.0f, 1e-3f));

    float x, y, z;
    kin_polar_to_cartesian(kin_cartesian_to_polar(-45.0f, 70.0f, -20.0f), &x, &y, &z);
    assert(near(x, -45.0f, 1e-3f) && near(y, 70.0f, 1e-3f) && near(z, -20.0f, 1e-3f));
}

static void test_straight_up_is_reference_pose(void)
{
    kin_joints_t joints;
    kin_units_t units;
    kin_polar_t up = kin_cartesian_to_polar(0.0f, 0.0f, ARM_UPPER_ARM_MM + ARM_FOREARM_MM);
    assert(kin_solve(up, &joints, &units) == KIN_OK);
    assert(units.value[KIN_BASE] == (uint16_t)ARM_BASE_UNITS_FORWARD);
    assert(units.value[KIN_SHOULDER] == (uint16_t)ARM_SHOULDER_UNITS_VERTICAL);
    assert(units.value[KIN_ELBOW] == (uint16_t)ARM_ELBOW_UNITS_STRAIGHT);
    float x, y, z;
    kin_forward(&joints, &x, &y, &z);
    assert(near(x, 0.0f, 0.01f) && near(y, 0.0f, 0.01f));
    assert(near(z, ARM_UPPER_ARM_MM + ARM_FOREARM_MM, 0.01f));
}

static void test_round_trip_grid(void)
{
    unsigned solved = 0;
    const float step = (ARM_UPPER_ARM_MM + ARM_FOREARM_MM) / 15.0f;
    for (int ix = -15; ix <= 15; ++ix) {
        for (int iy = -15; iy <= 15; ++iy) {
            for (int iz = -15; iz <= 15; ++iz) {
                float x = ix * step, y = iy * step, z = iz * step;
                kin_joints_t joints;
                kin_units_t units;
                if (kin_solve(kin_cartesian_to_polar(x, y, z), &joints, &units) != KIN_OK) { continue; }
                float fx, fy, fz;
                kin_forward(&joints, &fx, &fy, &fz);
                assert(near(fx, x, 0.5f) && near(fy, y, 0.5f) && near(fz, z, 0.5f));
                for (int joint = 0; joint < KIN_JOINTS; ++joint) { assert(units.value[joint] <= 1000U); }
                const uint8_t ids[] = {6, 5, 4};
                for (int joint = 0; joint < KIN_JOINTS; ++joint) {
                    float angle;
                    assert(arm_servo_angle(ids[joint], units.value[joint], &angle));
                    joints.angle[joint] = angle * PI / 180.0f;
                }
                kin_forward(&joints, &fx, &fy, &fz);
                assert(near(fx, x, 1.0f) && near(fy, y, 1.0f) && near(fz, z, 1.0f));
                ++solved;
            }
        }
    }
    assert(solved > 1000U);
}

static void test_rejections(void)
{
    kin_joints_t joints = { { 0 } };
    kin_units_t units = { { 123, 456, 789 } };
    float reach = ARM_UPPER_ARM_MM + ARM_FOREARM_MM;

    assert(kin_solve(kin_cartesian_to_polar(reach + 1.0f, 0.0f, 0.0f), &joints, &units) == KIN_TOO_FAR);
    assert(kin_solve(kin_cartesian_to_polar(1.0f, 0.0f, 0.0f), &joints, &units) == KIN_TOO_CLOSE);
    assert(kin_solve(kin_cartesian_to_polar(50.0f, 50.0f, 50.0f), &joints, &units) == KIN_TOO_CLOSE);
    /* The reversed base also fails here: the shoulder cannot reach this low. */
    kin_polar_t low_target = { reach - 1.0f, -179.0f * PI / 180.0f, -84.0f * PI / 180.0f };
    assert(kin_solve(low_target, &joints, &units) == KIN_BASE_LIMIT);
    assert(joints.angle[0] == 0.0f && joints.angle[1] == 0.0f && joints.angle[2] == 0.0f);
    assert(units.value[0] == 123 && units.value[1] == 456 && units.value[2] == 789);
}

static void test_elbow_down_fallback(void)
{
    kin_joints_t joints;
    kin_units_t units;
    kin_polar_t target = { folded_reach(), 0.0f, 170.0f * PI / 180.0f };
    assert(kin_solve(target, &joints, &units) == KIN_OK);
    assert(joints.angle[KIN_ELBOW] > 0.0f);

    float x, y, z, fx, fy, fz;
    kin_polar_to_cartesian(target, &x, &y, &z);
    kin_forward(&joints, &fx, &fy, &fz);
    assert(near(fx, x, 0.5f) && near(fy, y, 0.5f) && near(fz, z, 0.5f));
}

static void test_backward_reach(void)
{
    /* Scale the original p 150 0 170 regression to the configured links.
       Cover both sides of the azimuth wrap, above and below the shoulder. */
    for (int azimuth = -45; azimuth <= 45; azimuth += 45) {
        for (int elevation = 170; elevation <= 190; elevation += 20) {
            kin_polar_t polar = { folded_reach(), azimuth * PI / 180.0f, elevation * PI / 180.0f };
            kin_joints_t polar_joints, cartesian_joints;
            kin_units_t polar_units, cartesian_units;
            float x, y, z, fx, fy, fz;
            kin_polar_to_cartesian(polar, &x, &y, &z);
            assert(kin_solve(polar, &polar_joints, &polar_units) == KIN_OK);
            assert(kin_solve(kin_cartesian_to_polar(x, y, z), &cartesian_joints, &cartesian_units) == KIN_OK);
            kin_forward(&cartesian_joints, &fx, &fy, &fz);
            assert(near(fx, x, 0.01f) && near(fy, y, 0.01f) && near(fz, z, 0.01f));
            for (int joint = 0; joint < KIN_JOINTS; ++joint) {
                assert(cartesian_units.value[joint] == polar_units.value[joint]);
            }
        }
    }

    /* Scale the reachable point previously used as a base-limit rejection. */
    kin_joints_t joints;
    kin_units_t units;
    float x, y, z;
    assert(kin_solve(kin_cartesian_to_polar(-folded_reach(), -1.0f, 0.0f), &joints, &units) == KIN_OK);
    kin_forward(&joints, &x, &y, &z);
    assert(near(x, -folded_reach(), 0.01f) && near(y, -1.0f, 0.01f) && near(z, 0.0f, 0.01f));
}

static void test_limits(void)
{
    kin_limits_t limits = kin_limits();
    kin_joints_t joints;
    kin_units_t units;
    assert(kin_solve(kin_cartesian_to_polar(limits.r_min + 0.5f, 0.0f, 0.0f), &joints, &units) == KIN_OK);
    assert(kin_solve(kin_cartesian_to_polar(limits.r_min - 0.5f, 0.0f, 0.0f), &joints, &units) != KIN_OK);
    assert(near(limits.r_max, ARM_UPPER_ARM_MM + ARM_FOREARM_MM, 1e-3f));
    assert(near(deg(limits.angle_min[KIN_BASE]), -120.0f, 0.01f));
    assert(near(deg(limits.angle_max[KIN_BASE]), 120.0f, 0.01f));
    assert(near(deg(limits.angle_min[KIN_SHOULDER]), 0.0f, 0.01f));
    assert(near(deg(limits.angle_max[KIN_SHOULDER]), 180.0f, 0.01f));
    assert(near(deg(limits.angle_min[KIN_ELBOW]), -125.0f, 0.01f));
    assert(near(deg(limits.angle_max[KIN_ELBOW]), 120.0f, 0.01f));
}

static void test_wrist_leveling(void)
{
    kin_joints_t joints;
    kin_units_t units;
    kin_wrist_t wrist;
    for (int y = 100; y <= 130; y += 30) {
        assert(kin_solve_level(kin_cartesian_to_polar(0.0f, (float)y, 0.0f),
                              &joints, &units, &wrist) == KIN_OK);
        float x, fy, z;
        kin_forward(&joints, &x, &fy, &z);
        assert(near(x, 0.0f, 0.01f) && near(fy, (float)y, 0.01f) && near(z, 0.0f, 0.01f));
        assert(joints.angle[KIN_ELBOW] < 0.0f); /* Forearm bends down in the measured convention. */
        assert(near(joints.angle[KIN_SHOULDER] + joints.angle[KIN_ELBOW] + wrist.angle, 0.0f, 1e-5f));
        float shoulder_deg, elbow_deg, wrist_deg;
        assert(arm_servo_angle(5, units.value[KIN_SHOULDER], &shoulder_deg));
        assert(arm_servo_angle(4, units.value[KIN_ELBOW], &elbow_deg));
        assert(arm_servo_angle(3, wrist.units, &wrist_deg));
        assert(near(wrist_deg, deg(wrist.angle), 0.126f));
        assert(near(shoulder_deg + elbow_deg + wrist_deg, 0.0f, 0.41f));
    }

    /* Reachable wrist position, but neither elbow configuration can level the hand. */
    kin_polar_t behind = {195.0f, 0.0f, 140.0f * PI / 180.0f};
    assert(kin_solve(behind, &joints, &units) == KIN_OK);
    kin_joints_t saved_joints = joints;
    kin_units_t saved_units = units;
    kin_wrist_t saved_wrist = wrist;
    assert(kin_solve_level(behind, &joints, &units, &wrist) == KIN_WRIST_LIMIT);
    for (int i = 0; i < KIN_JOINTS; ++i) {
        assert(joints.angle[i] == saved_joints.angle[i]);
        assert(units.value[i] == saved_units.value[i]);
    }
    assert(wrist.angle == saved_wrist.angle && wrist.units == saved_wrist.units);
}

static void test_hand_orientation_selection(void)
{
    kin_joints_t joints;
    kin_units_t units;
    kin_hand_t hand;
    kin_polar_t target = {185.0f, 0.0f, 140.0f * PI / 180.0f};
    assert(kin_solve_level_preferred(target, KIN_HAND_FORWARD, &joints, &units, &hand) == KIN_OK);
    assert(hand.orientation == KIN_HAND_BACKWARD && hand.roll_units == 767U);
    assert(deg(hand.wrist.angle) > 58.0f && deg(hand.wrist.angle) < 60.0f);
    assert(near(deg(joints.angle[KIN_SHOULDER] + joints.angle[KIN_ELBOW] + hand.wrist.angle), 180.0f, 0.001f));
    float x, y, z, fx, fy, fz, wrist_deg, roll_deg;
    kin_polar_to_cartesian(target, &x, &y, &z);
    kin_forward(&joints, &fx, &fy, &fz);
    assert(near(x, fx, 0.01f) && near(y, fy, 0.01f) && near(z, fz, 0.01f));
    assert(arm_servo_angle(3, hand.wrist.units, &wrist_deg));
    assert(arm_servo_angle(2, hand.roll_units, &roll_deg));
    float pitch = joints.angle[KIN_SHOULDER] + joints.angle[KIN_ELBOW] + wrist_deg * PI / 180.0f;
    assert(near(-cosf(pitch) * cosf(roll_deg * PI / 180.0f), -1.0f, 0.001f)); /* Palm down. */

    kin_units_t saved_units = units;
    assert(kin_solve_level_preferred(kin_cartesian_to_polar(x, y, z), KIN_HAND_BACKWARD,
                                    &joints, &units, &hand) == KIN_OK);
    for (int i = 0; i < KIN_JOINTS; ++i) { assert(units.value[i] == saved_units.value[i]); }
    assert(hand.orientation == KIN_HAND_BACKWARD);

    /* Both orientations are possible around vertical: preference prevents a
       forced flip when phi crosses 90 degrees in either direction. */
    for (int preferred = KIN_HAND_FORWARD; preferred <= KIN_HAND_BACKWARD; ++preferred) {
        for (int elevation = 89; elevation <= 91; ++elevation) {
            target.phi = elevation * PI / 180.0f;
            assert(kin_solve_level_preferred(target, (kin_hand_orientation_t)preferred,
                                            &joints, &units, &hand) == KIN_OK);
            assert(hand.orientation == (kin_hand_orientation_t)preferred);
            assert(hand.roll_units == (preferred == KIN_HAND_FORWARD ? 0U : 767U));
        }
    }

    target = (kin_polar_t){150.0f, 0.0f, 30.0f * PI / 180.0f};
    assert(kin_solve_level_preferred(target, KIN_HAND_BACKWARD, &joints, &units, &hand) == KIN_OK);
    assert(hand.orientation == KIN_HAND_FORWARD && hand.roll_units == 0U);
    assert(near(joints.angle[KIN_SHOULDER] + joints.angle[KIN_ELBOW] + hand.wrist.angle, 0.0f, 1e-5f));

    kin_joints_t saved_joints = joints;
    saved_units = units;
    kin_hand_t saved_hand = hand;
    target.r = 300.0f;
    assert(kin_solve_level_preferred(target, KIN_HAND_BACKWARD, &joints, &units, &hand) == KIN_TOO_FAR);
    for (int i = 0; i < KIN_JOINTS; ++i) {
        assert(joints.angle[i] == saved_joints.angle[i] && units.value[i] == saved_units.value[i]);
    }
    assert(hand.orientation == saved_hand.orientation && hand.roll_units == saved_hand.roll_units);
    assert(hand.wrist.angle == saved_hand.wrist.angle && hand.wrist.units == saved_hand.wrist.units);
}

/* The hand as mounted since December 8, 2026: palm down near servo 2 = 90
   degrees (85 since December 9, about 371), so it turns both ways; the backward
   orientation would need palm down 180 degrees further. */
static void test_palm_down_turned(void)
{
    kin_joints_t joints;
    kin_units_t units;
    kin_hand_t hand;
    uint16_t palm_down;
    assert(arm_servo_position(ARM_ROLL_ID, ARM_HAND_FORWARD_ROLL_DEG, &palm_down));
    if (ARM_HAND_FORWARD_ROLL_DEG == 90.0f) { assert(palm_down == 392U); }
    if (ARM_HAND_FORWARD_ROLL_DEG == 85.0f) { assert(palm_down == 371U); }
    uint16_t out;
    assert(!arm_servo_position(ARM_ROLL_ID, ARM_HAND_BACKWARD_ROLL_DEG, &out));

    /* Only the backward orientation reaches this: it cannot be palm down. */
    kin_polar_t target = {185.0f, 0.0f, 140.0f * PI / 180.0f};
    assert(kin_solve_level_preferred(target, KIN_HAND_BACKWARD, &joints, &units, &hand) == KIN_ROLL_LIMIT);
    assert(kin_solve_level_preferred(target, KIN_HAND_FORWARD, &joints, &units, &hand) != KIN_OK);

    /* Around vertical, either preference gets the forward hand, palm down. */
    for (int preferred = KIN_HAND_FORWARD; preferred <= KIN_HAND_BACKWARD; ++preferred) {
        for (int elevation = 89; elevation <= 91; ++elevation) {
            target.phi = elevation * PI / 180.0f;
            assert(kin_solve_level_preferred(target, (kin_hand_orientation_t)preferred,
                                            &joints, &units, &hand) == KIN_OK);
            assert(hand.orientation == KIN_HAND_FORWARD && hand.roll_units == palm_down);
        }
    }

    /* Turned both ways from palm down, up to servo 2's ends (0 and 236 degrees). */
    target = (kin_polar_t){150.0f, 0.0f, 30.0f * PI / 180.0f};
    if (ARM_HAND_FORWARD_ROLL_DEG == 90.0f) {
        const struct { float roll; uint16_t units; } turns[] = {
            { 0.0f, 392U }, { -60.0f, 148U }, { -90.0f, 0U }, { -120.0f, 0U }, { 100.0f, 808U }, { 200.0f, 1000U },
        };
        for (unsigned i = 0; i < sizeof(turns) / sizeof(turns[0]); i++) {
            assert(kin_solve_hand(target, KIN_HAND_FORWARD, turns[i].roll, 0.0f, &joints, &units, &hand) == KIN_OK);
            assert(hand.orientation == KIN_HAND_FORWARD && hand.roll_units == turns[i].units);
        }
    }
    /* Any palm-down angle: the calibration poses and both ends land where
       servo 2's table puts palm down plus the turn, stopping at its ends. */
    const float rolls[] = { 0.0f, 45.0f, 90.0f, 135.0f, -45.0f, -60.0f,
                            -ARM_HAND_FORWARD_ROLL_DEG, -ARM_HAND_FORWARD_ROLL_DEG - 30.0f,
                            236.0f - ARM_HAND_FORWARD_ROLL_DEG, 200.0f };
    for (unsigned i = 0; i < sizeof(rolls) / sizeof(rolls[0]); i++) {
        uint16_t expected;
        assert(arm_servo_position(ARM_ROLL_ID, fminf(fmaxf(ARM_HAND_FORWARD_ROLL_DEG + rolls[i], 0.0f), 236.0f), &expected));
        assert(kin_solve_hand(target, KIN_HAND_FORWARD, rolls[i], 0.0f, &joints, &units, &hand) == KIN_OK);
        assert(hand.orientation == KIN_HAND_FORWARD && hand.roll_units == expected);
        if (rolls[i] <= -ARM_HAND_FORWARD_ROLL_DEG) { assert(expected == 0U); }
        if (rolls[i] >= 236.0f - ARM_HAND_FORWARD_ROLL_DEG) { assert(expected == 1000U); }
    }
}

int main(void)
{
    test_cartesian_to_polar();
    test_straight_up_is_reference_pose();
    test_round_trip_grid();
    test_rejections();
    test_elbow_down_fallback();
    test_backward_reach();
    test_limits();
    test_wrist_leveling();
    if (ARM_HAND_FORWARD_ROLL_DEG == 0.0f) {
        /* The hand as mounted December 6-8: palm down at servo 2 = 0 */
        test_hand_orientation_selection();
        printf("PASS: polar conversion, reference pose, IK/FK round trip, rejections, elbow-down fallback, backward reach, limits, wrist leveling, hand orientation selection (palm down at servo 2 = 0)\n");
    } else {
        test_palm_down_turned();
        printf("PASS: polar conversion, reference pose, IK/FK round trip, rejections, elbow-down fallback, backward reach, limits, wrist leveling, palm down at servo 2 = %.0f degrees turning both ways, no backward hand\n", (double)ARM_HAND_FORWARD_ROLL_DEG);
    }
    return 0;
}
