#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "modules/arm_config.h"
#include "modules/kinematics.h"

#define PI 3.14159265f

static int near(float a, float b, float tolerance) { return fabsf(a - b) <= tolerance; }
static float deg(float radians) { return radians * 180.0f / PI; }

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
}

static void test_round_trip_grid(void)
{
    unsigned solved = 0;
    for (float x = -250.0f; x <= 250.0f; x += 25.0f) {
        for (float y = -250.0f; y <= 250.0f; y += 25.0f) {
            for (float z = -250.0f; z <= 250.0f; z += 25.0f) {
                kin_joints_t joints;
                kin_units_t units;
                if (kin_solve(kin_cartesian_to_polar(x, y, z), &joints, &units) != KIN_OK) { continue; }
                float fx, fy, fz;
                kin_forward(&joints, &fx, &fy, &fz);
                assert(near(fx, x, 0.5f) && near(fy, y, 0.5f) && near(fz, z, 0.5f));
                for (int joint = 0; joint < KIN_JOINTS; ++joint) { assert(units.value[joint] <= 1000U); }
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
    assert(kin_solve(kin_cartesian_to_polar(-150.0f, -1.0f, 0.0f), &joints, &units) == KIN_BASE_LIMIT);
    assert(units.value[0] == 123 && units.value[1] == 456 && units.value[2] == 789);
}

static void test_elbow_down_fallback(void)
{
    kin_joints_t joints;
    kin_units_t units;
    kin_polar_t target = { 150.0f, 0.0f, 170.0f * PI / 180.0f };
    assert(kin_solve(target, &joints, &units) == KIN_OK);
    assert(joints.angle[KIN_ELBOW] < 0.0f);

    float x, y, z, fx, fy, fz;
    kin_polar_to_cartesian(target, &x, &y, &z);
    kin_forward(&joints, &fx, &fy, &fz);
    assert(near(fx, x, 0.5f) && near(fy, y, 0.5f) && near(fz, z, 0.5f));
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
    assert(near(deg(limits.angle_min[KIN_SHOULDER]), -30.0f, 0.01f));
    assert(near(deg(limits.angle_max[KIN_SHOULDER]), 210.0f, 0.01f));
}

int main(void)
{
    test_cartesian_to_polar();
    test_straight_up_is_reference_pose();
    test_round_trip_grid();
    test_rejections();
    test_elbow_down_fallback();
    test_limits();
    printf("PASS: polar conversion, reference pose, IK/FK round trip, rejections, elbow-down fallback, limits\n");
    return 0;
}
