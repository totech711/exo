#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "modules/arm_calibration.h"

static void test_measurements(void)
{
    static const struct { uint8_t id; uint16_t units; float angle; } measured[] = {
        {6,0,-120}, {6,250,-60}, {6,500,0}, {6,750,60}, {6,1000,120},
        {5,140,180}, {5,200,165}, {5,300,140}, {5,400,115}, {5,500,90}, {5,840,0},
        {4,0,120}, {4,250,57}, {4,483,0}, {4,600,-27}, {4,700,-50}, {4,750,-65}, {4,800,-75}, {4,1000,-125},
        {3,0,-120}, {3,100,-95}, {3,250,-59}, {3,500,0}, {3,700,50}, {3,800,75}, {3,945,110},
        {2,0,0}, {2,100,18}, {2,300,68}, {2,500,116}, {2,750,176}, {2,1000,236}
    };
    for (unsigned i = 0; i < sizeof(measured) / sizeof(measured[0]); ++i) {
        float angle;
        uint16_t units;
        assert(arm_servo_angle(measured[i].id, measured[i].units, &angle));
        assert(fabsf(angle - measured[i].angle) < 0.0001f);
        assert(arm_servo_position(measured[i].id, measured[i].angle, &units));
        assert(units == measured[i].units);
    }
    float angle;
    uint16_t units;
    assert(arm_servo_angle(5, 670, &angle) && fabsf(angle - 45.0f) < 0.0001f);
    assert(arm_servo_position(5, 45, &units) && units == 670);
    assert(arm_servo_angle(4, 850, &angle) && fabsf(angle + 87.5f) < 0.0001f);
    assert(arm_servo_angle(3, 600, &angle) && fabsf(angle - 25.0f) < 0.0001f);
    assert(arm_servo_angle(2, 200, &angle) && fabsf(angle - 43.0f) < 0.0001f);
    assert(arm_servo_angle(1, 500, &angle) && angle == 120.0f); /* Unmeasured fallback. */
    for (uint8_t id = 1; id <= 6; ++id) {
        uint16_t minimum, maximum;
        assert(arm_servo_units_limits(id, &minimum, &maximum));
        for (uint16_t position = minimum; position <= maximum; ++position) {
            assert(arm_servo_angle(id, position, &angle));
            assert(arm_servo_position(id, angle, &units));
            assert(units == position);
        }
    }
}

static void test_limits(void)
{
    float angle = 123;
    uint16_t units = 456, minimum, maximum;
    assert(arm_servo_units_limits(5, &minimum, &maximum) && minimum == 140 && maximum == 840);
    assert(arm_servo_units_limits(3, &minimum, &maximum) && minimum == 0 && maximum == 945);
    assert(!arm_servo_angle(5, 139, &angle) && !arm_servo_angle(5, 841, &angle));
    assert(!arm_servo_angle(3, 946, &angle));
    assert(!arm_servo_angle(0, 0, &angle) && !arm_servo_angle(7, 0, &angle));
    assert(!arm_servo_position(5, -1, &units) && !arm_servo_position(5, 181, &units));
    assert(!arm_servo_position(3, 111, &units) && !arm_servo_position(3, -121, &units));
    assert(!arm_servo_position(4, NAN, &units) && !arm_servo_position(4, INFINITY, &units));
    assert(angle == 123 && units == 456);
}

static void test_speed_budget(void)
{
    float degrees;
    assert(arm_servo_speed_distance(4, 600, 800, &degrees) && fabsf(degrees - 60.0f) < 0.001f);
    assert(arm_servo_speed_distance(4, 800, 600, &degrees) && fabsf(degrees - 60.0f) < 0.001f);
    assert(arm_servo_speed_distance(4, 0, 1000, &degrees) && fabsf(degrees - 300.0f) < 0.001f);
    assert(arm_servo_speed_distance(5, 140, 840, &degrees) && fabsf(degrees - 185.294118f) < 0.001f);
    assert(arm_servo_speed_distance(3, 0, 945, &degrees) && fabsf(degrees - 236.25f) < 0.001f);
    assert(arm_servo_speed_distance(2, 0, 1000, &degrees) && degrees == 250.0f);
    assert(arm_servo_speed_distance(3, 500, 550, &degrees) && degrees == 12.5f);
    assert(arm_servo_speed_distance(3, 500, 500, &degrees) && degrees == 0.0f);
    assert(!arm_servo_speed_distance(3, 500, 946, &degrees));
}

int main(void)
{
    test_measurements();
    test_limits();
    test_speed_budget();
    puts("PASS: all measured calibration anchors, interpolation, limits and calibrated speed budgets");
    return 0;
}
