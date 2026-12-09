#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "modules/arm_calibration.h"
#include "modules/arm_config.h"
#include "modules/ik.h"
#include "modules/kinematics.h"
#include "library/servo_bus.h"
#include "library/track_range.h"

/* Runs the real short-step code and checks every servo command. */

XMC_USIC_CH_t test_uart;
XMC_USIC_CH_t test_terminal_uart;

#define PERIOD 50U
#define MOVE   90U
#define PI 3.14159265f

static const uint8_t ids[5] = { ARM_BASE_ID, ARM_SHOULDER_ID, ARM_ELBOW_ID, ARM_WRIST_ID, ARM_ROLL_ID };
static uint16_t position[7], queued[7], queued_ms[7];
static bool pending[7];
static unsigned starts, delays;
static uint32_t delayed_ms;

bool servo_set_torque(XMC_USIC_CH_t *uart, uint8_t id, bool enabled)
{
    (void)id;
    return uart == &test_uart && enabled;
}

bool servo_move(XMC_USIC_CH_t *uart, uint8_t id, uint16_t units, uint16_t ms)
{
    (void)uart; (void)id; (void)units; (void)ms;
    assert(0);      /* tracking only uses synchronized moves */
    return false;
}

bool servo_move_wait(XMC_USIC_CH_t *uart, uint8_t id, uint16_t units, uint16_t ms)
{
    uint16_t low, high;
    assert(uart == &test_uart && arm_servo_units_limits(id, &low, &high));
    assert(units >= low && units <= high && !pending[id]);
    queued[id] = units;
    queued_ms[id] = ms;
    pending[id] = true;
    return true;
}

bool servo_start_queued(XMC_USIC_CH_t *uart)
{
    assert(uart == &test_uart);
    for (unsigned i = 0; i < 5U; i++) {
        assert(pending[ids[i]] && queued_ms[ids[i]] == queued_ms[ids[0]]);
        position[ids[i]] = queued[ids[i]];
        pending[ids[i]] = false;
    }
    starts++;
    return true;
}

void XMC_Delay(uint32_t ms) { delays++; delayed_ms += ms; }
uint32_t XMC_UART_CH_GetStatusFlag(XMC_USIC_CH_t *uart) { (void)uart; return 0; }
void XMC_UART_CH_ClearStatusFlag(XMC_USIC_CH_t *uart, uint32_t flags) { (void)uart; (void)flags; }
uint16_t XMC_UART_CH_GetReceivedData(XMC_USIC_CH_t *uart) { (void)uart; return 0; }
void XMC_UART_CH_Transmit(XMC_USIC_CH_t *uart, uint16_t data) { (void)uart; (void)data; }

static void solve(float x, float y, float z, uint16_t target[5])
{
    kin_joints_t joints;
    kin_units_t units;
    kin_hand_t hand;
    assert(kin_solve_level_preferred(kin_cartesian_to_polar(x, y, z), KIN_HAND_FORWARD,
                                     &joints, &units, &hand) == KIN_OK);
    target[0] = units.value[KIN_BASE];
    target[1] = units.value[KIN_SHOULDER];
    target[2] = units.value[KIN_ELBOW];
    target[3] = hand.wrist.units;
    target[4] = hand.roll_units;
}

/* Takes one step and checks its speed, direction and timing. */
static ik_step_t step(float x, float y, float z)
{
    uint16_t before[7], target[5];
    memcpy(before, position, sizeof(before));
    solve(x, y, z, target);
    unsigned starts_before = starts, delays_before = delays;

    ik_step_t result = ik_step_to_xyz(x, y, z, PERIOD, MOVE);
    assert(delays == delays_before);        /* never waits */
    if (result != IK_STEP_MOVING) {
        assert(starts == starts_before && memcmp(before, position, sizeof(before)) == 0);
        return result;
    }
    assert(starts == starts_before + 1U);

    bool moved = false;
    for (unsigned i = 0; i < 5U; i++) {
        uint8_t id = ids[i];
        int travel = position[id] - before[id], remaining = target[i] - before[id];
        float degrees;
        assert(queued_ms[id] == MOVE);
        assert(arm_servo_speed_distance(id, before[id], position[id], &degrees));
        assert(degrees <= ARM_SPEED_DEG_S * PERIOD / 1000.0f + 0.001f);     /* speed limit */
        assert(travel == 0 || (travel > 0) == (remaining > 0));             /* toward the target */
        assert(abs(travel) <= abs(remaining));                              /* no overshoot */
        moved = moved || travel != 0;
    }
    assert(moved);      /* always makes progress */
    return result;
}

/* Moves all the way to a target. The servos must stay together: each stays
   within about one unit of a straight line between start and target, measured
   by the servo that travels farthest. */
static float worst_path_error;

static unsigned go(float x, float y, float z)
{
    uint16_t target[5], start[5];
    solve(x, y, z, target);
    unsigned farthest = 0, n = 0;
    for (unsigned i = 0; i < 5U; i++) {
        start[i] = position[ids[i]];
        if (abs(target[i] - start[i]) > abs(target[farthest] - start[farthest])) { farthest = i; }
    }
    while (step(x, y, z) == IK_STEP_MOVING) {
        assert(++n < 2000U);
        float done = (float)(position[ids[farthest]] - start[farthest]) / (float)(target[farthest] - start[farthest]);
        for (unsigned i = 0; i < 5U; i++) {
            float line = (float)start[i] + done * (float)(target[i] - start[i]);
            worst_path_error = fmaxf(worst_path_error, fabsf((float)position[ids[i]] - line));
        }
    }
    for (unsigned i = 0; i < 5U; i++) { assert(position[ids[i]] == target[i]); }   /* exactly there */
    assert(step(x, y, z) == IK_STEP_ARRIVED);
    return n;
}

/* Turns and tilts the hand at (x, y, z) until it is there: only servos 2 and
   3 move, within the speed limit. Returns the steps taken. */
static unsigned turn_to(float x, float y, float z, float roll, float pitch)
{
    const uint16_t base = position[ARM_BASE_ID], shoulder = position[ARM_SHOULDER_ID], elbow = position[ARM_ELBOW_ID];
    unsigned n = 0;
    for (;;) {
        uint16_t before[7];
        memcpy(before, position, sizeof(before));
        ik_step_t result = ik_step_to_pose(x, y, z, roll, pitch, PERIOD, MOVE);
        assert(result == IK_STEP_MOVING || result == IK_STEP_ARRIVED);
        if (result == IK_STEP_ARRIVED) { break; }
        assert(++n < 500U);
        for (unsigned i = 3; i < 5U; i++) {
            float degrees;
            assert(arm_servo_speed_distance(ids[i], before[ids[i]], position[ids[i]], &degrees));
            assert(degrees <= ARM_SPEED_DEG_S * PERIOD / 1000.0f + 0.001f);
        }
    }
    assert(position[ARM_BASE_ID] == base && position[ARM_SHOULDER_ID] == shoulder && position[ARM_ELBOW_ID] == elbow);
    return n;
}

/* Servo 3's units for the hand at (x, y, z) palm down (ARM_HAND_PALM_DOWN_PITCH_DEG
   from level) and tilted pitch degrees, and servo 2's for roll degrees, each
   limited to its servo's angles. */
static uint16_t tilted(float x, float y, float z, float pitch)
{
    kin_joints_t joints;
    kin_units_t units;
    kin_hand_t hand;
    assert(kin_solve_level_preferred(kin_cartesian_to_polar(x, y, z), KIN_HAND_FORWARD, &joints, &units, &hand) == KIN_OK);
    uint16_t out;
    float angle = hand.wrist.angle * 180.0f / PI + (float)(ARM_HAND_PALM_DOWN_PITCH_DEG) + pitch;
    assert(arm_servo_position(ARM_WRIST_ID, fminf(fmaxf(angle, -120.0f), 110.0f), &out));
    return out;
}

static uint16_t turned(float roll)
{
    uint16_t out;
    assert(arm_servo_position(ARM_ROLL_ID, fminf(fmaxf(ARM_HAND_FORWARD_ROLL_DEG + roll, 0.0f), 236.0f), &out));
    return out;
}

static float random_between(float low, float high) { return low + (high - low) * ((float)rand() / (float)RAND_MAX); }

int main(void)
{
    assert(ik_init());
    delays = 0;
    delayed_ms = 0;

    /* The starting pose is unknown until one full move finishes. */
    float px, py, pz;
    assert(!ik_position(&px, &py, &pz));
    assert(ik_step_to_xyz(117, 0, 43, PERIOD, MOVE) == IK_STEP_NO_POSE && starts == 0U);
    assert(!ik_move_to_xyz(300, 0, 43) && starts == 0U);
    assert(ik_step_to_xyz(117, 0, 43, PERIOD, MOVE) == IK_STEP_NO_POSE);
    assert(ik_move_to_xyz(117, 0, 43) && starts == 1U);
    assert(delays == 1U && delayed_ms == 300000U / ARM_SPEED_DEG_S);
    assert(step(117, 0, 43) == IK_STEP_ARRIVED);

    /* Unreachable: nothing is sent. */
    uint16_t before[7];
    memcpy(before, position, sizeof(before));
    assert(ik_step_to_xyz(300, 0, 43, PERIOD, MOVE) == IK_STEP_REJECTED);
    assert(ik_step_to_xyz(0, 0, 10, PERIOD, MOVE) == IK_STEP_REJECTED);
    assert(memcmp(before, position, sizeof(before)) == 0 && starts == 1U);

    /* A full sweep takes about as many steps as its time at the speed limit. */
    go(117, -80, 43);
    uint16_t from[5], to[5];
    solve(117, -80, 43, from);
    solve(117, 80, 43, to);
    float sweep_ms = 0.0f;
    for (unsigned i = 0; i < 5U; i++) {
        float degrees;
        assert(arm_servo_speed_distance(ids[i], from[i], to[i], &degrees));
        sweep_ms = fmaxf(sweep_ms, degrees * 1000.0f / ARM_SPEED_DEG_S);
    }
    unsigned sweep = go(117, 80, 43), ideal = (unsigned)ceilf(sweep_ms / PERIOD);
    assert(sweep >= ideal && sweep <= ideal + ideal / 4U + 2U);

    /* Halfway through a sweep, the next step after a new target turns around. */
    for (unsigned i = 0; i < sweep / 2U; i++) { assert(step(117, -80, 43) == IK_STEP_MOVING); }
    uint16_t halfway = position[ARM_BASE_ID];
    assert(halfway > from[0] && halfway < to[0]);
    assert(step(117, 80, 43) == IK_STEP_MOVING && position[ARM_BASE_ID] > halfway);

    /* Long and short moves between many points, each followed all the way. */
    srand(2);
    for (unsigned trial = 0; trial < 300U; trial++) {
        go(roundf(random_between(TRACK_X_MIN_MM, TRACK_X_MAX_MM)),
           roundf(random_between(TRACK_Y_MIN_MM, TRACK_Y_MAX_MM)),
           roundf(random_between(TRACK_Z_MIN_MM, TRACK_Z_MAX_MM)));
    }
    if (worst_path_error > 1.5f) { fprintf(stderr, "servos up to %.1f units apart at %u deg/s\n", worst_path_error, (unsigned)ARM_SPEED_DEG_S); }
    assert(worst_path_error <= 1.5f);

    /* Change the target at random, often partway through a move. The arm must
       always be in the same pose: base facing forward, elbow bent down, hand
       nearly level. Also record how far the wrist leaves its range. */
    float low_z = 1e9f, high_z = -1e9f, low_rho = 1e9f, high_rho = 0.0f, tilt = 0.0f, base = 0.0f, elbow = -1e9f;
    srand(1);
    for (unsigned trial = 0; trial < 20000U; trial++) {
        bool corner = rand() % 2 == 0;      /* extremes are the hardest case */
        float x = corner ? (rand() % 2 ? TRACK_X_MIN_MM : TRACK_X_MAX_MM) : roundf(random_between(TRACK_X_MIN_MM, TRACK_X_MAX_MM));
        float y = corner ? (rand() % 2 ? TRACK_Y_MIN_MM : TRACK_Y_MAX_MM) : roundf(random_between(TRACK_Y_MIN_MM, TRACK_Y_MAX_MM));
        float z = corner ? (rand() % 2 ? TRACK_Z_MIN_MM : TRACK_Z_MAX_MM) : roundf(random_between(TRACK_Z_MIN_MM, TRACK_Z_MAX_MM));
        unsigned count = 1U + (unsigned)rand() % 25U;
        for (unsigned n = 0; n < count && step(x, y, z) == IK_STEP_MOVING; n++) {
            float angle[4];
            kin_joints_t joints;
            for (unsigned i = 0; i < 4U; i++) { assert(arm_servo_angle(ids[i], position[ids[i]], &angle[i])); }
            joints.angle[KIN_BASE] = angle[0] * PI / 180.0f;
            joints.angle[KIN_SHOULDER] = angle[1] * PI / 180.0f;
            joints.angle[KIN_ELBOW] = angle[2] * PI / 180.0f;
            float wx, wy, wz;
            kin_forward(&joints, &wx, &wy, &wz);
            low_z = fminf(low_z, wz);
            high_z = fmaxf(high_z, wz);
            low_rho = fminf(low_rho, hypotf(wx, wy));
            high_rho = fmaxf(high_rho, hypotf(wx, wy));
            tilt = fmaxf(tilt, fabsf(angle[1] + angle[2] + angle[3]));
            base = fmaxf(base, fabsf(angle[0]));
            elbow = fmaxf(elbow, angle[2]);
        }
    }
    assert(position[ARM_ROLL_ID] == turned(0.0f));         /* palm down throughout */
    assert(base < 45.0f && elbow < -30.0f && low_rho > 85.0f && tilt < 8.0f);
    assert(low_z > -15.0f && high_z < 110.0f);

    /* Roll and pitch: from level, the hand first tilts to palm down; then servos
       2 and 3 turn from there, within the speed limit, and stop at their servos'
       limits instead of failing. */
    go(117, 0, 43);
    const uint16_t level = position[ARM_WRIST_ID];
    turn_to(117, 0, 43, 0.0f, 0.0f);
    const uint16_t palm_down = position[ARM_WRIST_ID];
    float palm_down_deg, level_deg;
    assert(arm_servo_angle(ARM_WRIST_ID, palm_down, &palm_down_deg) && arm_servo_angle(ARM_WRIST_ID, level, &level_deg));
    assert(fabsf(palm_down_deg - level_deg - (float)(ARM_HAND_PALM_DOWN_PITCH_DEG)) < 0.5f);
    assert(palm_down == tilted(117, 0, 43, 0.0f) && position[ARM_ROLL_ID] == turned(0.0f));
    unsigned turning = turn_to(117, 0, 43, 90.0f, 0.0f);
    assert(position[ARM_ROLL_ID] == turned(90.0f) && position[ARM_WRIST_ID] == palm_down);
    float roll_ms;
    assert(arm_servo_speed_distance(ARM_ROLL_ID, turned(0.0f), turned(90.0f), &roll_ms));
    roll_ms *= 1000.0f / ARM_SPEED_DEG_S;
    /* At the speed limit; each step moves whole units, which can make it a
       little slower. */
    const float unit_deg = roll_ms * ARM_SPEED_DEG_S / 1000.0f / (float)(turned(90.0f) - turned(0.0f));
    const float units_per_step = floorf(ARM_SPEED_DEG_S * PERIOD / 1000.0f / unit_deg + 0.001f);
    const unsigned slowest = (unsigned)ceilf((float)(turned(90.0f) - turned(0.0f)) / units_per_step);
    assert(turning >= (unsigned)ceilf(roll_ms / PERIOD) && turning <= slowest + 2U);
    turn_to(117, 0, 43, 90.0f, 30.0f);
    assert(position[ARM_WRIST_ID] == tilted(117, 0, 43, 30.0f) && position[ARM_WRIST_ID] > palm_down);
    turn_to(117, 0, 43, 45.0f, -25.0f);
    assert(position[ARM_ROLL_ID] == turned(45.0f) && position[ARM_WRIST_ID] == tilted(117, 0, 43, -25.0f));
    turn_to(117, 0, 43, -30.0f, 0.0f);                      /* the other way */
    assert(position[ARM_ROLL_ID] == turned(-30.0f) && position[ARM_ROLL_ID] < turned(0.0f));
    turn_to(117, 0, 43, -120.0f, 300.0f);                   /* past both limits */
    assert(position[ARM_ROLL_ID] == 0U && position[ARM_WRIST_ID] == ARM_WRIST_UNITS_MAX);
    turn_to(117, 0, 43, 0.0f, 0.0f);
    assert(position[ARM_ROLL_ID] == turned(0.0f) && position[ARM_WRIST_ID] == palm_down);
    /* Moving with the hand turned keeps it turned. */
    turn_to(117, 0, 43, 60.0f, 10.0f);
    while (ik_step_to_pose(130, 40, 60, 60.0f, 10.0f, PERIOD, MOVE) == IK_STEP_MOVING) {}
    assert(position[ARM_ROLL_ID] == turned(60.0f) && position[ARM_WRIST_ID] == tilted(130, 40, 60, 10.0f));
    assert(ik_position(&px, &py, &pz) && fabsf(px - 130.0f) < 1.0f && fabsf(py - 40.0f) < 1.0f && fabsf(pz - 60.0f) < 1.0f);

    /* Stopped partway through moves, the arm holds where it is: stepping to
       ik_position() with a new roll and pitch moves only servos 2 and 3. */
    srand(3);
    unsigned holds = 0;
    for (unsigned trial = 0; trial < 500U; trial++) {
        const float x = roundf(random_between(TRACK_X_MIN_MM, TRACK_X_MAX_MM));
        const float y = roundf(random_between(TRACK_Y_MIN_MM, TRACK_Y_MAX_MM));
        const float z = roundf(random_between(TRACK_Z_MIN_MM, TRACK_Z_MAX_MM));
        const float roll = random_between(-60.0f, 60.0f), pitch = random_between(-30.0f, 30.0f);
        const unsigned count = 1U + (unsigned)rand() % 15U;
        for (unsigned n = 0; n < count && ik_step_to_pose(x, y, z, 0.0f, 0.0f, PERIOD, MOVE) == IK_STEP_MOVING; n++) {}
        const uint16_t base = position[ARM_BASE_ID], shoulder = position[ARM_SHOULDER_ID], elbow = position[ARM_ELBOW_ID];
        assert(ik_position(&px, &py, &pz));
        ik_step_t result;
        unsigned guard = 0;
        while ((result = ik_step_to_pose(px, py, pz, roll, pitch, PERIOD, MOVE)) == IK_STEP_MOVING) {
            assert(position[ARM_BASE_ID] == base && position[ARM_SHOULDER_ID] == shoulder && position[ARM_ELBOW_ID] == elbow);
            assert(++guard < 2000U);                 /* 120 degrees at 10 deg/s: 240 steps */
        }
        assert(result == IK_STEP_ARRIVED);
        assert(position[ARM_ROLL_ID] == turned(roll) && position[ARM_WRIST_ID] == tilted(px, py, pz, pitch));
        holds++;
    }

    printf("PASS: %u deg/s synchronized steps, speed limit, exact arrival, reversal (sweep %u steps, ideal %u); "
           "random target changes: wrist z %.1f..%.1f mm, %.1f..%.1f mm from the base axis, "
           "hand tilt up to %.1f deg, base within %.1f deg, no flips; servos within %.1f units of a straight path; "
           "roll and pitch turn servos 2 and 3 within their limits, also with the arm held where it stopped (%u)\n",
           (unsigned)ARM_SPEED_DEG_S, sweep, ideal, low_z, high_z, low_rho, high_rho, tilt, base, worst_path_error, holds);
    return 0;
}
