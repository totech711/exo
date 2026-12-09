#if defined(APP_IK_TEST) || defined(APP_TRACK)

#include "ik.h"
#include "arm_config.h"
#include "arm_calibration.h"
#include "kinematics.h"
#include "cybsp.h"
#include "cy_utils.h"
#include "xmc_uart.h"
#include "../library/servo_bus.h"
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef ARM_UART_HW
#define ARM_UART_HW XMC_UART1_CH0
#endif

#ifndef ARM_IK_INPUT_POLAR
#define ARM_IK_INPUT_POLAR 0
#endif

#define TERMINAL_UART CYBSP_DEBUG_UART_HW
#define LINE_SIZE 64U

/* TX-only estimate. Full moves update it after the requested travel time;
   short steps update it when they start, as the caller waits before the next.
   Index by bus ID so manual and coordinated moves share the same history. */
static bool position_known[7];
static uint16_t last_position[7];
/* last_position before rounding to whole servo units. Short steps keep the
   fraction, so a servo that needs less than one unit per step still keeps up. */
static float exact_position[7];
static bool hand_orientation_known;
static kin_hand_orientation_t hand_orientation;

static const uint8_t servo_ids[KIN_JOINTS] = {
    [KIN_BASE] = ARM_BASE_ID,
    [KIN_SHOULDER] = ARM_SHOULDER_ID,
    [KIN_ELBOW] = ARM_ELBOW_ID
};

static void put_char(char c)
{
    if (c == '\n') { XMC_UART_CH_Transmit(TERMINAL_UART, '\r'); }
    XMC_UART_CH_Transmit(TERMINAL_UART, (uint16_t)c);
}

static void print(const char *format, ...)
{
    char buffer[160];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    for (const char *c = buffer; *c != '\0'; ++c) { put_char(*c); }
}

/* Prints with one decimal place without needing printf float support. */
static void print_tenths(float value)
{
    long tenths = lroundf(value * 10.0f);
    if (tenths < 0) {
        put_char('-');
        tenths = -tenths;
    }
    print("%ld.%ld", tenths / 10, tenths % 10);
}

static float to_deg(float radians) { return radians * (180.0f / 3.14159265f); }
static float to_rad(float degrees) { return degrees * (3.14159265f / 180.0f); }

static uint16_t move_duration(uint8_t id, uint16_t target)
{
    uint16_t from, to;
    float distance;
    if (!arm_servo_units_limits(id, &from, &to)) { return 0U; }
    /* Unknown starting pose: budget the entire permitted raw range. */
    if (position_known[id]) { from = last_position[id]; to = target; }
    if (!arm_servo_speed_distance(id, from, to, &distance)) { return 0U; }
    float duration = ceilf(distance * 1000.0f / ARM_SPEED_DEG_S);
    if (!isfinite(duration) || duration > 30000.0f) { return 0U; }
    return duration < 1.0f ? 1U : (uint16_t)duration;
}

static void remember_position(uint8_t id, uint16_t target)
{
    last_position[id] = target;
    exact_position[id] = target;
    position_known[id] = true;
}

static size_t read_line(char *line, size_t size)
{
    const uint32_t rx_flags = XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
                              XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION;
    size_t length = 0;

    for (;;) {
        while ((XMC_UART_CH_GetStatusFlag(TERMINAL_UART) & rx_flags) == 0U) {}
        XMC_UART_CH_ClearStatusFlag(TERMINAL_UART, rx_flags);
        char c = (char)XMC_UART_CH_GetReceivedData(TERMINAL_UART);

        if (c == '\r' || c == '\n') {
            if (length == 0U) { continue; }
            put_char('\n');
            line[length] = '\0';
            return length;
        }
        if ((c == '\b' || c == 0x7F) && length > 0U) {
            --length;
            print("\b \b");
        } else if (c >= ' ' && c <= '~' && length + 1U < size) {
            line[length++] = c;
            put_char(c);
        }
    }
}

static bool is_separator(char c) { return c == ' ' || c == ',' || c == '\t'; }

/* Parses up to three finite numbers separated by spaces or commas. */
static unsigned parse_numbers(const char *text, float values[3])
{
    unsigned count = 0;
    for (;;) {
        while (is_separator(*text)) { ++text; }
        if (*text == '\0') { return count; }
        if (count == 3U) { return 0U; }
        char *end;
        values[count] = strtof(text, &end);
        if (end == text || !isfinite(values[count]) ||
            (*end != '\0' && !is_separator(*end))) { return 0U; }
        ++count;
        text = end;
    }
}

static void move_servo(float id, float position)
{
    if (id < 1.0f || id > 6.0f || id != floorf(id) ||
        position < 0.0f || position > 1000.0f || position != floorf(position)) {
        print("rejected: direct command needs integer servo ID 1..6 and position 0..1000\n");
        return;
    }
    uint16_t minimum, maximum;
    if (!arm_servo_units_limits((uint8_t)id, &minimum, &maximum) || position < minimum || position > maximum) {
        print("rejected: position outside this servo's configured limits\n");
        return;
    }
    uint8_t servo_id = (uint8_t)id;
    uint16_t duration = move_duration(servo_id, (uint16_t)position);
    if (duration == 0U) {
        print("rejected: cannot meet calibrated speed within the 30000 ms protocol limit\n");
        return;
    }
    if (!servo_set_torque(ARM_UART_HW, servo_id, true)) {
        print("servo %u torque enable failed\n", servo_id);
        return;
    }
    XMC_Delay(10U);
    if (!servo_move(ARM_UART_HW, servo_id, (uint16_t)position, duration)) {
        position_known[servo_id] = false;
        if (servo_id >= ARM_ROLL_ID && servo_id <= ARM_SHOULDER_ID) { hand_orientation_known = false; }
        print("servo %u move failed\n", servo_id);
        return;
    }
    print("direct servo %u=%u (IK and leveling bypassed)\n", servo_id, (uint16_t)position);
    print("move time %u ms at up to %u deg/s\n", duration, (unsigned)ARM_SPEED_DEG_S);
    XMC_Delay(duration);
    remember_position(servo_id, (uint16_t)position);
    /* These manual moves can leave the hand between horizontal orientations. */
    if (servo_id >= ARM_ROLL_ID && servo_id <= ARM_SHOULDER_ID) { hand_orientation_known = false; }
}

static void print_mode(bool polar_mode)
{
    print("Input mode: %s; enter %s\n", polar_mode ? "polar" : "cartesian",
          polar_mode ? "r theta phi (mm, deg, deg)" : "x y z (mm)");
}

static void print_help(bool polar_mode)
{
    kin_limits_t limits = kin_limits();

    print("\nArm inverse kinematics (servos %u base, %u shoulder, %u elbow)\n",
          ARM_BASE_ID, ARM_SHOULDER_ID, ARM_ELBOW_ID);
    print("Target: wrist servo %u axis; origin XY at base axis, Z at shoulder pivot\n", ARM_WRIST_ID);
    print("Hand leveling: keeps current forward/backward orientation while reachable, palm down\n");
    print("Orientation changes use coordinated motion; the hand can tilt while switching\n");
    print("Printed angles are commanded model angles; actual servo positions are not measured\n");
    print("Joint speed limit: %u deg/s; first move per servo budgets full travel\n", (unsigned)ARM_SPEED_DEG_S);
    print_mode(polar_mode);
    print("  c / p           switch to Cartesian / polar input (no movement)\n");
    print("  p r theta phi   target in polar form: mm, azimuth deg, elevation deg\n");
    print("  id position     direct command; ID5: 140..840, ID3: 0..945, others: 0..1000\n");
    print("  ?               show this help\n");
    print("Reach r: ");
    print_tenths(limits.r_min);
    print("..");
    print_tenths(limits.r_max);
    print(" mm\n");

    static const char *const names[KIN_JOINTS] = { "base", "shoulder", "elbow" };
    for (int joint = 0; joint < KIN_JOINTS; ++joint) {
        print("%s angle: ", names[joint]);
        print_tenths(to_deg(limits.angle_min[joint]));
        print("..");
        print_tenths(to_deg(limits.angle_max[joint]));
        print(" deg\n");
    }
}

/* turned: the hand at roll and pitch from palm down (kin_solve_hand), as when
   following the cameras; otherwise level, as in the IK terminal. */
static bool move_hand_to(kin_polar_t target, bool turned, float roll_deg, float pitch_deg)
{
    float x, y, z;
    kin_polar_to_cartesian(target, &x, &y, &z);

    print("target x ");
    print_tenths(x);
    print(" y ");
    print_tenths(y);
    print(" z ");
    print_tenths(z);
    print(" mm | r ");
    print_tenths(target.r);
    print(" theta ");
    print_tenths(to_deg(target.theta));
    print(" phi ");
    print_tenths(to_deg(target.phi));
    print("\n");

    kin_joints_t joints;
    kin_units_t units;
    kin_hand_t hand;
    kin_hand_orientation_t preferred = hand_orientation_known ? hand_orientation : KIN_HAND_FORWARD;
    kin_status_t status = turned ?
        kin_solve_hand(target, preferred, roll_deg, (float)(ARM_HAND_PALM_DOWN_PITCH_DEG) + pitch_deg,
                       &joints, &units, &hand) :
        kin_solve_level_preferred(target, preferred, &joints, &units, &hand);
    if (status != KIN_OK) {
        print("rejected: %s\n", kin_status_text(status));
        if (status == KIN_TOO_FAR || status == KIN_TOO_CLOSE) {
            kin_limits_t limits = kin_limits();
            print("r must be ");
            print_tenths(limits.r_min);
            print("..");
            print_tenths(limits.r_max);
            print(" mm\n");
        }
        return false;
    }

    print("joints base ");
    print_tenths(to_deg(joints.angle[KIN_BASE]));
    print(" shoulder ");
    print_tenths(to_deg(joints.angle[KIN_SHOULDER]));
    print(" elbow ");
    print_tenths(to_deg(joints.angle[KIN_ELBOW]));
    print(" wrist ");
    print_tenths(to_deg(hand.wrist.angle));
    print(" deg\n");

    if (turned) {
        print("hand: palm down turned %ld, tilted %ld deg (servo 3 at %ld from level)\n", lroundf(roll_deg),
              lroundf(pitch_deg), lroundf((float)(ARM_HAND_PALM_DOWN_PITCH_DEG) + pitch_deg));
    } else {
        print("hand orientation: %s (palm down)%s\n",
              hand.orientation == KIN_HAND_BACKWARD ? "backward" : "forward",
              hand_orientation_known && hand.orientation != hand_orientation ? "; switching orientation" : "");
    }
    const uint8_t ids[] = {ARM_BASE_ID, ARM_SHOULDER_ID, ARM_ELBOW_ID, ARM_WRIST_ID, ARM_ROLL_ID};
    const uint16_t targets[] = {units.value[KIN_BASE], units.value[KIN_SHOULDER], units.value[KIN_ELBOW], hand.wrist.units, hand.roll_units};
    uint16_t duration = 1U;
    for (unsigned joint = 0; joint < 5U; ++joint) {
        uint16_t needed = move_duration(ids[joint], targets[joint]);
        if (needed == 0U) {
            print("rejected: cannot meet calibrated speed within the 30000 ms protocol limit\n");
            return false;
        }
        if (needed > duration) { duration = needed; }
    }
    print("move time %u ms at up to %u deg/s\n", duration, (unsigned)ARM_SPEED_DEG_S);
    for (unsigned joint = 0; joint < 5U; ++joint) {
        if (!servo_move_wait(ARM_UART_HW, ids[joint], targets[joint], duration)) {
            print("servo %u queue failed; motion not started\n", ids[joint]);
            return false;
        }
    }
    if (!servo_start_queued(ARM_UART_HW)) {
        for (unsigned joint = 0; joint < 5U; ++joint) { position_known[ids[joint]] = false; }
        hand_orientation_known = false;
        print("group start failed\n");
        return false;
    }
    print("servo %u=%u %u=%u %u=%u %u=%u %u=%u\n",
          servo_ids[KIN_BASE], units.value[KIN_BASE],
          servo_ids[KIN_SHOULDER], units.value[KIN_SHOULDER],
          servo_ids[KIN_ELBOW], units.value[KIN_ELBOW], ARM_WRIST_ID, hand.wrist.units, ARM_ROLL_ID, hand.roll_units);
    /* Let this group finish before accepting another target so the servos
       share a completed starting pose for the next interpolation. */
    XMC_Delay(duration);
    for (unsigned joint = 0; joint < 5U; ++joint) { remember_position(ids[joint], targets[joint]); }
    hand_orientation = hand.orientation;
    hand_orientation_known = true;
    return true;
}

bool ik_init(void)
{
    hand_orientation_known = false;
    for (unsigned id = 1U; id <= 6U; ++id) { position_known[id] = false; }
    for (int joint = 0; joint < KIN_JOINTS; ++joint) {
        if (!servo_set_torque(ARM_UART_HW, servo_ids[joint], true)) { return false; }
        XMC_Delay(10U);
    }
    return servo_set_torque(ARM_UART_HW, ARM_WRIST_ID, true) &&
           servo_set_torque(ARM_UART_HW, ARM_ROLL_ID, true);
}

static bool move_to(kin_polar_t target)
{
    return move_hand_to(target, false, 0.0f, 0.0f);
}

bool ik_move_to_xyz(float x, float y, float z)
{
    return move_to(kin_cartesian_to_polar(x, y, z));
}

bool ik_move_to_pose(float x, float y, float z, float roll_deg, float pitch_deg)
{
    return move_hand_to(kin_cartesian_to_polar(x, y, z), true, roll_deg, pitch_deg);
}

/* One step with the hand turned roll_deg and tilted pitch_deg from level. */
static ik_step_t step_to(float x, float y, float z, float roll_deg, float pitch_deg,
                         uint16_t period_ms, uint16_t move_ms);

ik_step_t ik_step_to_xyz(float x, float y, float z, uint16_t period_ms, uint16_t move_ms)
{
    return step_to(x, y, z, 0.0f, 0.0f, period_ms, move_ms);
}

ik_step_t ik_step_to_pose(float x, float y, float z, float roll_deg, float pitch_deg,
                          uint16_t period_ms, uint16_t move_ms)
{
    return step_to(x, y, z, roll_deg, (float)(ARM_HAND_PALM_DOWN_PITCH_DEG) + pitch_deg, period_ms, move_ms);
}

static ik_step_t step_to(float x, float y, float z, float roll_deg, float pitch_deg,
                         uint16_t period_ms, uint16_t move_ms)
{
    const uint8_t ids[] = {ARM_BASE_ID, ARM_SHOULDER_ID, ARM_ELBOW_ID, ARM_WRIST_ID, ARM_ROLL_ID};
    for (unsigned joint = 0; joint < 5U; ++joint) {
        if (!position_known[ids[joint]]) { return IK_STEP_NO_POSE; }
    }
    if (!hand_orientation_known) { return IK_STEP_NO_POSE; }

    kin_joints_t joints;
    kin_units_t units;
    kin_hand_t hand;
    if (kin_solve_hand(kin_cartesian_to_polar(x, y, z), hand_orientation, roll_deg, pitch_deg,
                       &joints, &units, &hand) != KIN_OK ||
        hand.orientation != hand_orientation) {
        return IK_STEP_REJECTED;
    }
    const uint16_t targets[] = {units.value[KIN_BASE], units.value[KIN_SHOULDER],
                                units.value[KIN_ELBOW], hand.wrist.units, hand.roll_units};

    /* Every servo covers the same fraction of its remaining travel: as much as
       the speed limit allows the slowest one. max_units is the whole number of
       units each may move in one step. */
    int max_units[5];
    float fraction = 1.0f;
    bool arrived = true;
    for (unsigned joint = 0; joint < 5U; ++joint) {
        uint16_t from = last_position[ids[joint]];
        max_units[joint] = 0;
        if (targets[joint] == from) { continue; }
        arrived = false;

        float distance;
        if (!arm_servo_speed_distance(ids[joint], from, targets[joint], &distance)) {
            return IK_STEP_REJECTED;
        }
        float units_left = fabsf((float)targets[joint] - (float)from);
        float allowed = ARM_SPEED_DEG_S * (float)period_ms / 1000.0f;
        max_units[joint] = (int)(allowed * units_left / distance + 0.0001f);
        if (max_units[joint] < 1) { return IK_STEP_REJECTED; }  /* period_ms is too short */

        float left = fabsf((float)targets[joint] - exact_position[ids[joint]]);
        if (left * fraction > (float)max_units[joint]) { fraction = (float)max_units[joint] / left; }
    }
    if (arrived) { return IK_STEP_ARRIVED; }

    uint16_t next[5];
    float exact[5];
    for (unsigned joint = 0; joint < 5U; ++joint) {
        int from = last_position[ids[joint]];
        exact[joint] = fraction >= 1.0f ? (float)targets[joint] :
            exact_position[ids[joint]] + ((float)targets[joint] - exact_position[ids[joint]]) * fraction;
        int units = (int)lroundf(exact[joint]);
        if (units > from + max_units[joint]) { units = from + max_units[joint]; }
        if (units < from - max_units[joint]) { units = from - max_units[joint]; }
        next[joint] = (uint16_t)units;
        if (!servo_move_wait(ARM_UART_HW, ids[joint], next[joint], move_ms)) { return IK_STEP_REJECTED; }
    }
    if (!servo_start_queued(ARM_UART_HW)) { return IK_STEP_REJECTED; }

    /* The caller waits for this step before starting the next one. */
    for (unsigned joint = 0; joint < 5U; ++joint) {
        remember_position(ids[joint], next[joint]);
        exact_position[ids[joint]] = exact[joint];
    }
    return IK_STEP_MOVING;
}

bool ik_position(float *x, float *y, float *z)
{
    kin_joints_t joints;
    for (unsigned joint = 0; joint < KIN_JOINTS; ++joint) {
        const uint8_t id = servo_ids[joint];
        float degrees;
        if (!position_known[id] || !arm_servo_angle(id, last_position[id], &degrees)) { return false; }
        joints.angle[joint] = to_rad(degrees);
    }
    kin_forward(&joints, x, y, z);
    return true;
}

void ik_print_position(void)
{
    print("servo 6=%u 5=%u 4=%u 3=%u 2=%u\n", last_position[ARM_BASE_ID], last_position[ARM_SHOULDER_ID],
          last_position[ARM_ELBOW_ID], last_position[ARM_WRIST_ID], last_position[ARM_ROLL_ID]);
}

void ik_run(void)
{
    bool polar_mode = ARM_IK_INPUT_POLAR != 0;
    if (!ik_init()) {
        CY_ASSERT(0);
        return;
    }

    print_help(polar_mode);
    print("Servos 2..6 move on the first valid target; startup pose is not measured\n");

    char line[LINE_SIZE];
    for (;;) {
        print("> ");
        size_t length = read_line(line, sizeof(line));
        while (length > 0U && (line[length - 1U] == ' ' || line[length - 1U] == '\t')) {
            line[--length] = '\0';
        }
        const char *text = line;
        while (*text == ' ' || *text == '\t') { ++text; }

        float values[3];
        if (text[0] == '?') {
            print_help(polar_mode);
        } else if ((text[0] == 'c' || text[0] == 'C' || text[0] == 'p' || text[0] == 'P') &&
                   text[1] == '\0') {
            polar_mode = text[0] == 'p' || text[0] == 'P';
            print_mode(polar_mode);
        } else if (text[0] == 'p' || text[0] == 'P') {
            if (parse_numbers(&text[1], values) == 3U) {
                kin_polar_t target = { values[0], to_rad(values[1]), to_rad(values[2]) };
                move_to(target);
            } else {
                print("usage: p r theta phi\n");
            }
        } else {
            unsigned count = parse_numbers(text, values);
            if (count == 2U) {
                move_servo(values[0], values[1]);
            } else if (count == 3U) {
                if (polar_mode) {
                    kin_polar_t target = { values[0], to_rad(values[1]), to_rad(values[2]) };
                    move_to(target);
                } else {
                    move_to(kin_cartesian_to_polar(values[0], values[1], values[2]));
                }
            } else {
                print("usage: %s or id position (c/p to switch, ? for help)\n",
                      polar_mode ? "r theta phi" : "x y z");
            }
        }
    }
}

#endif
