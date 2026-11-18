#if defined(APP_IK_TEST)

#include "ik.h"
#include "arm_config.h"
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

#define TERMINAL_UART CYBSP_DEBUG_UART_HW
#define LINE_SIZE 64U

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

/* Parses exactly three numbers separated by spaces or commas. */
static bool parse_three(const char *text, float values[3])
{
    for (int i = 0; i < 3; ++i) {
        while (is_separator(*text)) { ++text; }
        char *end;
        values[i] = strtof(text, &end);
        if (end == text) { return false; }
        text = end;
    }
    while (is_separator(*text)) { ++text; }
    return *text == '\0';
}

static void print_help(void)
{
    kin_limits_t limits = kin_limits();

    print("\nArm inverse kinematics (servos %u base, %u shoulder, %u elbow)\n",
          ARM_BASE_ID, ARM_SHOULDER_ID, ARM_ELBOW_ID);
    print("  x y z           target in mm; origin at the shoulder pivot, +x forward, +z up\n");
    print("  p r theta phi   target in polar form: mm, azimuth deg, elevation deg\n");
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

static void move_to(kin_polar_t target)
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
    kin_status_t status = kin_solve(target, &joints, &units);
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
        return;
    }

    print("joints base ");
    print_tenths(to_deg(joints.angle[KIN_BASE]));
    print(" shoulder ");
    print_tenths(to_deg(joints.angle[KIN_SHOULDER]));
    print(" elbow ");
    print_tenths(to_deg(joints.angle[KIN_ELBOW]));
    print(" deg\n");

    for (int joint = 0; joint < KIN_JOINTS; ++joint) {
        if (!servo_move(ARM_UART_HW, servo_ids[joint], units.value[joint], ARM_IK_MOVE_MS)) {
            print("servo %u move failed\n", servo_ids[joint]);
            return;
        }
    }
    print("servo %u=%u %u=%u %u=%u\n",
          servo_ids[KIN_BASE], units.value[KIN_BASE],
          servo_ids[KIN_SHOULDER], units.value[KIN_SHOULDER],
          servo_ids[KIN_ELBOW], units.value[KIN_ELBOW]);
}

void ik_run(void)
{
    for (int joint = 0; joint < KIN_JOINTS; ++joint) {
        if (!servo_set_torque(ARM_UART_HW, servo_ids[joint], true)) {
            CY_ASSERT(0);
            return;
        }
        XMC_Delay(10U);
    }
    if (!servo_set_torque(ARM_UART_HW, ARM_WRIST_ID, true) ||
        !servo_move(ARM_UART_HW, ARM_WRIST_ID, ARM_WRIST_UNITS_STRAIGHT, ARM_IK_MOVE_MS)) {
        CY_ASSERT(0);
        return;
    }

    print_help();
    print("wrist servo %u held straight at %u\n", ARM_WRIST_ID, ARM_WRIST_UNITS_STRAIGHT);

    char line[LINE_SIZE];
    for (;;) {
        print("> ");
        read_line(line, sizeof(line));

        float values[3];
        if (line[0] == '?') {
            print_help();
        } else if (line[0] == 'p' || line[0] == 'P') {
            if (parse_three(&line[1], values)) {
                kin_polar_t target = { values[0], to_rad(values[1]), to_rad(values[2]) };
                move_to(target);
            } else {
                print("usage: p r theta phi\n");
            }
        } else if (parse_three(line, values)) {
            move_to(kin_cartesian_to_polar(values[0], values[1], values[2]));
        } else {
            print("usage: x y z  (or ? for help)\n");
        }
    }
}

#endif
