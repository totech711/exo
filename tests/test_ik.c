#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "modules/ik.h"
#include "modules/arm_config.h"
#include "modules/arm_calibration.h"
#include "library/servo_bus.h"

XMC_USIC_CH_t test_uart;
XMC_USIC_CH_t test_terminal_uart;
static const char input[] = "150 0 30\np 150 0 30\np 300 0 140\n"
    "3 500\n3 550\n1 500\n2 500\n"
    "0 500\n7 500\n254 500\n3 -1\n3 1001\n3 500.5\n3.5 500\n"
    "3 946\n5 139\n5 841\n3 nan\np nan 0 0\ninvalid\n"
    "c\n?\n150 0 30\np\n?\n150 0 30\n"
    " C \n150 0 30\n P \n150 0 30\n3 500\n"
    "1 1000\n1 0\n1 0\n1 1\n3 945\n5 140\n5 840\n"
    "p 185 0 140\np 185 0 90\nc\np\np 300 0 140\np 185 0 91\np 185 0 89\n"
    "p 150 0 30\np 185 0 140\n2 0\np 185 0 90\n";
static size_t input_offset, output_length, move_count, direct_count, start_count, completed_moves;
static char output[16384];
static uint16_t positions[65];
static uint16_t durations[13];
static bool known[7], pending[7];
static uint16_t previous[7], targets_pending[7];
static uint16_t pending_duration, queue_duration;
static jmp_buf finished;

static unsigned required_duration(uint8_t id, uint16_t target)
{
    uint16_t from, to;
    float distance;
    assert(arm_servo_units_limits(id, &from, &to));
    if (known[id]) { from = previous[id]; to = target; }
    assert(arm_servo_speed_distance(id, from, to, &distance));
    unsigned ms = (unsigned)ceilf(distance * 1000.0f / ARM_SPEED_DEG_S);
    return ms == 0U ? 1U : ms;
}

uint32_t XMC_UART_CH_GetStatusFlag(XMC_USIC_CH_t *uart)
{
    assert(uart == &test_terminal_uart);
    if (input[input_offset] == '\0') { longjmp(finished, 1); }
    return XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION;
}

void XMC_UART_CH_ClearStatusFlag(XMC_USIC_CH_t *uart, uint32_t flags)
{
    assert(uart == &test_terminal_uart);
    assert(flags & XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION);
}

uint16_t XMC_UART_CH_GetReceivedData(XMC_USIC_CH_t *uart)
{
    assert(uart == &test_terminal_uart);
    return (uint16_t)input[input_offset++];
}

void XMC_UART_CH_Transmit(XMC_USIC_CH_t *uart, uint16_t data)
{
    assert(uart == &test_terminal_uart);
    assert(output_length + 1U < sizeof(output));
    output[output_length++] = (char)data;
}

void XMC_Delay(uint32_t milliseconds)
{
    if (pending_duration == 0U) {
        assert(milliseconds == 10U); /* Torque setup only. */
        return;
    }
    assert(milliseconds == pending_duration);
    for (unsigned id = 1U; id <= 6U; ++id) {
        if (pending[id]) {
            known[id] = true;
            previous[id] = targets_pending[id];
            pending[id] = false;
        }
    }
    pending_duration = 0U;
    ++completed_moves;
}

bool servo_set_torque(XMC_USIC_CH_t *uart, uint8_t id, bool enabled)
{
    assert(uart == &test_uart && enabled && id >= 1U && id <= 6U);
    return true;
}

bool servo_move(XMC_USIC_CH_t *uart, uint8_t id, uint16_t position, uint16_t duration)
{
    static const uint8_t ids[] = {3U, 3U, 1U, 2U, 3U, 1U, 1U, 1U, 1U, 3U, 5U, 5U, 2U};
    static const uint16_t targets[] = {500U, 550U, 500U, 500U, 500U, 1000U, 0U, 0U, 1U, 945U, 140U, 840U, 0U};
    assert(uart == &test_uart && direct_count < 13U);
    assert(id == ids[direct_count] && position == targets[direct_count]);
    assert(duration == required_duration(id, position) && duration >= 1U && duration <= 30000U);
    if (direct_count == 1U) { assert(duration == (12500U + ARM_SPEED_DEG_S - 1U) / ARM_SPEED_DEG_S); }
    if (direct_count == 3U) { assert(duration == (125000U + ARM_SPEED_DEG_S - 1U) / ARM_SPEED_DEG_S); }
    if (direct_count == 2U || direct_count == 6U) {
        assert(duration == (240000U + ARM_SPEED_DEG_S - 1U) / ARM_SPEED_DEG_S);
    }
    if (direct_count == 7U) { assert(duration == 1U); }
    if (direct_count == 8U) { assert(duration == (240U + ARM_SPEED_DEG_S - 1U) / ARM_SPEED_DEG_S); }
    assert(pending_duration == 0U);
    pending_duration = duration;
    pending[id] = true;
    targets_pending[id] = position;
    ++direct_count;
    return true;
}

// uart is the chanel connected to servo bus
// id is the id of the servo being commanded
// position is the target position in servo units
// duration is the time needed to complete the movement in ms
// This prepares the servo to execute the movements but does not actually start the movement
bool servo_move_wait(XMC_USIC_CH_t *uart, uint8_t id, uint16_t position, uint16_t duration)
{
    static const uint8_t ids[] = {6U, 5U, 4U, 3U, 2U};
    static const uint16_t expected_roll[] = {0, 0, 0, 0, 0, 0, 767, 767, 767, 767, 0, 767, 0};
    assert(uart == &test_uart && move_count < 65U);
    assert(id == ids[move_count % 5U] && position <= 1000U);
    if (id == 2U) { assert(position == expected_roll[move_count / 5U]); }
    if (id == 3U) { assert(position <= 945U); }
    if (id == 5U) { assert(position >= 140U && position <= 840U); }
    if (move_count % 5U == 0U) { queue_duration = duration; }
    assert(duration == queue_duration && duration >= 1U && duration <= 30000U);
    pending[id] = true;
    targets_pending[id] = position;
    positions[move_count++] = position;
    return true;
}

// only need to call this once after queueing all the servos.
bool servo_start_queued(XMC_USIC_CH_t *uart)
{
    assert(uart == &test_uart);
    assert(move_count == 5U * (start_count + 1U));
    assert(completed_moves == start_count + direct_count);
    unsigned required = 1U;
    for (unsigned id = 2U; id <= 6U; ++id) {
        assert(pending[id]);
        unsigned ms = required_duration((uint8_t)id, targets_pending[id]);
        if (ms > required) { required = ms; }
    }
    assert(queue_duration == required);
    assert(pending_duration == 0U);
    pending_duration = queue_duration;
    durations[start_count] = queue_duration;
    ++start_count;
    return true;
}

int main(void)
{
    if (setjmp(finished) == 0) { ik_run(); }
    assert(move_count == 65U && start_count == 13U && direct_count == 13U && completed_moves == 26U);
    assert(durations[0] == (300000U + ARM_SPEED_DEG_S - 1U) / ARM_SPEED_DEG_S);
    assert(strstr(output, "out of reach (r too large)") != NULL);
    assert(strstr(output, "hand orientation: backward (palm down)") != NULL);
    assert(strstr(output, "hand orientation: forward (palm down); switching orientation") != NULL);
    assert(strstr(output, "hand orientation: backward (palm down); switching orientation") != NULL);
    assert(strstr(output, "direct servo 3=550 (IK and leveling bypassed)") != NULL);
    assert(strstr(output, "Target: wrist servo 3 axis; origin XY at base axis, Z at shoulder pivot") != NULL);
    const char *polar_target = "target x 129.9 y 0.0 z 75.0 mm | r 150.0 theta 0.0 phi 30.0";
#if ARM_IK_INPUT_POLAR
    assert(strstr(output, "Input mode: polar") != NULL);
    assert(strstr(output, "usage: r theta phi") != NULL);
    const char *first = strstr(output, polar_target);
    assert(first != NULL && strstr(first + 1, polar_target) != NULL);
    assert(memcmp(&positions[0], &positions[5], 5U * sizeof(positions[0])) == 0);
    assert(durations[1] == 1U); /* Repeating a known pose needs no travel. */
#else
    assert(strstr(output, "Input mode: cartesian") != NULL);
    assert(strstr(output, "usage: x y z") != NULL);
    assert(strstr(output, "target x 150.0 y 0.0 z 30.0") != NULL);
    assert(strstr(output, polar_target) != NULL);
    assert(memcmp(&positions[0], &positions[5], 5U * sizeof(positions[0])) != 0);
#endif
    /* Lower/uppercase switches give the same targets; switching alone never moves. */
    assert(memcmp(&positions[10], &positions[20], 5U * sizeof(positions[0])) == 0);
    assert(memcmp(&positions[15], &positions[25], 5U * sizeof(positions[0])) == 0);
    assert(memcmp(&positions[10], &positions[15], 5U * sizeof(positions[0])) != 0);
    assert(memcmp(&positions[5], &positions[15], 5U * sizeof(positions[0])) == 0);
    const char *cart_help = strstr(output, "> c\r\nInput mode: cartesian");
    assert(cart_help != NULL);
    cart_help = strstr(cart_help, "Input mode: cartesian");
    assert(strstr(cart_help + 1, "Input mode: cartesian") != NULL);
    const char *polar_help = strstr(output, "> p\r\nInput mode: polar");
    assert(polar_help != NULL);
    polar_help = strstr(polar_help, "Input mode: polar");
    assert(strstr(polar_help + 1, "Input mode: polar") != NULL);
    printf("PASS: IK startup %s at %u deg/s, c/p switching, speed-limited leveling, orientation persistence/fallback/manual reset, direct commands and limits\n",
           ARM_IK_INPUT_POLAR ? "polar" : "cartesian", (unsigned)ARM_SPEED_DEG_S);
    return 0;
}
