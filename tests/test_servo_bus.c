#include <assert.h>
#include <setjmp.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "modules/arm.h"
#include "library/servo_bus.h"

XMC_USIC_CH_t test_uart;
static uint8_t sent[160];
static size_t sent_count;
static unsigned fifo_busy;
static unsigned fifo_checks;
static unsigned delays;
static unsigned torque_delays;
static jmp_buf finished;

static const uint8_t move_a[] = { 0x55, 0x55, 0x06, 0x07, 0x01, 0xF4, 0x01, 0xD0, 0x07, 0x25 };
static const uint8_t torque_on[] = { 0x55, 0x55, 0x06, 0x04, 0x1F, 0x01, 0xD5 };
static const uint8_t torque_off[] = { 0x55, 0x55, 0x06, 0x04, 0x1F, 0x00, 0xD6 };

bool XMC_USIC_CH_TXFIFO_IsFull(XMC_USIC_CH_t *uart)
{
    assert(uart == &test_uart);
    ++fifo_checks;
    if (fifo_busy != 0U) {
        --fifo_busy;
        return true;
    }
    return false;
}

void XMC_UART_CH_Transmit(XMC_USIC_CH_t *uart, uint16_t data)
{
    assert(uart == &test_uart);
    assert(fifo_busy == 0U);
    assert(sent_count < sizeof(sent));
    assert(data <= 255U);
    sent[sent_count++] = (uint8_t)data;
}

void XMC_Delay(uint32_t milliseconds)
{
    if (milliseconds == 10U) {
        assert(delays == 0U && torque_delays == 0U);
        assert(sent_count == sizeof(torque_on));
        assert(memcmp(sent, torque_on, sizeof(torque_on)) == 0);
        ++torque_delays;
        return;
    }
    assert(torque_delays == 1U);
    const uint16_t midpoint = (ARM_POSITION_A + ARM_POSITION_B) / 2U;
    const uint16_t targets[] = {
        ARM_POSITION_A, midpoint, ARM_POSITION_B, midpoint, ARM_POSITION_A,
        ARM_POSITION_B, ARM_POSITION_A, midpoint, ARM_POSITION_B, midpoint,
        ARM_POSITION_A, ARM_POSITION_B, ARM_POSITION_A
    };
    bool faster = delays == 5U || delays == 6U || delays == 11U || delays == 12U;
    uint16_t duration = faster ? 1000U : 2000U;
    uint32_t hold = (delays == 6U || delays == 12U) ? 2000U : 1000U;
    assert(milliseconds == duration + hold);
    assert(sent_count == sizeof(torque_on) + (delays + 1U) * sizeof(move_a));
    const uint8_t *packet = sent + sizeof(torque_on) + delays * sizeof(move_a);
    assert(packet[0] == 0x55U && packet[1] == 0x55U);
    assert(packet[2] == 6U && packet[3] == 7U && packet[4] == 1U);
    assert((uint16_t)(packet[5] | (packet[6] << 8)) == targets[delays]);
    assert((uint16_t)(packet[7] | (packet[8] << 8)) == duration);
    unsigned sum = 0;
    for (unsigned i = 2; i < 10; ++i) { sum += packet[i]; }
    assert((sum & 0xFFU) == 0xFFU);
    if (++delays == sizeof(targets) / sizeof(targets[0])) { longjmp(finished, 1); }
}

int main(void)
{
    uint8_t packet[SERVO_BUS_MOVE_PACKET_SIZE];
    assert(servo_bus_build_move(packet, 6, 500, 2000));
    assert(memcmp(packet, move_a, sizeof(packet)) == 0);

    const uint8_t minimum[] = { 0x55, 0x55, 0, 7, 1, 0, 0, 0, 0, 0xF7 };
    const uint8_t maximum[] = { 0x55, 0x55, 0xFD, 7, 1, 0xE8, 3, 0x30, 0x75, 0x6A };
    assert(servo_bus_build_move(packet, 0, 0, 0));
    assert(memcmp(packet, minimum, sizeof(packet)) == 0);
    assert(servo_bus_build_move(packet, 253, 1000, 30000));
    assert(memcmp(packet, maximum, sizeof(packet)) == 0);

    assert(!servo_bus_build_move(NULL, 6, 500, 2000));
    assert(!servo_bus_build_move(packet, 254, 500, 2000));
    assert(!servo_bus_build_move(packet, 255, 500, 2000));
    assert(!servo_bus_build_move(packet, 6, 1001, 2000));
    assert(!servo_bus_build_move(packet, 6, 500, 30001));
    assert(!servo_move(NULL, 6, 500, 2000));
    assert(!servo_move(&test_uart, 254, 500, 2000));
    assert(!servo_move(&test_uart, 6, 1001, 2000));
    assert(!servo_move(&test_uart, 6, 500, 30001));
    assert(sent_count == 0);

    assert(servo_move(&test_uart, 6, 500, 2000));
    assert(fifo_checks == 0);
    assert(sent_count == sizeof(move_a));
    assert(memcmp(sent, move_a, sizeof(move_a)) == 0);

    sent_count = 0;
    test_uart.TBCTR = USIC_CH_TBCTR_SIZE_Msk;
    fifo_busy = 3;
    assert(servo_move(&test_uart, 6, 500, 2000));
    assert(fifo_checks == 13U);
    assert(sent_count == sizeof(move_a));
    assert(memcmp(sent, move_a, sizeof(move_a)) == 0);

    sent_count = 0;
    assert(!servo_set_torque(NULL, 6, true));
    assert(!servo_set_torque(&test_uart, 254, true));
    assert(!servo_set_torque(&test_uart, 255, false));
    assert(sent_count == 0);
    assert(servo_set_torque(&test_uart, 6, true));
    assert(sent_count == sizeof(torque_on));
    assert(memcmp(sent, torque_on, sizeof(torque_on)) == 0);
    sent_count = 0;
    assert(servo_set_torque(&test_uart, 6, false));
    assert(sent_count == sizeof(torque_off));
    assert(memcmp(sent, torque_off, sizeof(torque_off)) == 0);

    sent_count = 0;
    assert(!servo_move_wait(NULL, 6, 500, 2000));
    assert(!servo_move_wait(&test_uart, 254, 500, 2000));
    assert(!servo_move_wait(&test_uart, 6, 1001, 2000));
    assert(!servo_move_wait(&test_uart, 6, 500, 30001));
    assert(!servo_start_queued(NULL));
    assert(sent_count == 0);
    const uint8_t queued[] = {0x55, 0x55, 6, 7, 7, 0xF4, 1, 0xD0, 7, 0x1F};
    assert(servo_move_wait(&test_uart, 6, 500, 2000));
    assert(sent_count == sizeof(queued) && memcmp(sent, queued, sizeof(queued)) == 0);
    sent_count = 0;
    const uint8_t start[] = {0x55, 0x55, 0xFE, 3, 11, 0xF3};
    assert(servo_start_queued(&test_uart));
    assert(sent_count == sizeof(start) && memcmp(sent, start, sizeof(start)) == 0);

    sent_count = 0;
    if (setjmp(finished) == 0) { arm_run(); }
    assert(delays == 13U);
    puts("PASS: packets, bounds, FIFO backpressure, torque enable, and two deliberate movement cycles");
    return 0;
}
