#include <assert.h>
#include <setjmp.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "arm.h"
#include "library/servo_bus.h"

XMC_USIC_CH_t test_uart;
static uint8_t sent[64];
static size_t sent_count;
static unsigned fifo_busy;
static unsigned fifo_checks;
static unsigned delays;
static jmp_buf finished;

static const uint8_t move_a[] = { 0x55, 0x55, 0x06, 0x07, 0x01, 0xF4, 0x01, 0xD0, 0x07, 0x25 };
static const uint8_t move_b[] = { 0x55, 0x55, 0x06, 0x07, 0x01, 0xFE, 0x01, 0xD0, 0x07, 0x1B };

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
    assert(milliseconds == 2500U);
    const uint8_t *expected = (delays % 2U) == 0U ? move_a : move_b;
    assert(sent_count == (delays + 1U) * sizeof(move_a));
    assert(memcmp(sent + delays * sizeof(move_a), expected, sizeof(move_a)) == 0);
    if (++delays == 4U) { longjmp(finished, 1); }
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
    if (setjmp(finished) == 0) { arm_run(); }
    assert(delays == 4U);
    puts("PASS: packets, bounds, TX-only writes, FIFO backpressure, and arm A/B timing");
    return 0;
}
