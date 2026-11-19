#include "servo_bus.h"
#include <stddef.h>

static bool send_packet(XMC_USIC_CH_t *uart, const uint8_t *packet, uint32_t length)
{
    if (uart == NULL) { return false; }

    for (uint32_t i = 0; i < length; ++i) {
        if ((uart->TBCTR & USIC_CH_TBCTR_SIZE_Msk) != 0U) {
            while (XMC_USIC_CH_TXFIFO_IsFull(uart)) {}
        }
        XMC_UART_CH_Transmit(uart, packet[i]);
    }
    return true;
}

static bool build_move(uint8_t packet[SERVO_BUS_MOVE_PACKET_SIZE], uint8_t command,
                       uint8_t servo_id, uint16_t position, uint16_t duration_ms)
{
    if (packet == NULL || servo_id > 253U || position > 1000U || duration_ms > 30000U) {
        return false;
    }

    packet[0] = 0x55U;
    packet[1] = 0x55U;
    packet[2] = servo_id;
    packet[3] = 7U;
    packet[4] = command;
    packet[5] = (uint8_t)position;
    packet[6] = (uint8_t)(position >> 8);
    packet[7] = (uint8_t)duration_ms;
    packet[8] = (uint8_t)(duration_ms >> 8);

    uint32_t checksum = 0;
    for (uint32_t i = 2; i < 9; ++i) {
        checksum += packet[i];
    }
    packet[9] = (uint8_t)~checksum;
    return true;
}

bool servo_bus_build_move(uint8_t packet[SERVO_BUS_MOVE_PACKET_SIZE],
                          uint8_t servo_id, uint16_t position, uint16_t duration_ms)
{
    return build_move(packet, 1U, servo_id, position, duration_ms);
}

bool servo_move(XMC_USIC_CH_t *uart, uint8_t servo_id,
                uint16_t position, uint16_t duration_ms)
{
    uint8_t packet[SERVO_BUS_MOVE_PACKET_SIZE];
    if (uart == NULL || !servo_bus_build_move(packet, servo_id, position, duration_ms)) {
        return false;
    }

    return send_packet(uart, packet, sizeof(packet));
}

bool servo_move_wait(XMC_USIC_CH_t *uart, uint8_t servo_id,
                     uint16_t position, uint16_t duration_ms)
{
    uint8_t packet[SERVO_BUS_MOVE_PACKET_SIZE];
    if (uart == NULL || !build_move(packet, 7U, servo_id, position, duration_ms)) {
        return false;
    }
    return send_packet(uart, packet, sizeof(packet));
}

bool servo_start_queued(XMC_USIC_CH_t *uart)
{
    /* Broadcast ID 254, MOVE_START (11); matches the bundled protocol reference. */
    const uint8_t packet[] = { 0x55U, 0x55U, 254U, 3U, 11U, (uint8_t)~(254U + 3U + 11U) };
    return send_packet(uart, packet, sizeof(packet));
}

bool servo_set_torque(XMC_USIC_CH_t *uart, uint8_t servo_id, bool enabled)
{
    if (servo_id > 253U) { return false; }

    uint8_t value = enabled ? 1U : 0U;
    uint8_t packet[] = {
        0x55U, 0x55U, servo_id, 4U, 31U, value,
        (uint8_t)~(servo_id + 4U + 31U + value)
    };
    return send_packet(uart, packet, sizeof(packet));
}
