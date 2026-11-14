#ifndef SERVO_BUS_H
#define SERVO_BUS_H

#include <stdbool.h>
#include <stdint.h>
#include "xmc_uart.h"

#define SERVO_BUS_MOVE_PACKET_SIZE 10U

bool servo_bus_build_move(uint8_t packet[SERVO_BUS_MOVE_PACKET_SIZE],
                          uint8_t servo_id, uint16_t position, uint16_t duration_ms);
bool servo_move(XMC_USIC_CH_t *uart, uint8_t servo_id,
                uint16_t position, uint16_t duration_ms);
bool servo_set_torque(XMC_USIC_CH_t *uart, uint8_t servo_id, bool enabled);

#endif
