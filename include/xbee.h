#ifndef XBEE_H
#define XBEE_H

// Arm side: RECEIVE ONLY.
// Packet (8 bytes): AA 55 | thumb index middle ring pinky (whole degrees) | CRC-8
#define FLEX_PKT_S0  0xAA
#define FLEX_PKT_S1  0x55
#define PKT_FINGERS  5
#define PKT_F_LEN    8
#define CRC_CONST    0x07

#include <stdint.h>

// Enable the XBee UART receive interrupt. Call once after cybsp_init().
void xbee_rx_init(void);

// CRC-8 (poly 0x07, init 0x00) over n bytes
uint8_t calc_crc(const uint8_t *data, int n);

// Feed one received byte into the packet state machine (called from the RX interrupt).
// buffer must hold PKT_FINGERS bytes; *fin_rec_state must start at 0.
// Returns 1 when a valid packet just completed (finger_angles updated), 0 otherwise.
int rec_finger_byte(uint8_t *buffer, uint8_t *finger_angles, int *fin_rec_state);

// Copy the newest valid packet into finger_angles[PKT_FINGERS].
// Returns 1 if a new packet arrived since the last call, 0 otherwise (finger_angles untouched).
int xbee_get_finger_angles(uint8_t *finger_angles);

#endif
