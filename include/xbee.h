#ifndef XBEE_H
#define XBEE_H

// Glove side: SEND ONLY.
// Packet (8 bytes): AA 55 | thumb index middle ring pinky (whole degrees) | CRC-8
#define FLEX_PKT_S0  0xAA
#define FLEX_PKT_S1  0x55
#define PKT_FINGERS  5
#define PKT_F_LEN    8
#define CRC_CONST    0x07

#include <stdint.h>

// Enable the XBee UART transmit buffer interrupt
void xbee_tx_init(void);

// CRC-8 
uint8_t calc_crc(const uint8_t *data, int n);


int send_finger_angles(const float *finger_degrees);

#endif
