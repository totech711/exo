#ifndef XBEE_H
#define XBEE_H

// Glove side: SEND ONLY.
// Packet (8 bytes): 
#define PIXY_PKT_S0     0xFF
#define PIXY_PKT_S1     0xAA
#define PKT_P_DATA      17
#define PKT_P_LEN       20
#define CRC_CONST       0x07

#include <stdint.h>
#include "pixy.h"

// Enable the XBee UART transmit buffer interrupt
void xbee_tx_init(void);

// CRC-8 
uint8_t calc_crc(const uint8_t *data, int n);


int send_pixy_data(const pixy_block_t *pixy_data, const int *r);

#endif
