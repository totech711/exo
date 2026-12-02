#ifndef XBEE_H
#define XBEE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Camera board: send only, interrupt driven, on XBEE_UART (design.modus). */

#define XBEE_TX_MAX 32U

// Enable the XBee UART transmit buffer interrupt. Call once after cybsp_init().
void xbee_tx_init(void);

// Starts sending a copy of data[0..len). Returns false (nothing sent) if the
// previous packet is still going out or len is 0 or above XBEE_TX_MAX.
bool xbee_send(const uint8_t *data, size_t len);

#endif
