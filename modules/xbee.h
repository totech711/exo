#ifndef XBEE_H
#define XBEE_H

#include <stdbool.h>
#include "../library/track_packet.h"

/* Arm board: receive only, interrupt driven, on XBEE_UART (design.modus). */

// Enable the XBee UART receive interrupt. Call once after cybsp_init().
void xbee_rx_init(void);

// Copy the newest valid position packet. Returns true if a new packet arrived
// since the last call, false otherwise (*position untouched).
bool xbee_get_position(track_position_t *position);

#define XBEE_LAST_BYTES 8U

// Every byte the UART receives counts here, including ones that are not part of
// a valid packet.
typedef struct {
    uint32_t bytes;                   // received since the previous report
    uint8_t count;                    // entries used in last[]
    uint8_t last[XBEE_LAST_BYTES];    // newest bytes since the previous report, oldest first
} xbee_report_t;

// Copy the report and start a new one.
void xbee_get_report(xbee_report_t *report);

#endif
