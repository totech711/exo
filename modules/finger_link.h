#ifndef FINGER_LINK_H
#define FINGER_LINK_H

#include <stdbool.h>
#include <stdint.h>
#include "../library/finger_packet.h"

/* Hand board, DEMO=fingers: finger packets from the glove board, received on
   XBEE_UART (design.modus: USIC2 CH0, RX P5.1), interrupt driven. */

// Enable the XBee UART receive interrupt. Call once after cybsp_init().
void finger_link_init(void);

// Copy the newest valid finger packet. Returns true if a new packet arrived
// since the last call, false otherwise (*packet untouched).
bool finger_link_get(finger_packet_t *packet);

#define FINGER_LINK_LAST_BYTES 8U

// Every byte the UART receives counts here, including ones that are not part of
// a valid packet.
typedef struct {
    uint32_t bytes;                         // received since the previous report
    uint32_t packets;                       // valid finger packets since the previous report
    uint8_t count;                          // entries used in last[]
    uint8_t last[FINGER_LINK_LAST_BYTES];   // newest bytes since the previous report, oldest first
} finger_link_report_t;

// Copy the report and start a new one.
void finger_link_get_report(finger_link_report_t *report);

#endif
