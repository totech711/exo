#ifndef FINGER_PACKET_H
#define FINGER_PACKET_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Glove board -> hand board over XBee. Same framing as the camera's position
 * packet (library/track_packet.h on the camera-test branch), multi-byte fields
 * little-endian:
 *
 *   A5 5A | type u8 | seq u8 | len u8 | payload[len] | checksum u16
 *
 *   checksum = 16-bit sum of the type, seq, len and payload bytes
 *
 * Finger packet (type 0x46 'F', len 11):
 *   valid u8        bit i set: finger i's closure is a target; others hold
 *   closure u16 x5  thumb, index, middle, ring, pinky:
 *                   0 = open .. FINGER_CLOSED = closed (the hand's pulse limits)
 */

#define FINGER_PKT_SYNC0   0xA5U
#define FINGER_PKT_SYNC1   0x5AU
#define FINGER_PKT_TYPE    0x46U
#define FINGER_PKT_FINGERS 5U
#define FINGER_PKT_LEN     (1U + 2U * FINGER_PKT_FINGERS)
#define FINGER_PKT_SIZE    (5U + FINGER_PKT_LEN + 2U)
#define FINGER_CLOSED      1000U
#define FINGER_ALL_VALID   ((1U << FINGER_PKT_FINGERS) - 1U)

typedef struct {
    uint8_t seq;
    uint8_t valid;                          /* bit i: finger i (0 = thumb) */
    uint16_t closure[FINGER_PKT_FINGERS];   /* 0..FINGER_CLOSED */
} finger_packet_t;

/* Writes one packet into out. Closures above FINGER_CLOSED are sent as
   FINGER_CLOSED. Returns FINGER_PKT_SIZE. */
size_t finger_packet_encode(const finger_packet_t *packet, uint8_t out[FINGER_PKT_SIZE]);

typedef struct {
    uint8_t state;
    uint8_t count;
    uint8_t frame[3U + FINGER_PKT_LEN];     /* type, seq, len, payload */
    uint16_t checksum;
} finger_parser_t;

void finger_parser_reset(finger_parser_t *parser);

/* Feeds one received byte. Returns true when a valid finger packet just
   completed and *packet was written; otherwise *packet is untouched. Other
   packet types, bad checksums and closures above FINGER_CLOSED are dropped. */
bool finger_parser_feed(finger_parser_t *parser, uint8_t byte, finger_packet_t *packet);

#endif
