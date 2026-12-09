#ifndef FINGER_PACKET_H
#define FINGER_PACKET_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Glove board -> hand board and arm board over XBee: the glove's XBee
 * broadcasts, so both hear every packet. Same framing as the camera's position
 * packet (library/track_packet.h), multi-byte fields little-endian:
 *
 *   A5 5A | type u8 | seq u8 | len u8 | payload[len] | checksum u16
 *
 *   checksum = 16-bit sum of the type, seq, len and payload bytes
 *
 * Finger packet (type 0x46 'F', len 15):
 *   valid u8        bit i (0..4) set: finger i's closure is a target; others hold
 *                   bit 5 (FINGER_PKT_ROLL): roll_ddeg is the hand's roll
 *                   bit 6 (FINGER_PKT_PITCH): pitch_ddeg is the hand's pitch
 *   closure u16 x5  thumb, index, middle, ring, pinky:
 *                   0 = open .. FINGER_CLOSED = closed (the hand's pulse limits)
 *   roll_ddeg i16   tenths of a degree, -1800..1800, from the glove's IMU
 *   pitch_ddeg i16  tenths of a degree, -900..900 (library/hand_tilt.h has the signs)
 *
 * The hand board uses the fingers, the arm board the roll and pitch. Packets of
 * len 11 (fingers only, from glove firmware before December 9, 2026) are still
 * read, without roll or pitch.
 */

#define FINGER_PKT_SYNC0   0xA5U
#define FINGER_PKT_SYNC1   0x5AU
#define FINGER_PKT_TYPE    0x46U
#define FINGER_PKT_FINGERS 5U
#define FINGER_PKT_LEN_OLD (1U + 2U * FINGER_PKT_FINGERS)
#define FINGER_PKT_LEN     (FINGER_PKT_LEN_OLD + 4U)
#define FINGER_PKT_SIZE    (5U + FINGER_PKT_LEN + 2U)
#define FINGER_CLOSED      1000U
#define FINGER_ALL_VALID   ((1U << FINGER_PKT_FINGERS) - 1U)
#define FINGER_PKT_ROLL    0x20U
#define FINGER_PKT_PITCH   0x40U
#define FINGER_PKT_ROLL_MAX  1800   /* tenths of a degree */
#define FINGER_PKT_PITCH_MAX 900

typedef struct {
    uint8_t seq;
    uint8_t valid;                          /* bit i: finger i (0 = thumb); FINGER_PKT_ROLL, _PITCH */
    uint16_t closure[FINGER_PKT_FINGERS];   /* 0..FINGER_CLOSED */
    int16_t roll_ddeg, pitch_ddeg;          /* when their valid bit is set; 0 otherwise */
} finger_packet_t;

/* Writes one packet into out. Closures above FINGER_CLOSED are sent as
   FINGER_CLOSED, and roll and pitch outside their range as the nearest end.
   Returns FINGER_PKT_SIZE. */
size_t finger_packet_encode(const finger_packet_t *packet, uint8_t out[FINGER_PKT_SIZE]);

typedef struct {
    uint8_t state;
    uint8_t count;
    uint8_t length;                         /* this packet's len */
    uint8_t frame[3U + FINGER_PKT_LEN];     /* type, seq, len, payload */
    uint16_t checksum;
} finger_parser_t;

void finger_parser_reset(finger_parser_t *parser);

/* Feeds one received byte. Returns true when a valid finger packet just
   completed and *packet was written; otherwise *packet is untouched. Other
   packet types, bad checksums, closures above FINGER_CLOSED and roll or pitch
   out of range are dropped. */
bool finger_parser_feed(finger_parser_t *parser, uint8_t byte, finger_packet_t *packet);

#endif
