#ifndef TRACK_PACKET_H
#define TRACK_PACKET_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Camera board -> arm board over XBee. Same framing as the camera's raw Pixy
 * packet (camera/include/pixy_packet.h), all multi-byte fields little-endian:
 *
 *   A5 5A | type u8 | seq u8 | len u8 | payload[len] | checksum u16
 *
 *   checksum = 16-bit sum of the type, seq, len and payload bytes
 *
 * Position packet (type 0x51, len 11), hand position (INFO1) in arm coordinates:
 *   flags u8   TRACK_POS_* bits below
 *   x, y, z    i16 each, mm, wrist-axis target in the IK frame
 *              (XY origin at the base axis, Z at the shoulder pivot)
 *   roll       i16, tenths of a degree: servo 2 turned from palm down
 *   pitch      i16, tenths of a degree: servo 3 turned from level, + = fingers up
 * Roll and pitch are used only with their flag bits; otherwise the arm keeps
 * the last ones it was sent.
 */

#define TRACK_PKT_SYNC0         0xA5U
#define TRACK_PKT_SYNC1         0x5AU
#define TRACK_PKT_TYPE_POSITION 0x51U
#define TRACK_PKT_POSITION_LEN  11U
#define TRACK_PKT_POSITION_SIZE (5U + TRACK_PKT_POSITION_LEN + 2U)

#define TRACK_POS_VALID 0x01U   /* x, y, z hold a tracked position */
#define TRACK_POS_CAM_A 0x02U   /* camera A saw the wrist band this frame */
#define TRACK_POS_CAM_B 0x04U   /* camera B saw the wrist band this frame */
#define TRACK_POS_ROLL  0x08U   /* roll holds a target */
#define TRACK_POS_PITCH 0x10U   /* pitch holds a target */

typedef struct {
    uint8_t seq;
    uint8_t flags;
    int16_t x_mm, y_mm, z_mm;
    int16_t roll_ddeg, pitch_ddeg;  /* tenths of a degree */
} track_position_t;

/* Writes one position packet into out. Returns TRACK_PKT_POSITION_SIZE. */
size_t track_packet_encode(const track_position_t *position,
                           uint8_t out[TRACK_PKT_POSITION_SIZE]);

typedef struct {
    uint8_t state;
    uint8_t count;
    uint8_t frame[3U + TRACK_PKT_POSITION_LEN];   /* type, seq, len, payload */
    uint16_t checksum;
} track_parser_t;

void track_parser_reset(track_parser_t *parser);

/* Feeds one received byte. Returns true when a valid position packet just
   completed and *position was written; otherwise *position is untouched. */
bool track_parser_feed(track_parser_t *parser, uint8_t byte, track_position_t *position);

#endif
