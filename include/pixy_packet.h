#ifndef PIXY_PACKET_H
#define PIXY_PACKET_H

#include <stddef.h>
#include <stdint.h>
#include "xmc_usic.h"
#include "pixy.h"

/*
 * Camera-only packet (all multi-byte fields little-endian):
 *
 *   A5 5A | type u8 (0x50) | seq u8 | len u8 | payload[len] | checksum u16
 *
 *   checksum = 16-bit sum of the type, seq, len and payload bytes
 *
 *   payload, once per camera (cam 0 then cam 1):
 *     status i8   0 = fresh frame, PIXY_ERR_BUSY = stale (previous frame repeated),
 *                 other negative = camera error (count will be 0)
 *     count  u8   number of objects that follow
 *     count x object (6 bytes):
 *       sig   u8   signature (color) 1-7
 *       x     u16  0-315
 *       y     u8   0-207
 *       w     u8   width,  clamped to 255
 *       h     u8   height, clamped to 255
 */

#define PIXY_PKT_SYNC0     0xA5
#define PIXY_PKT_SYNC1     0x5A
#define PIXY_PKT_TYPE      0x50
#define PIXY_PKT_HDR_SIZE  5
#define PIXY_PKT_CHK_SIZE  2
#define PIXY_PKT_OBJ_SIZE  6
#define PIXY_PKT_CAM_SIZE  (2 + PIXY_MAX_BLOCKS * PIXY_PKT_OBJ_SIZE)
#define PIXY_PACKET_MAX    (PIXY_PKT_HDR_SIZE + PIXY_NUM_CAMS * PIXY_PKT_CAM_SIZE + PIXY_PKT_CHK_SIZE)

// Latest result for one camera
typedef struct {
    int8_t       status;                    // 0, PIXY_ERR_BUSY (stale), or other PIXY_ERR_*
    uint8_t      count;                     // valid entries in blocks[]
    pixy_block_t blocks[PIXY_MAX_BLOCKS];
} pixy_cam_frame_t;

// Reads one camera into frame. On BUSY the previous blocks are kept and status
// is set to PIXY_ERR_BUSY. On other errors count is set to 0.
void pixy_frame_update(uint8_t cam, uint8_t sigmap, pixy_cam_frame_t *frame);

// Serializes all cameras into out. Returns packet length, or 0 if cap is too small.
size_t pixy_packet_pack(uint8_t seq, const pixy_cam_frame_t cams[PIXY_NUM_CAMS],
                        uint8_t *out, size_t cap);

#endif
