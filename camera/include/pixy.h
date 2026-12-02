#ifndef PIXY_H
#define PIXY_H

#include <stdint.h>

#define PIXY_NUM_CAMS   2
#define PIXY_MAX_BLOCKS 15      // max objects read per camera per frame (18 fit in one Pixy response)

// sigmap bits for pixy_get_blocks(): bit (k-1) = signature k
#define PIXY_SIG(k)      (1u << ((k) - 1))
#define PIXY_SIGMAP_ALL  0x7F     // signatures 1-7

typedef struct {
    uint16_t sig;         // signature (color) 1-7
    uint16_t x, y;        // center, x: 0 to 315, y: 0 to 207
    uint16_t w, h;        // width, height
    uint8_t  index, age;  // tracking index, frames tracked
} pixy_block_t;

// Negative return codes
enum {
    PIXY_ERR_BUSY     = -1,   // no new frame since last request
    PIXY_ERR_NO_SYNC  = -2,   // no response sync bytes (camera not answering)
    PIXY_ERR_TOO_BIG  = -3,   // response payload bigger than our buffer
    PIXY_ERR_CHECKSUM = -4,   // checksum mismatch
    PIXY_ERR_PIXY     = -5,   // Pixy returned some other error
    PIXY_ERR_BAD_TYPE = -6,   // unexpected packet type
    PIXY_ERR_PARTIAL  = -7,   // payload not a multiple of block size
};

// Reads up to max_blocks objects matching sigmap from one camera into out[].
// Returns number of objects (>= 0), or a PIXY_ERR_* code.
int pixy_get_blocks(uint8_t cam, uint8_t sigmap, pixy_block_t *out, uint8_t max_blocks);

// Single-marker helper (signature PIXY_MARKER_SIG only).
// Returns: 1 = marker seen, 0 = not seen, 2 = busy (no new frame), negative = error
int pixy_get_marker(uint8_t cam, pixy_block_t *b);

#endif
