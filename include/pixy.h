#ifndef PIXY_H
#define PIXY_H

#include <stdint.h>

#define PIXY_NUM_CAMS 2

typedef struct {
    uint16_t x, y;        // center, x: 0 to 315, y: 0 to 207
    uint16_t w, h;        // width, height
    uint8_t  index, age;  // tracking index, frames tracked
} pixy_block_t;

// Returns: 1 = marker seen, 0 = not seen, 2 = busy (no new frame),
//          negative = error
int pixy_get_marker(uint8_t cam, pixy_block_t *b);

#endif
