#ifndef HELPER_H
#define HELPER_H

#include <stdint.h>
#include "pixy.h"

// _write() is also defined in helper.c; printf() calls it, so it needs no declaration here.

// Busy-wait for roughly ms milliseconds (CPU-loop based, not a timer).
void delay_ms(uint32_t ms);

// Print one camera's pixy_get_marker() result: r is its return code, b its block.
void print_cam(char name, int r, const pixy_block_t *b);

#endif
