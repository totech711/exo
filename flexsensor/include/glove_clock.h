#ifndef GLOVE_CLOCK_H
#define GLOVE_CLOCK_H

#include <stdbool.h>
#include <stdint.h>

/* Millisecond clock on SysTick. XMC_Delay() does not use SysTick. */

// Start the clock. Call once after cybsp_init(). Returns false if it cannot start.
bool glove_clock_init(void);

// Milliseconds since it started. Compare times by subtracting, which stays
// correct when the count wraps.
uint32_t glove_clock_ms(void);

#endif
