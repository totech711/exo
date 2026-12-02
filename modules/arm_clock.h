#ifndef ARM_CLOCK_H
#define ARM_CLOCK_H

#include <stdbool.h>
#include <stdint.h>

/* Millisecond clock on SysTick, for DEMO=fingers (and DEMO=track on the
   camera-test branch). XMC_Delay() does not use SysTick. The clock stops while
   the debugger has the board paused. */

// Start the clock. Call once after cybsp_init(). Returns false if it cannot start.
bool arm_clock_init(void);

// Milliseconds since it started. Compare times by subtracting, which stays
// correct when the count wraps.
uint32_t arm_clock_ms(void);

#endif
