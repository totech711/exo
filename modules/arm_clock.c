#if defined(APP_TRACK) || defined(APP_FINGERS)

#include "arm_clock.h"
#include "cybsp.h"

static volatile uint32_t milliseconds = 0;

bool arm_clock_init(void)
{
    return SysTick_Config(SystemCoreClock / 1000U) == 0U;
}

uint32_t arm_clock_ms(void)
{
    return milliseconds;
}

// Runs every millisecond, at the lowest priority
void SysTick_Handler(void)
{
    milliseconds++;
}

#endif
