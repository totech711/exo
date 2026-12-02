#include "cam_clock.h"
#include "cybsp.h"

static volatile uint32_t milliseconds = 0;

bool cam_clock_init(void)
{
    return SysTick_Config(SystemCoreClock / 1000U) == 0U;
}

uint32_t cam_clock_ms(void)
{
    return milliseconds;
}

// Runs every millisecond, at the lowest priority
void SysTick_Handler(void)
{
    milliseconds++;
}
