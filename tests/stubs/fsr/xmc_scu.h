#ifndef TEST_FSR_XMC_SCU_H
#define TEST_FSR_XMC_SCU_H

/* The clock modules/fsr.c times its 1 ms timer from, served by test_fsr.c. */
#include <stdint.h>

uint32_t XMC_SCU_CLOCK_GetCcuClockFrequency(void);

#endif
