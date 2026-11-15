#ifndef TEST_XMC_CCU4_H
#define TEST_XMC_CCU4_H

#include <stdint.h>

typedef struct { unsigned finger; } XMC_CCU4_SLICE_t;
typedef struct { unsigned module; } XMC_CCU4_MODULE_t;
extern XMC_CCU4_SLICE_t test_slices[5];
extern XMC_CCU4_MODULE_t test_modules[2];

#define CCU42_CC41 (&test_slices[0])
#define CCU42_CC42 (&test_slices[1])
#define CCU42_CC43 (&test_slices[2])
#define CCU41_CC40 (&test_slices[3])
#define CCU41_CC41 (&test_slices[4])
#define CCU42 (&test_modules[0])
#define CCU41 (&test_modules[1])
#define XMC_CCU4_SHADOW_TRANSFER_SLICE_0 1U
#define XMC_CCU4_SHADOW_TRANSFER_SLICE_1 2U
#define XMC_CCU4_SHADOW_TRANSFER_SLICE_2 4U
#define XMC_CCU4_SHADOW_TRANSFER_SLICE_3 8U

void XMC_CCU4_SLICE_SetTimerCompareMatch(XMC_CCU4_SLICE_t *slice, uint16_t compare);
void XMC_CCU4_EnableShadowTransfer(XMC_CCU4_MODULE_t *module, uint32_t mask);

#endif
