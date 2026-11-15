#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include "modules/hand.h"
#include "xmc_ccu4.h"
#include "xmc_common.h"

XMC_CCU4_SLICE_t test_slices[5] = { {0}, {1}, {2}, {3}, {4} };
XMC_CCU4_MODULE_t test_modules[2] = { {0}, {1} };
static const uint16_t targets[3][5] = {
    { 5400, 1350, 1350, 1350, 1350 },
    { 2475, 4725, 4725, 4725, 4725 },
    { 5400, 4725, 4725, 1350, 1350 }
};
static uint16_t current[5] = { 2475, 4725, 4725, 4725, 4725 };
static unsigned transition;
static unsigned elapsed;
static unsigned total_ms;
static unsigned writes;
static unsigned phase;
static jmp_buf finished;

void XMC_Delay(uint32_t milliseconds)
{
    assert(phase == 0U && writes == 0U);
    unsigned remaining = HAND_DURATION_MS - elapsed;
    assert(milliseconds == (remaining < 20U ? remaining : 20U));
    assert(milliseconds > 0U);
    elapsed += milliseconds;
    total_ms += milliseconds;
    phase = 1U;
}

void XMC_CCU4_SLICE_SetTimerCompareMatch(XMC_CCU4_SLICE_t *slice, uint16_t compare)
{
    assert(phase == 1U);
    unsigned finger = slice->finger;
    assert(finger < 5U && (writes & (1U << finger)) == 0U);
    uint16_t target = targets[transition % 3U][finger];
    uint16_t start = targets[transition == 0U ? 1U : (transition - 1U) % 3U][finger];
    assert(compare >= (finger == 0U ? 2475U : 1350U));
    assert(compare <= (finger == 0U ? 5400U : 4725U));
    if (target >= start) { assert(compare >= current[finger] && compare <= target); }
    else { assert(compare <= current[finger] && compare >= target); }
    if (elapsed * 2U == HAND_DURATION_MS) {
        assert(abs((int)compare * 2 - start - target) <= 1);
    }
    if (elapsed == HAND_DURATION_MS) { assert(compare == target); }
    current[finger] = compare;
    writes |= 1U << finger;
}

void XMC_CCU4_EnableShadowTransfer(XMC_CCU4_MODULE_t *module, uint32_t mask)
{
    assert(writes == 31U);
    if (module == CCU42) {
        assert(phase == 1U && mask == 14U);
        phase = 2U;
        return;
    }
    assert(module == CCU41 && phase == 2U && mask == 3U);
    phase = 0U;
    writes = 0U;
    if (elapsed == HAND_DURATION_MS) {
        elapsed = 0U;
        if (++transition == 4U) { longjmp(finished, 1); }
    }
}

int main(void)
{
    if (setjmp(finished) == 0) { hand_run(); }
    assert(total_ms == 4U * HAND_DURATION_MS);
    printf("PASS: hand duration %u ms, gesture sequence, bounds, interpolation, and shadow transfers\n",
           (unsigned)HAND_DURATION_MS);
    return 0;
}
