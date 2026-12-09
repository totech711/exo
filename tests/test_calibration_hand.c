#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "modules/calibration_hand.h"
#include "xmc_ccu4.h"
#include "xmc_uart.h"

XMC_USIC_CH_t test_uart, test_terminal_uart;
XMC_CCU4_SLICE_t test_slices[5] = {{0}, {1}, {2}, {3}, {4}};
XMC_CCU4_MODULE_t test_modules[2] = {{0}, {1}};
static jmp_buf finished;
static char input[100000], output[100000];
static unsigned in_pos, out_pos, moves, transfers;
static unsigned count, total, span;

uint32_t XMC_UART_CH_GetStatusFlag(XMC_USIC_CH_t *uart)
{
    (void)uart;
    if (input[in_pos] == '\0') { longjmp(finished, 1); }
    return 1U;
}
void XMC_UART_CH_ClearStatusFlag(XMC_USIC_CH_t *uart, uint32_t flags)
{ (void)uart; (void)flags; }
uint16_t XMC_UART_CH_GetReceivedData(XMC_USIC_CH_t *uart)
{ (void)uart; return (uint16_t)input[in_pos++]; }
bool XMC_USIC_CH_TXFIFO_IsFull(XMC_USIC_CH_t *uart)
{ (void)uart; return false; }
bool XMC_USIC_CH_RXFIFO_IsEmpty(XMC_USIC_CH_t *uart)
{ return XMC_UART_CH_GetStatusFlag(uart) == 0U; }
void XMC_UART_CH_Transmit(XMC_USIC_CH_t *uart, uint16_t data)
{
    (void)uart; assert(out_pos + 1 < sizeof(output));
    output[out_pos++] = (char)data;
}
void XMC_CCU4_SLICE_SetTimerCompareMatch(XMC_CCU4_SLICE_t *slice, uint16_t compare)
{
    assert(moves < total && slice->finger == HAND_CAL_FINGER - 1U);
    unsigned index = moves < count ? moves : total - 1U - moves;
    unsigned offset = index * HAND_CAL_STEP_US;
    if (offset > span) { offset = span; }
    unsigned pulse = HAND_CAL_FINGER == 1 ? 1100U + offset : 2100U - offset;
    assert(compare == (pulse * 9U + 2U) / 4U);
    ++moves;
}
void XMC_CCU4_EnableShadowTransfer(XMC_CCU4_MODULE_t *module, uint32_t mask)
{
    assert(module == (HAND_CAL_FINGER <= 3 ? CCU42 : CCU41));
    assert(mask == (1U << (HAND_CAL_FINGER <= 3 ? HAND_CAL_FINGER : HAND_CAL_FINGER - 4)));
    ++transfers;
}

int main(void)
{
    span = HAND_CAL_FINGER == 1 ? 1300U : 1500U;
    count = (span + HAND_CAL_STEP_US - 1U) / HAND_CAL_STEP_US + 1U;
    total = count * (HAND_CAL_BOTH_DIRECTIONS ? 2U : 1U);
    size_t length = (size_t)sprintf(input, "?\r\nbegin\r\n");
    for (unsigned point = 0; point < total; ++point) {
        length += (size_t)sprintf(input + length, "\r\n\r\n\r\nsaved 9999\r\nsaved %u\r\n", point);
    }
    sprintf(input + length, "\r\n");
    if (setjmp(finished) == 0) { calibration_hand_run(); }
    assert(moves == total && transfers == total);
    assert(strstr(output, "DONE,human-cal\r\n") != NULL);
    assert(strstr(output, "CAPTURE,0,") != NULL);
    assert(strstr(output, "SAVED,0\r\n") != NULL);
    assert(strstr(output, "rejected:") != NULL);
    printf("PASS: human calibration finger %u, step %u, %u points, CRLF, save acknowledgement and endpoints\n",
           (unsigned)HAND_CAL_FINGER, (unsigned)HAND_CAL_STEP_US, total);
}
