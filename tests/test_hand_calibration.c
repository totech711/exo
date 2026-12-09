#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include "modules/hand_calibration.h"
#include "xmc_ccu4.h"
#include "xmc_uart.h"

XMC_USIC_CH_t test_uart, test_terminal_uart;
XMC_CCU4_SLICE_t test_slices[5] = {{0}, {1}, {2}, {3}, {4}};
XMC_CCU4_MODULE_t test_modules[2] = {{0}, {1}};
static jmp_buf finished;
static const char *input;
static char output[12000];
static unsigned output_length, moves, transfers;
static const unsigned fingers[] = {1, 1, 0, 0, 2, 3, 4, 4};
static const unsigned compares[] = {3375, 1350, 2475, 5400, 4725, 2700, 3377, 3600};

uint32_t XMC_UART_CH_GetStatusFlag(XMC_USIC_CH_t *uart)
{
    assert(uart == &test_terminal_uart);
    if (*input == '\0') { longjmp(finished, 1); }
    return 1U;
}
void XMC_UART_CH_ClearStatusFlag(XMC_USIC_CH_t *uart, uint32_t flags)
{ (void)uart; (void)flags; }
uint16_t XMC_UART_CH_GetReceivedData(XMC_USIC_CH_t *uart)
{ (void)uart; return (uint16_t)*input++; }
bool XMC_USIC_CH_TXFIFO_IsFull(XMC_USIC_CH_t *uart)
{ (void)uart; return false; }
bool XMC_USIC_CH_RXFIFO_IsEmpty(XMC_USIC_CH_t *uart)
{ (void)uart; if (*input == '\0') { longjmp(finished, 1); } return false; }
void XMC_UART_CH_Transmit(XMC_USIC_CH_t *uart, uint16_t data)
{
    (void)uart;
    assert(output_length + 1U < sizeof(output));
    output[output_length++] = (char)data;
    output[output_length] = '\0';
}
void XMC_CCU4_SLICE_SetTimerCompareMatch(XMC_CCU4_SLICE_t *slice, uint16_t compare)
{
    assert(moves < sizeof(fingers) / sizeof(fingers[0]));
    assert(slice->finger == fingers[moves]);
    assert(compare == compares[moves]);
    ++moves;
}
void XMC_CCU4_EnableShadowTransfer(XMC_CCU4_MODULE_t *module, uint32_t mask)
{
    unsigned finger = fingers[transfers++];
    assert(module == (finger < 3U ? CCU42 : CCU41));
    assert(mask == (1U << (finger < 3U ? finger + 1U : finger - 3U)));
}

int main(void)
{
    for (unsigned fifo = 0; fifo < 2U; ++fifo) {
        test_terminal_uart.TBCTR = fifo;
        test_terminal_uart.RBCTR = fifo;
        input = "?\r\n2 1500\r\n600\n1 1100\r1 2400\n3 2100\n4 1200\n5 1501\n"
                "0 1000\n6 1000\n1 1099\n1 2401\n2 599\n2 2101\n"
                "nan\n-1\n2 1500junk\n2 1500 3\n2 1.5\n99999999999999999999999\n"
                "2 1500                                                    \n"
                "1609\b0\r\n";
        moves = transfers = output_length = 0U;
        if (setjmp(finished) == 0) { hand_calibration_run(); }
        assert(moves == 8U && transfers == 8U);
        assert(strstr(output, "rejected: invalid or too long command") != NULL);
        assert(strstr(output, "SET,finger=5,pulse_us=1600,compare=3600") != NULL);
    }
    puts("PASS: hand calibration commands, ranges, selection, PWM routing, FIFO, overflow, CRLF and backspace");
}
