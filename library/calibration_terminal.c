#if defined(APP_HAND_CALIBRATION) || defined(APP_FLEX_CALIBRATION) || defined(APP_CALIBRATION_HAND) || \
    defined(APP_FINGERS)

#include "calibration_terminal.h"
#include "cybsp.h"
#include "xmc_uart.h"
#include <stdarg.h>
#include <stdio.h>

#ifndef CALIBRATION_UART_HW
#define CALIBRATION_UART_HW CYBSP_DEBUG_UART_HW
#endif

static void put_char(char c)
{
    if (c == '\n') { put_char('\r'); }
    if ((CALIBRATION_UART_HW->TBCTR & USIC_CH_TBCTR_SIZE_Msk) != 0U) {
        while (XMC_USIC_CH_TXFIFO_IsFull(CALIBRATION_UART_HW)) {}
    }
    XMC_UART_CH_Transmit(CALIBRATION_UART_HW, (uint16_t)c);
}

void calibration_print(const char *format, ...)
{
    char buffer[192];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    for (const char *c = buffer; *c != '\0'; ++c) { put_char(*c); }
}

static char get_char(void)
{
    if ((CALIBRATION_UART_HW->RBCTR & USIC_CH_RBCTR_SIZE_Msk) != 0U) {
        while (XMC_USIC_CH_RXFIFO_IsEmpty(CALIBRATION_UART_HW)) {}
    } else {
        const uint32_t flags = XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
                               XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION;
        while ((XMC_UART_CH_GetStatusFlag(CALIBRATION_UART_HW) & flags) == 0U) {}
        XMC_UART_CH_ClearStatusFlag(CALIBRATION_UART_HW, flags);
    }
    return (char)XMC_UART_CH_GetReceivedData(CALIBRATION_UART_HW);
}

static bool read_line(char *line, size_t size, bool allow_empty)
{
    static bool after_cr;
    size_t length = 0;
    bool invalid = size == 0U;
    for (;;) {
        char c = get_char();
        if (after_cr && c == '\n') { after_cr = false; continue; }
        after_cr = c == '\r';
        if (c == '\r' || c == '\n') {
            if (length == 0U && !invalid && !allow_empty) { continue; }
            put_char('\n');
            if (size != 0U) { line[length] = '\0'; }
            return !invalid;
        }
        if (invalid) { continue; }
        if (c == '\b' || c == 0x7F) {
            if (length != 0U) {
                --length;
                calibration_print("\b \b");
            }
        } else if ((c >= ' ' && c <= '~') || c == '\t') {
            if (length + 1U >= size) { invalid = true; }
            else { line[length++] = c; put_char(c); }
        } else {
            invalid = true;
        }
    }
}

bool calibration_read_line(char *line, size_t size)
{
    return read_line(line, size, false);
}

bool calibration_read_line_allow_empty(char *line, size_t size)
{
    return read_line(line, size, true);
}

#endif
