#include <assert.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "flexsensor/flex_calibration.h"
#include "xmc_vadc.h"
#include "xmc_uart.h"

XMC_USIC_CH_t test_uart, test_terminal_uart;
XMC_VADC_GROUP_t test_adc;
static jmp_buf finished;
static unsigned conversions, reports, request_at, requested, pending;

void XMC_VADC_GROUP_ScanTriggerConversion(XMC_VADC_GROUP_t *group)
{ assert(group == VADC_G0); ++conversions; pending = 1U; }
uint32_t XMC_VADC_GROUP_GetDetailedResult(XMC_VADC_GROUP_t *group, uint32_t reg)
{
    assert(group == VADC_G0 && reg == 0U);
    if (!pending || reports == 2U) { return 0U; }
    pending = 0U;
    return VADC_G_RES_VF_Msk | (1000U + conversions);
}
void XMC_Delay(uint32_t ms) { assert(ms == 1U); }
uint32_t XMC_UART_CH_GetStatusFlag(XMC_USIC_CH_t *uart)
{ (void)uart; return reports == 1U && !requested ? 1U : 0U; }
void XMC_UART_CH_ClearStatusFlag(XMC_USIC_CH_t *uart, uint32_t flags)
{ (void)uart; (void)flags; }
bool XMC_USIC_CH_RXFIFO_IsEmpty(XMC_USIC_CH_t *uart)
{ return XMC_UART_CH_GetStatusFlag(uart) == 0U; }
uint16_t XMC_UART_CH_GetReceivedData(XMC_USIC_CH_t *uart)
{ (void)uart; requested = 1U; request_at = conversions; return 's'; }
void calibration_print(const char *format, ...)
{
    char buffer[250];
    va_list args; va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args); va_end(args);
    if (strncmp(buffer, "RAW,", 4) == 0) {
        assert(strcmp(buffer, "RAW,0,2,1016,1009,1001,1016,16\n") == 0);
        ++reports;
    } else if (strncmp(buffer, "SAMPLE,", 7) == 0) {
        assert(requested && conversions - request_at == 16U);
        assert(strcmp(buffer, "SAMPLE,1,2,1032,1025,1017,1032,16\n") == 0);
        ++reports;
    } else if (strncmp(buffer, "ERROR,", 6) == 0) {
        assert(reports == 2U);
        longjmp(finished, 1);
    }
}
int main(void)
{
    if (setjmp(finished) == 0) { flex_calibration_run(); }
    puts("PASS: flex averaging, min/max, fresh requested samples, sequence and ADC timeout");
}
