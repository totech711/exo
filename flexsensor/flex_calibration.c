#if defined(APP_FLEX_CALIBRATION)

#include "flex_calibration.h"
#include "../library/calibration_terminal.h"
#include "cybsp.h"
#include "xmc_vadc.h"
#include "xmc_uart.h"
#include "xmc_common.h"
#include <stdbool.h>
#include <stdint.h>

#ifndef FLEX_SENSOR_ID
#define FLEX_SENSOR_ID 2
#endif
#ifndef FLEX_ADC_GROUP
#define FLEX_ADC_GROUP VADC_G0
#endif
#ifndef FLEX_ADC_CHANNEL
#define FLEX_ADC_CHANNEL 0
#endif
#ifndef FLEX_ADC_RESULT
#define FLEX_ADC_RESULT 0
#endif
#ifndef FLEX_SAMPLES
#define FLEX_SAMPLES 16
#endif
#ifndef FLEX_REPORT_MS
#define FLEX_REPORT_MS 100
#endif
#if FLEX_SENSOR_ID < 1 || FLEX_SENSOR_ID > 5
#error "FLEX_SENSOR_ID must be 1..5."
#endif
#if FLEX_ADC_CHANNEL < 0 || FLEX_ADC_CHANNEL > 7 || FLEX_ADC_RESULT < 0 || FLEX_ADC_RESULT > 15
#error "Invalid ADC channel or result register."
#endif
#if FLEX_SAMPLES < 1 || FLEX_SAMPLES > 256 || FLEX_REPORT_MS < FLEX_SAMPLES || FLEX_REPORT_MS > 60000
#error "Use 1..256 samples and a report interval between FLEX_SAMPLES and 60000 ms."
#endif

static bool sample_requested(void)
{
    if ((CYBSP_DEBUG_UART_HW->RBCTR & USIC_CH_RBCTR_SIZE_Msk) != 0U) {
        if (XMC_USIC_CH_RXFIFO_IsEmpty(CYBSP_DEBUG_UART_HW)) { return false; }
    } else {
        const uint32_t flags = XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
                               XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION;
        if ((XMC_UART_CH_GetStatusFlag(CYBSP_DEBUG_UART_HW) & flags) == 0U) { return false; }
        XMC_UART_CH_ClearStatusFlag(CYBSP_DEBUG_UART_HW, flags);
    }
    return XMC_UART_CH_GetReceivedData(CYBSP_DEBUG_UART_HW) == 's';
}

static bool read_adc(uint32_t *raw)
{
    (void)XMC_VADC_GROUP_GetDetailedResult(FLEX_ADC_GROUP, FLEX_ADC_RESULT);
    XMC_VADC_GROUP_ScanTriggerConversion(FLEX_ADC_GROUP);
    for (unsigned wait = 0U; wait < 100U; ++wait) {
        uint32_t result = XMC_VADC_GROUP_GetDetailedResult(FLEX_ADC_GROUP, FLEX_ADC_RESULT);
        if ((result & VADC_G_RES_VF_Msk) != 0U) {
            if (((result & VADC_G_RES_CHNR_Msk) >> VADC_G_RES_CHNR_Pos) != FLEX_ADC_CHANNEL) {
                return false;
            }
            *raw = result & VADC_G_RES_RESULT_Msk;
            return true;
        }
        XMC_Delay(1U);
    }
    return false;
}

void flex_calibration_run(void)
{
    calibration_print("Flex calibration: raw ADC counts; 's' requests a fresh sample block\n");
    calibration_print("kind,sequence,sensor_id,raw,mean,min,max,samples\n");
    uint32_t sequence = 0U;
    bool requested = false;
    for (;;) {
        requested = sample_requested() || requested;
        uint32_t sum = 0U, minimum = UINT32_MAX, maximum = 0U, raw = 0U;
        bool valid = true;
        for (unsigned sample = 0U; sample < FLEX_SAMPLES; ++sample) {
            if (!read_adc(&raw)) { valid = false; break; }
            sum += raw;
            if (raw < minimum) { minimum = raw; }
            if (raw > maximum) { maximum = raw; }
            XMC_Delay(1U);
        }
        if (valid) {
            calibration_print("%s,%lu,%u,%lu,%lu,%lu,%lu,%u\n", requested ? "SAMPLE" : "RAW",
                (unsigned long)sequence++, (unsigned)FLEX_SENSOR_ID, (unsigned long)raw,
                (unsigned long)((sum + FLEX_SAMPLES / 2U) / FLEX_SAMPLES),
                (unsigned long)minimum, (unsigned long)maximum, (unsigned)FLEX_SAMPLES);
        } else {
            calibration_print("ERROR,ADC timeout or channel mismatch: check scan channel, result register and generated configuration\n");
        }
        requested = false;
        for (unsigned wait = FLEX_SAMPLES; wait < FLEX_REPORT_MS; ++wait) {
            if (sample_requested()) { requested = true; break; }
            XMC_Delay(1U);
        }
    }
}

#endif
