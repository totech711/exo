/******************************************************************************
 * File Name:   main.c
 *
 * Description: Five flex sensors on VADC group 0, read by scan sequence and
 *              mapped to joint angle via a per-sensor calibration table.
 *
 *****************************************************************************/

#include "cybsp.h"
#include "cy_utils.h"
#include "cycfg_peripherals.h" /* vadc_0_group_0_HW */

#include "xmc_uart.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#define NUM_FLEX 5
#define ADC_POLL_LIMIT 100000u /* give up rather than hang forever */
#define LOOP_DELAY 1000000u

/* ------------------------------------------------------------------------- */
/* printf -> CYBSP_DEBUG_UART.  Adds the CR, so format strings use "\n" only. */
/* ------------------------------------------------------------------------- */
int _write(int file, char *ptr, int len)
{
    (void)file;
    for (int i = 0; i < len; i++)
    {
        if (ptr[i] == '\n')
        {
            XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, '\r');
        }
        XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, ptr[i]);
    }
    return len;
}

/* ------------------------------------------------------------------------- */
/* Calibration                                                               */
/* ------------------------------------------------------------------------- */
typedef struct
{
    uint16_t count;
    uint8_t angle;
} flex_point_t;

#define CAL_N(t) (sizeof(t) / sizeof((t)[0]))

static const flex_point_t long_cal[] = {
    {1800, 0}, {1900, 30}, {2100, 45}, {2250, 60}, {2450, 70}, {2400, 90}, {2500, 150}, {2750, 180}};

/* Add a short_cal[] here once you've characterised the short sensors, then
 * point the relevant rows of flex[] at it. */

typedef struct
{
    uint8_t channel; /* VADC G0 channel number                */
    uint8_t res_reg; /* group result register it lands in     */
    const flex_point_t *cal;
    size_t cal_n;
    const char *name;
} flex_sensor_t;

static const flex_sensor_t flex[NUM_FLEX] = {
    {0, 0, long_cal, CAL_N(long_cal), "f1"},
    {1, 1, long_cal, CAL_N(long_cal), "f2"},
    {2, 2, long_cal, CAL_N(long_cal), "f3"},
    {3, 3, long_cal, CAL_N(long_cal), "f4"},
    {4, 4, long_cal, CAL_N(long_cal), "f5"},
};

/* Map raw count -> angle in TENTHS of a degree (integer, no float printf). */
static int flex_angle_x10(uint32_t raw, const flex_point_t *cal, size_t n)
{
    if (raw <= cal[0].count)
    {
        return cal[0].angle * 10;
    }
    if (raw >= cal[n - 1].count)
    {
        return cal[n - 1].angle * 10;
    }

    for (size_t i = 1; i < n; i++)
    {
        if (raw < cal[i].count)
        {
            int dcount = cal[i].count - cal[i - 1].count;
            int dangle = (cal[i].angle - cal[i - 1].angle) * 10;
            int off = (int)raw - cal[i - 1].count;
            return cal[i - 1].angle * 10 + (off * dangle) / dcount;
        }
    }
    return cal[n - 1].angle * 10;
}

/* ------------------------------------------------------------------------- */
/* VADC                                                                      */
/* ------------------------------------------------------------------------- */
static void flex_adc_init(void)
{
    /* Long sample window: the dividers are high-impedance, and the default
     * sample time of 0 does not let the sample cap settle. */
    XMC_VADC_GROUP_CLASS_t iclass = {
        .sample_time_std_conv = 31,
        .conversion_mode_standard = XMC_VADC_CONVMODE_12BIT,
        .sampling_phase_emux_channel = 0,
        .conversion_mode_emux = XMC_VADC_CONVMODE_12BIT,
    };
    XMC_VADC_GROUP_InputClassInit(vadc_0_group_0_HW, iclass,
                                  XMC_VADC_GROUP_CONV_STD, 0);

    /* Software-triggered scan over the sequence built below. */
    XMC_VADC_SCAN_CONFIG_t scan_cfg = {
        .conv_start_mode = XMC_VADC_STARTMODE_WFS,
        .req_src_priority = XMC_VADC_GROUP_RS_PRIORITY_1,
        .trigger_signal = XMC_VADC_REQ_TR_A,
        .trigger_edge = XMC_VADC_TRIGGER_EDGE_NONE,
        .gate_signal = XMC_VADC_REQ_GT_A,
        .timer_mode = false,
        .external_trigger = false,
        .req_src_interrupt = false,
        .enable_auto_scan = false,
        .load_mode = XMC_VADC_SCAN_LOAD_OVERWRITE,
    };
    XMC_VADC_GROUP_ScanInit(vadc_0_group_0_HW, &scan_cfg);

    XMC_VADC_CHANNEL_CONFIG_t ch_cfg = {
        .input_class = XMC_VADC_CHANNEL_CONV_GROUP_CLASS0,
        .lower_boundary_select = XMC_VADC_CHANNEL_BOUNDARY_GROUP_BOUND0,
        .upper_boundary_select = XMC_VADC_CHANNEL_BOUNDARY_GROUP_BOUND1,
        .event_gen_criteria = XMC_VADC_CHANNEL_EVGEN_NEVER,
        .sync_conversion = false,
        .alternate_reference = XMC_VADC_CHANNEL_REF_INTREF,
        .result_reg_number = 0, /* set per sensor below */
        .use_global_result = false,
        .result_alignment = XMC_VADC_RESULT_ALIGN_RIGHT,
        .broken_wire_detect_channel = XMC_VADC_CHANNEL_BWDCH_VAGND,
        .broken_wire_detect = false,
        .bfl = 0,
        .channel_priority = false,
        .alias_channel = XMC_VADC_CHANNEL_ALIAS_DISABLED,
    };

    /* wait_for_read_mode = true so the valid flag sticks until we read it;
     * this overrides the generated config, which leaves it false. */
    XMC_VADC_RESULT_CONFIG_t res_cfg = {
        .data_reduction_control = 0,
        .post_processing_mode = XMC_VADC_DMM_REDUCTION_MODE,
        .wait_for_read_mode = true,
        .part_of_fifo = false,
        .event_gen_enable = false,
    };

    for (int i = 0; i < NUM_FLEX; i++)
    {
        ch_cfg.result_reg_number = flex[i].res_reg;
        XMC_VADC_GROUP_ChannelInit(vadc_0_group_0_HW, flex[i].channel, &ch_cfg);
        XMC_VADC_GROUP_ResultInit(vadc_0_group_0_HW, flex[i].res_reg, &res_cfg);
        XMC_VADC_GROUP_ScanAddChannelToSequence(vadc_0_group_0_HW, flex[i].channel);
    }

    XMC_VADC_GROUP_ScanEnableArbitrationSlot(vadc_0_group_0_HW);
}

/* Poll one result register.  Returns false on timeout.  chnr reports which
 * channel actually produced the sample, which is how you verify the mapping. */
static bool flex_read(uint8_t res_reg, uint32_t *raw, uint32_t *chnr)
{
    for (uint32_t tries = 0; tries < ADC_POLL_LIMIT; tries++)
    {
        uint32_t word = XMC_VADC_GROUP_GetDetailedResult(vadc_0_group_0_HW, res_reg);
        if (word & (uint32_t)VADC_G_RES_VF_Msk)
        {
            *raw = word & (uint32_t)VADC_G_RES_RESULT_Msk;
            *chnr = (word & (uint32_t)VADC_G_RES_CHNR_Msk) >> VADC_G_RES_CHNR_Pos;
            return true;
        }
    }
    return false;
}

/* ------------------------------------------------------------------------- */
int main(void)
{
    if (cybsp_init() != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    setvbuf(stdout, NULL, _IONBF, 0); /* else printf sits in the buffer */

    flex_adc_init();

    for (;;)
    {
        XMC_VADC_GROUP_ScanTriggerConversion(vadc_0_group_0_HW);

        for (int i = 0; i < NUM_FLEX; i++)
        {
            uint32_t raw, chnr;

            if (!flex_read(flex[i].res_reg, &raw, &chnr))
            {
                printf("%s: timeout (result reg %u never went valid)\n",
                       flex[i].name, (unsigned)flex[i].res_reg);
                continue;
            }

            int deg = flex_angle_x10(raw, flex[i].cal, flex[i].cal_n);

            printf("%s: ch %lu  raw %4lu  angle %3d.%d deg\n",
                   flex[i].name,
                   (unsigned long)chnr,
                   (unsigned long)raw,
                   deg / 10, deg % 10);
        }
        printf("\n");

        for (volatile uint32_t d = 0; d < LOOP_DELAY; d++)
        {
        }
    }
}

/* [] END OF FILE */