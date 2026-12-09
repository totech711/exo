#if defined(APP_GLOVE)

#include "glove_adc.h"
#include "cybsp.h"
#include "cycfg_peripherals.h"
#include "xmc_vadc.h"

#define ADC_POLL_LIMIT 5000U    /* a conversion takes a few microseconds */

/* Same setup as the exo_glove branch, which read all five on the glove. */
void glove_adc_init(void)
{
    XMC_VADC_GLOBAL_StartupCalibration(vadc_0_HW);

    /* Long sample window: the dividers are high impedance, and the default
       sample time does not let the sample capacitor settle. */
    XMC_VADC_GROUP_CLASS_t iclass = {
        .sample_time_std_conv = 31,
        .conversion_mode_standard = XMC_VADC_CONVMODE_12BIT,
        .sampling_phase_emux_channel = 0,
        .conversion_mode_emux = XMC_VADC_CONVMODE_12BIT,
    };
    XMC_VADC_GROUP_InputClassInit(vadc_0_group_0_HW, iclass, XMC_VADC_GROUP_CONV_STD, 0);

    /* Software-triggered scan of the five channels. */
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
        .result_reg_number = 0,
        .use_global_result = false,
        .result_alignment = XMC_VADC_RESULT_ALIGN_RIGHT,
        .broken_wire_detect_channel = XMC_VADC_CHANNEL_BWDCH_VAGND,
        .broken_wire_detect = false,
        .bfl = 0,
        .channel_priority = false,
        .alias_channel = XMC_VADC_CHANNEL_ALIAS_DISABLED,
    };
    /* The valid flag stays set until the result is read. */
    XMC_VADC_RESULT_CONFIG_t res_cfg = {
        .data_reduction_control = 0,
        .post_processing_mode = XMC_VADC_DMM_REDUCTION_MODE,
        .wait_for_read_mode = true,
        .part_of_fifo = false,
        .event_gen_enable = false,
    };
    for (uint8_t f = 0; f < GLOVE_FINGERS; f++) {
        ch_cfg.result_reg_number = f;
        XMC_VADC_GROUP_ChannelInit(vadc_0_group_0_HW, f, &ch_cfg);
        XMC_VADC_GROUP_ResultInit(vadc_0_group_0_HW, f, &res_cfg);
        XMC_VADC_GROUP_ScanAddChannelToSequence(vadc_0_group_0_HW, f);
    }
    XMC_VADC_GROUP_ScanEnableArbitrationSlot(vadc_0_group_0_HW);
}

bool glove_adc_read(uint32_t raw[GLOVE_FINGERS])
{
    XMC_VADC_GROUP_ScanTriggerConversion(vadc_0_group_0_HW);
    for (uint8_t f = 0; f < GLOVE_FINGERS; f++) {
        uint32_t tries = 0;
        uint32_t word;
        do {
            word = XMC_VADC_GROUP_GetDetailedResult(vadc_0_group_0_HW, f);
        } while ((word & (uint32_t)VADC_G_RES_VF_Msk) == 0U && ++tries < ADC_POLL_LIMIT);
        if ((word & (uint32_t)VADC_G_RES_VF_Msk) == 0U ||
            ((word & (uint32_t)VADC_G_RES_CHNR_Msk) >> VADC_G_RES_CHNR_Pos) != f) {
            return false;
        }
        raw[f] = word & (uint32_t)VADC_G_RES_RESULT_Msk;
    }
    return true;
}

#endif
