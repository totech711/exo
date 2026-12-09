#ifndef TEST_FSR_XMC_VADC_H
#define TEST_FSR_XMC_VADC_H

/* The VADC calls modules/fsr.c makes, served by test_fsr.c. */
#include <stdint.h>

typedef struct { int unused; } VADC_G_TypeDef;
extern VADC_G_TypeDef test_vadc_g0;
#define VADC_G0 (&test_vadc_g0)

typedef struct {
    uint32_t sample_time_std_conv;
    uint32_t conversion_mode_standard;
    uint32_t sampling_phase_emux_channel;
    uint32_t conversion_mode_emux;
} XMC_VADC_GROUP_CLASS_t;
typedef enum { XMC_VADC_GROUP_CONV_STD = 0, XMC_VADC_GROUP_CONV_EMUX } XMC_VADC_GROUP_CONV_t;

void XMC_VADC_GROUP_InputClassInit(VADC_G_TypeDef *group, const XMC_VADC_GROUP_CLASS_t config,
                                   const XMC_VADC_GROUP_CONV_t conv_type, const uint32_t set_num);
void XMC_VADC_GROUP_ScanTriggerConversion(VADC_G_TypeDef *group);
uint16_t XMC_VADC_GROUP_GetResult(VADC_G_TypeDef *group, const uint32_t res_reg);

#endif
