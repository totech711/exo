#ifndef TEST_XMC_VADC_H
#define TEST_XMC_VADC_H
#include <stdint.h>
typedef struct { unsigned unused; } XMC_VADC_GROUP_t;
extern XMC_VADC_GROUP_t test_adc;
#define VADC_G0 (&test_adc)
#define VADC_G_RES_VF_Msk 0x80000000U
#define VADC_G_RES_RESULT_Msk 0xffffU
#define VADC_G_RES_CHNR_Msk 0x1f00000U
#define VADC_G_RES_CHNR_Pos 20U
uint32_t XMC_VADC_GROUP_GetDetailedResult(XMC_VADC_GROUP_t *group, uint32_t reg);
void XMC_VADC_GROUP_ScanTriggerConversion(XMC_VADC_GROUP_t *group);
#endif
