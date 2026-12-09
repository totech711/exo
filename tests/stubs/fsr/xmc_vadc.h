#ifndef TEST_FSR_XMC_VADC_H
#define TEST_FSR_XMC_VADC_H

/* The VADC calls modules/fsr.c makes, recorded by test_fsr.c. */
#include <stdint.h>

typedef struct { int unused; } VADC_G_TypeDef;
typedef struct { int unused; } VADC_GLOBAL_TypeDef;
extern VADC_G_TypeDef test_vadc_g0;
extern VADC_GLOBAL_TypeDef test_vadc;
#define VADC_G0 (&test_vadc_g0)
#define VADC (&test_vadc)

typedef enum { XMC_VADC_SR_GROUP_SR0 = 0, XMC_VADC_SR_GROUP_SR1 } XMC_VADC_SR_t;
typedef enum {
    XMC_VADC_CHANNEL_EVGEN_NEVER = 0,
    XMC_VADC_CHANNEL_EVGEN_INBOUND = 1,
    XMC_VADC_CHANNEL_EVGEN_COMPHIGH = 1,
    XMC_VADC_CHANNEL_EVGEN_OUTBOUND = 2,
    XMC_VADC_CHANNEL_EVGEN_COMPLOW = 2,
    XMC_VADC_CHANNEL_EVGEN_ALWAYS = 3
} XMC_VADC_CHANNEL_EVGEN_t;

typedef enum {
    XMC_VADC_CHANNEL_BOUNDARY_GROUP_BOUND0 = 0,
    XMC_VADC_CHANNEL_BOUNDARY_GROUP_BOUND1,
    XMC_VADC_CHANNEL_BOUNDARY_GLOBAL_BOUND0,
    XMC_VADC_CHANNEL_BOUNDARY_GLOBAL_BOUND1
} XMC_VADC_CHANNEL_BOUNDARY_t;
typedef enum { XMC_VADC_BOUNDARY_SELECT_LOWER_BOUND = 0U, XMC_VADC_BOUNDARY_SELECT_UPPER_BOUND = 2U } XMC_VADC_BOUNDARY_SELECT_t;

void XMC_VADC_GLOBAL_SetBoundaries(VADC_GLOBAL_TypeDef *global, uint32_t boundary0, uint32_t boundary1);
void XMC_VADC_GROUP_SetBoundaries(VADC_G_TypeDef *group, uint32_t boundary0, uint32_t boundary1);
void XMC_VADC_GROUP_ChannelSetBoundarySelection(VADC_G_TypeDef *group, uint32_t ch,
                                                XMC_VADC_BOUNDARY_SELECT_t which,
                                                XMC_VADC_CHANNEL_BOUNDARY_t selection);
void XMC_VADC_GROUP_ChannelSetEventInterruptNode(VADC_G_TypeDef *group, uint32_t ch, XMC_VADC_SR_t sr);
void XMC_VADC_GROUP_ScanTriggerConversion(VADC_G_TypeDef *group);
uint32_t XMC_VADC_GROUP_ChannelGetAssertedEvents(VADC_G_TypeDef *group);
void XMC_VADC_GROUP_ChannelTriggerEventGenCriteria(VADC_G_TypeDef *group, uint32_t ch,
                                                   XMC_VADC_CHANNEL_EVGEN_t criteria);
void XMC_VADC_GROUP_ChannelClearEvent(VADC_G_TypeDef *group, uint32_t ch);

#endif
