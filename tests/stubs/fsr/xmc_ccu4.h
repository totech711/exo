#ifndef TEST_FSR_XMC_CCU4_H
#define TEST_FSR_XMC_CCU4_H

/* The CCU4 calls modules/fsr.c makes for its 1 ms timer, recorded by test_fsr.c. */
#include <stdint.h>

typedef struct { int unused; } XMC_CCU4_MODULE_t;
typedef struct { int unused; } XMC_CCU4_SLICE_t;
extern XMC_CCU4_MODULE_t test_ccu40;
extern XMC_CCU4_SLICE_t test_ccu40_cc40;
#define CCU40 (&test_ccu40)
#define CCU40_CC40 (&test_ccu40_cc40)

typedef enum { XMC_CCU4_SLICE_TIMER_COUNT_MODE_EA = 0, XMC_CCU4_SLICE_TIMER_COUNT_MODE_CA } XMC_CCU4_SLICE_TIMER_COUNT_MODE_t;
typedef enum { XMC_CCU4_SLICE_TIMER_REPEAT_MODE_REPEAT = 0, XMC_CCU4_SLICE_TIMER_REPEAT_MODE_SINGLE } XMC_CCU4_SLICE_TIMER_REPEAT_MODE_t;
typedef enum {
    XMC_CCU4_SLICE_PRESCALER_1 = 0, XMC_CCU4_SLICE_PRESCALER_2, XMC_CCU4_SLICE_PRESCALER_4,
    XMC_CCU4_SLICE_PRESCALER_8, XMC_CCU4_SLICE_PRESCALER_16, XMC_CCU4_SLICE_PRESCALER_32,
    XMC_CCU4_SLICE_PRESCALER_64
} XMC_CCU4_SLICE_PRESCALER_t;
typedef enum { XMC_CCU4_SLICE_MCMS_ACTION_TRANSFER_PR_CR = 0 } XMC_CCU4_SLICE_MCMS_ACTION_t;
typedef enum { XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH = 0, XMC_CCU4_SLICE_IRQ_ID_ONE_MATCH } XMC_CCU4_SLICE_IRQ_ID_t;
typedef enum { XMC_CCU4_SLICE_SR_ID_0 = 0, XMC_CCU4_SLICE_SR_ID_1 } XMC_CCU4_SLICE_SR_ID_t;
#define XMC_CCU4_SHADOW_TRANSFER_SLICE_0 0x1U
#define XMC_CCU4_SHADOW_TRANSFER_PRESCALER_SLICE_0 0x4U

typedef struct {
    uint32_t timer_mode;
    uint32_t monoshot;
    uint32_t prescaler_initval;
} XMC_CCU4_SLICE_COMPARE_CONFIG_t;

void XMC_CCU4_Init(XMC_CCU4_MODULE_t *module, XMC_CCU4_SLICE_MCMS_ACTION_t action);
void XMC_CCU4_StartPrescaler(XMC_CCU4_MODULE_t *module);
void XMC_CCU4_SLICE_CompareInit(XMC_CCU4_SLICE_t *slice, const XMC_CCU4_SLICE_COMPARE_CONFIG_t *config);
void XMC_CCU4_SLICE_SetTimerPeriodMatch(XMC_CCU4_SLICE_t *slice, uint16_t period);
void XMC_CCU4_SLICE_SetTimerCompareMatch(XMC_CCU4_SLICE_t *slice, uint16_t compare);
void XMC_CCU4_EnableShadowTransfer(XMC_CCU4_MODULE_t *module, uint32_t mask);
void XMC_CCU4_SLICE_EnableEvent(XMC_CCU4_SLICE_t *slice, XMC_CCU4_SLICE_IRQ_ID_t event);
void XMC_CCU4_SLICE_SetInterruptNode(XMC_CCU4_SLICE_t *slice, XMC_CCU4_SLICE_IRQ_ID_t event, XMC_CCU4_SLICE_SR_ID_t sr);
void XMC_CCU4_SLICE_ClearEvent(XMC_CCU4_SLICE_t *slice, XMC_CCU4_SLICE_IRQ_ID_t event);
void XMC_CCU4_EnableClock(XMC_CCU4_MODULE_t *module, uint8_t slice_number);
void XMC_CCU4_SLICE_StartTimer(XMC_CCU4_SLICE_t *slice);

#endif
