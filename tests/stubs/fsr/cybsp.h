#ifndef TEST_FSR_CYBSP_H
#define TEST_FSR_CYBSP_H

/* What modules/fsr.c uses from cybsp.h (the user LEDs, the ADC group 0
   interrupt and the NVIC), for test_fsr.c. */
#include <stdint.h>

#define CYBSP_USER_LED1_PORT 5
#define CYBSP_USER_LED1_PIN  9U
#define CYBSP_USER_LED2_PORT 5
#define CYBSP_USER_LED2_PIN  8U

#define VADC_G0_SR0_IRQN 18
#define VADC_G0_LOWER_BOUND_VALUE 0U
#define VADC_G0_UPPER_BOUND_VALUE 400U  /* design.modus's boundary, replaced by FSR_CONTACT_COUNTS */
#define VADC_G0_SR0_INTERRUPT_HANDLER test_vadc_g0_sr0_handler

void test_vadc_g0_sr0_handler(void);
void XMC_GPIO_SetOutputHigh(int port, uint8_t pin);
void XMC_GPIO_SetOutputLow(int port, uint8_t pin);
void NVIC_SetPriority(int irq, unsigned priority);
void NVIC_EnableIRQ(int irq);

#endif
