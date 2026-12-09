/* Host stand-in for the device header (test_fsr.c). */
#ifndef TEST_FSR_CYBSP_H
#define TEST_FSR_CYBSP_H

/* What modules/fsr.c uses from cybsp.h and the headers it brings in (the user
   LEDs and button 1, the debug UART, ADC group 0's input class, the NVIC and
   XMC_Delay), for test_fsr.c. */
#include <stdint.h>
#include "xmc_vadc.h"

#define CYBSP_USER_LED1_PORT 5
#define CYBSP_USER_LED1_PIN  9U
#define CYBSP_USER_LED2_PORT 5
#define CYBSP_USER_LED2_PIN  8U
#define CYBSP_USER_BTN_PORT  15
#define CYBSP_USER_BTN_PIN   13U
#define CYBSP_DEBUG_UART_HW  0

#define VADC_G0_ICLASS_0 0U
#define CCU40_0_IRQn 44

extern const XMC_VADC_GROUP_CLASS_t vadc_0_0_iclass_0;

void XMC_GPIO_SetOutputHigh(int port, uint8_t pin);
void XMC_GPIO_SetOutputLow(int port, uint8_t pin);
uint32_t XMC_GPIO_GetInput(int port, uint8_t pin);
void XMC_UART_CH_Transmit(int channel, uint16_t data);
void NVIC_SetPriority(int irq, unsigned priority);
void NVIC_EnableIRQ(int irq);
void XMC_Delay(uint32_t milliseconds);

#endif
