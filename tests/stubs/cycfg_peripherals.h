#ifndef TEST_CYCFG_PERIPHERALS_H
#define TEST_CYCFG_PERIPHERALS_H

#include "xmc_uart.h"

#define XBEE_UART_HW (&test_xbee_uart)
#define XBEE_UART_RECEIVE_EVENT_HANDLER test_xbee_receive_handler
#define XBEE_UART_RECEIVE_EVENT_IRQN 1
#define USIC_CH_RBUFSR_RDV0_Msk 0x2000U
#define USIC_CH_RBUFSR_RDV1_Msk 0x4000U

/* The glove board's terminal (debug UART) receive interrupt */
#define CYBSP_DEBUG_UART_RECEIVE_EVENT_HANDLER test_terminal_receive_handler
#define CYBSP_DEBUG_UART_RECEIVE_EVENT_IRQN 2

extern XMC_USIC_CH_t test_xbee_uart;
void test_xbee_receive_handler(void);
void test_terminal_receive_handler(void);
void NVIC_SetPriority(int irq, unsigned priority);
void NVIC_EnableIRQ(int irq);
void NVIC_DisableIRQ(int irq);

#endif
