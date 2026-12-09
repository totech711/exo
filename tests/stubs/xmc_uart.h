#ifndef TEST_XMC_UART_H
#define TEST_XMC_UART_H

#include <stdbool.h>
#include <stdint.h>

typedef struct { uint32_t TBCTR; uint32_t RBCTR; uint32_t RBUFSR; } XMC_USIC_CH_t;
extern XMC_USIC_CH_t test_uart;
extern XMC_USIC_CH_t test_terminal_uart;
#define XMC_UART1_CH0 (&test_uart)
#define CYBSP_DEBUG_UART_HW (&test_terminal_uart)
#define USIC_CH_TBCTR_SIZE_Msk 1U
#define USIC_CH_RBCTR_SIZE_Msk 1U
#define XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION 1U
#define XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION 2U

uint32_t XMC_UART_CH_GetStatusFlag(XMC_USIC_CH_t *uart);
void XMC_UART_CH_ClearStatusFlag(XMC_USIC_CH_t *uart, uint32_t flags);
uint16_t XMC_UART_CH_GetReceivedData(XMC_USIC_CH_t *uart);

bool XMC_USIC_CH_TXFIFO_IsFull(XMC_USIC_CH_t *uart);
bool XMC_USIC_CH_RXFIFO_IsEmpty(XMC_USIC_CH_t *uart);
void XMC_UART_CH_Transmit(XMC_USIC_CH_t *uart, uint16_t data);
void XMC_Delay(uint32_t milliseconds);

#endif
