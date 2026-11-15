#ifndef TEST_XMC_UART_H
#define TEST_XMC_UART_H

#include <stdbool.h>
#include <stdint.h>

typedef struct { uint32_t TBCTR; } XMC_USIC_CH_t;
extern XMC_USIC_CH_t test_uart;
#define XMC_UART1_CH0 (&test_uart)
#define USIC_CH_TBCTR_SIZE_Msk 1U

bool XMC_USIC_CH_TXFIFO_IsFull(XMC_USIC_CH_t *uart);
void XMC_UART_CH_Transmit(XMC_USIC_CH_t *uart, uint16_t data);
void XMC_Delay(uint32_t milliseconds);

#endif
