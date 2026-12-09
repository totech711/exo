#if defined(APP_GLOVE)

#include "cybsp.h"
#include "cycfg_peripherals.h"
#include "xmc_uart.h"
#include "xbee.h"

// current packet being sent
static uint8_t tx_pkt[XBEE_TX_MAX];
static volatile size_t tx_len = 0;

// the next byte of tx_pkt to send
static volatile size_t tx_next = 0;

// currently sending a packet -> cleared when last byte is sent
static volatile bool tx_busy = false;

void xbee_tx_init(void)
{
    NVIC_SetPriority(XBEE_UART_TRANSMIT_BUFFER_EVENT_IRQN, 10U);
    NVIC_EnableIRQ(XBEE_UART_TRANSMIT_BUFFER_EVENT_IRQN);
}

bool xbee_send(const uint8_t *data, size_t len)
{
    // if the previous packet is still being sent, don't send anything
    if (tx_busy || len == 0U || len > XBEE_TX_MAX) { return false; }

    for (size_t i = 0; i < len; i++) { tx_pkt[i] = data[i]; }
    tx_len = len;

    // Send the first byte -> transmit buffer interrupt sends the rest
    tx_busy = true;
    tx_next = 1;
    XMC_UART_CH_Transmit(XBEE_UART_HW, tx_pkt[0]);
    return true;
}

// Runs each time the UART moves a byte out of its transmit buffer (buffer is free again)
void XBEE_UART_TRANSMIT_BUFFER_EVENT_HANDLER(void)
{
    XMC_UART_CH_ClearStatusFlag(XBEE_UART_HW, XMC_UART_CH_STATUS_FLAG_TRANSMIT_BUFFER_INDICATION);

    if (tx_next < tx_len) {
        XMC_UART_CH_Transmit(XBEE_UART_HW, tx_pkt[tx_next++]);
    } else {
        tx_busy = false;
    }
}

#endif
