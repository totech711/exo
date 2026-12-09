#if defined(APP_TRACK)

#include "xbee.h"
#include "cybsp.h"
#include "cycfg_peripherals.h"
#include "xmc_uart.h"

// (FLAG_RECEIVE_INDICATION: 1 if byte received normally)
// (FLAG_ALTERNATIVE_RECEIVE_INDICATION: 1 if byte received with parity issue)
static const uint32_t RX_FLAGS = XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
                                 XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION;

// State owned by the receive interrupt
static track_parser_t rx_parser;
static track_position_t rx_position;     // newest valid packet
static volatile bool rx_new = false;     // a new unread valid packet is waiting
static finger_parser_t glove_parser;
static finger_packet_t glove_packet;     // newest valid glove packet
static volatile bool glove_new = false;
static xbee_report_t rx_report;          // raw bytes, for checking the link

void xbee_rx_init(void)
{
    track_parser_reset(&rx_parser);
    finger_parser_reset(&glove_parser);
    NVIC_SetPriority(XBEE_UART_RECEIVE_EVENT_IRQN, 10U);
    NVIC_EnableIRQ(XBEE_UART_RECEIVE_EVENT_IRQN);
}

static void handle_byte(uint8_t byte)
{
    rx_report.bytes++;
    if (rx_report.count < XBEE_LAST_BYTES) {
        rx_report.last[rx_report.count++] = byte;
    } else {
        for (unsigned i = 1; i < XBEE_LAST_BYTES; i++) { rx_report.last[i - 1U] = rx_report.last[i]; }
        rx_report.last[XBEE_LAST_BYTES - 1U] = byte;
    }

    if (track_parser_feed(&rx_parser, byte, &rx_position)) { rx_new = true; }
    if (finger_parser_feed(&glove_parser, byte, &glove_packet)) {
        glove_new = true;
        rx_report.glove_packets++;
    }
}

// Runs when the UART receives data. The UART holds up to two bytes and returns
// the oldest first, so read until it is empty. Reading only one byte per
// interrupt stays a byte behind if one was already waiting (for example, from
// startup), and each packet then completes only when the next one begins.
void XBEE_UART_RECEIVE_EVENT_HANDLER(void)
{
    XMC_UART_CH_ClearStatusFlag(XBEE_UART_HW, RX_FLAGS);
    while ((XBEE_UART_HW->RBUFSR & (USIC_CH_RBUFSR_RDV0_Msk | USIC_CH_RBUFSR_RDV1_Msk)) != 0U) {
        handle_byte((uint8_t)XMC_UART_CH_GetReceivedData(XBEE_UART_HW));
    }
}

bool xbee_get_position(track_position_t *position)
{
    if (!rx_new) { return false; }

    // Block the receive interrupt so the packet is not overwritten mid-copy
    NVIC_DisableIRQ(XBEE_UART_RECEIVE_EVENT_IRQN);
    *position = rx_position;
    rx_new = false;
    NVIC_EnableIRQ(XBEE_UART_RECEIVE_EVENT_IRQN);
    return true;
}

bool xbee_get_glove(finger_packet_t *packet)
{
    if (!glove_new) { return false; }
    NVIC_DisableIRQ(XBEE_UART_RECEIVE_EVENT_IRQN);
    *packet = glove_packet;
    glove_new = false;
    NVIC_EnableIRQ(XBEE_UART_RECEIVE_EVENT_IRQN);
    return true;
}

void xbee_get_report(xbee_report_t *report)
{
    NVIC_DisableIRQ(XBEE_UART_RECEIVE_EVENT_IRQN);
    *report = rx_report;
    rx_report = (xbee_report_t){ 0 };
    NVIC_EnableIRQ(XBEE_UART_RECEIVE_EVENT_IRQN);
}

#endif
