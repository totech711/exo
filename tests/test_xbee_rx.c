#include <assert.h>
#include <stdio.h>
#include "cycfg_peripherals.h"
#include "modules/xbee.h"

/* Runs the real arm receiver on a model of the UART's two-byte receive buffer:
   each read returns the oldest byte, and the two status bits show what is left. */

XMC_USIC_CH_t test_xbee_uart;
static uint8_t buffer[2];
static unsigned buffered;
static bool irq_enabled, irq_pending;

static void update_status(void)
{
    test_xbee_uart.RBUFSR = (buffered > 0U ? USIC_CH_RBUFSR_RDV0_Msk : 0U) |
                            (buffered > 1U ? USIC_CH_RBUFSR_RDV1_Msk : 0U);
}

static void run_pending(void)
{
    while (irq_enabled && irq_pending) {
        irq_pending = false;
        test_xbee_receive_handler();
    }
}

void NVIC_SetPriority(int irq, unsigned priority) { (void)irq; (void)priority; }
void NVIC_DisableIRQ(int irq) { (void)irq; irq_enabled = false; }
void NVIC_EnableIRQ(int irq) { (void)irq; irq_enabled = true; run_pending(); }

void XMC_UART_CH_ClearStatusFlag(XMC_USIC_CH_t *uart, uint32_t flags)
{
    assert(uart == &test_xbee_uart);
    (void)flags;
}

uint16_t XMC_UART_CH_GetReceivedData(XMC_USIC_CH_t *uart)
{
    assert(uart == &test_xbee_uart);
    uint8_t byte = buffer[0];
    if (buffered > 0U) {
        buffer[0] = buffer[1];
        --buffered;
    }
    update_status();
    return byte;
}

static void receive(uint8_t byte)
{
    if (buffered == 2U) {       /* full: the oldest byte is lost */
        buffer[0] = buffer[1];
        --buffered;
    }
    buffer[buffered++] = byte;
    update_status();
    irq_pending = true;
    run_pending();
}

int main(void)
{
    const track_position_t first = { 106, TRACK_POS_CAM_A | TRACK_POS_CAM_B, 117, 0, 43, 0, 0 };
    const track_position_t second = { 107, TRACK_POS_VALID | TRACK_POS_ROLL | TRACK_POS_PITCH, 120, -30, 60, 450, -125 };
    uint8_t packet[TRACK_PKT_POSITION_SIZE];
    track_position_t got;
    xbee_report_t report;

    /* The camera board is already sending while the arm starts up. */
    receive(0x2B);
    receive(0x00);
    receive(0x68);
    xbee_rx_init();
    assert(buffered == 0U);
    xbee_get_report(&report);

    /* Each packet is ready as soon as its last byte arrives, not when the next
       packet starts. */
    const track_position_t *const sent[] = { &first, &second };
    for (unsigned n = 0; n < 2U; n++) {
        size_t size = track_packet_encode(sent[n], packet);
        for (size_t i = 0; i < size; i++) {
            assert(!xbee_get_position(&got));
            receive(packet[i]);
        }
        xbee_get_report(&report);
        assert(report.bytes == size);
        assert(report.count == XBEE_LAST_BYTES);
        assert(report.last[XBEE_LAST_BYTES - 1U] == packet[size - 1U]);
        assert(xbee_get_position(&got));
        assert(got.seq == sent[n]->seq && got.flags == sent[n]->flags);
        assert(got.x_mm == sent[n]->x_mm && got.y_mm == sent[n]->y_mm && got.z_mm == sent[n]->z_mm);
        assert(got.roll_ddeg == sent[n]->roll_ddeg && got.pitch_ddeg == sent[n]->pitch_ddeg);
        assert(!xbee_get_position(&got));
    }

    /* Glove packets broadcast between the camera board's: each parser takes its
       own and skips the other's bytes, and the report counts glove packets. */
    finger_packet_t glove = { .seq = 9, .valid = FINGER_ALL_VALID | FINGER_PKT_ROLL | FINGER_PKT_PITCH,
                              .closure = { 0, 250, 500, 750, 1000 }, .roll_ddeg = -305, .pitch_ddeg = 412 };
    finger_packet_t got_glove;
    uint8_t glove_bytes[FINGER_PKT_SIZE];
    assert(!xbee_get_glove(&got_glove));
    for (unsigned round = 0; round < 3U; round++) {
        glove.seq = (uint8_t)(9U + round);
        const size_t glove_size = finger_packet_encode(&glove, glove_bytes);
        assert(glove_size == FINGER_PKT_SIZE);
        for (size_t i = 0; i < glove_size; i++) { receive(glove_bytes[i]); }
        const size_t size = track_packet_encode(&second, packet);
        for (size_t i = 0; i < size; i++) { receive(packet[i]); }
    }
    xbee_get_report(&report);
    assert(report.glove_packets == 3U && report.bytes == 3U * (FINGER_PKT_SIZE + TRACK_PKT_POSITION_SIZE));
    assert(xbee_get_glove(&got_glove) && !xbee_get_glove(&got_glove) && got_glove.seq == 11U);
    assert(got_glove.valid == glove.valid && got_glove.roll_ddeg == -305 && got_glove.pitch_ddeg == 412);
    assert(got_glove.closure[3] == 750U);
    assert(xbee_get_position(&got) && got.seq == second.seq && got.x_mm == second.x_mm && !xbee_get_position(&got));
    xbee_get_report(&report);
    assert(report.glove_packets == 0U && report.bytes == 0U);

    /* Bytes held back while the main loop copies data are all read afterwards. */
    NVIC_DisableIRQ(XBEE_UART_RECEIVE_EVENT_IRQN);
    receive(0x11);
    receive(0x22);
    NVIC_EnableIRQ(XBEE_UART_RECEIVE_EVENT_IRQN);
    xbee_get_report(&report);
    assert(buffered == 0U && report.bytes == 2U && report.last[1] == 0x22);
    xbee_get_report(&report);
    assert(report.bytes == 0U && report.count == 0U);

    printf("PASS: arm receiver empties its buffer, so packets complete on their last byte; glove and camera "
           "packets on one link\n");
    return 0;
}
