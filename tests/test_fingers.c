#include <assert.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cycfg_peripherals.h"
#include "xmc_ccu4.h"
#include "modules/fingers.h"
#include "modules/finger_link.h"
#include "modules/arm_clock.h"
#include "library/calibration_terminal.h"

/* Runs the real hand loop (DEMO=fingers) with a simulated clock, servo timers
   and the UART's two-byte receive buffer, fed with finger packets. */

XMC_USIC_CH_t test_xbee_uart, test_uart, test_terminal_uart;
XMC_CCU4_SLICE_t test_slices[5];
XMC_CCU4_MODULE_t test_modules[2];

static uint8_t buffer[2];
static unsigned buffered;
static bool irq_enabled, irq_pending;
static uint32_t now_ms, end_ms;
static jmp_buf finished;
static uint16_t compare[5];
static unsigned shadow_transfers;
static char output[16384];
static size_t output_length;

/* What is sent, chosen by each test: packets at these times. */
static struct { uint32_t ms; finger_packet_t packet; } schedule[64];
static unsigned scheduled, sent;
static uint16_t pulse_at[5][4000];      /* each finger's pulse (us) each millisecond */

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
void XMC_UART_CH_ClearStatusFlag(XMC_USIC_CH_t *uart, uint32_t flags) { assert(uart == &test_xbee_uart); (void)flags; }
uint16_t XMC_UART_CH_GetReceivedData(XMC_USIC_CH_t *uart)
{
    assert(uart == &test_xbee_uart);
    uint8_t byte = buffer[0];
    if (buffered > 0U) { buffer[0] = buffer[1]; --buffered; }
    update_status();
    return byte;
}
static void receive(uint8_t byte)
{
    if (buffered == 2U) { buffer[0] = buffer[1]; --buffered; }
    buffer[buffered++] = byte;
    update_status();
    irq_pending = true;
    run_pending();
}

void XMC_CCU4_SLICE_SetTimerCompareMatch(XMC_CCU4_SLICE_t *slice, uint16_t value)
{
    compare[slice - test_slices] = value;
}
void XMC_CCU4_EnableShadowTransfer(XMC_CCU4_MODULE_t *module, uint32_t mask) { (void)module; (void)mask; shadow_transfers++; }

void calibration_print(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    int n = vsnprintf(&output[output_length], sizeof(output) - output_length, format, args);
    va_end(args);
    assert(n >= 0 && output_length + (size_t)n < sizeof(output));
    output_length += (size_t)n;
}

bool arm_clock_init(void) { return true; }

/* Each read of the clock is 0.25 ms later; packets arrive on time, at 9600 baud. */
static unsigned quarter;
uint32_t arm_clock_ms(void)
{
    if (++quarter == 4U) {
        quarter = 0;
        now_ms++;
        for (unsigned f = 0; f < 5U && now_ms < 4000U; f++) {
            pulse_at[f][now_ms] = (uint16_t)((compare[f] * 4U + 4U) / 9U);
        }
        while (sent < scheduled && schedule[sent].ms <= now_ms) {
            uint8_t bytes[FINGER_PKT_SIZE];
            schedule[sent].packet.seq = (uint8_t)sent;
            size_t len = finger_packet_encode(&schedule[sent++].packet, bytes);
            for (size_t i = 0; i < len; i++) { receive(bytes[i]); }
        }
        if (now_ms >= end_ms) { longjmp(finished, 1); }
    }
    return now_ms;
}

static void run(uint32_t until_ms)
{
    now_ms = quarter = 0;
    end_ms = until_ms;
    sent = 0;
    buffered = 0;
    output_length = 0;
    output[0] = '\0';
    memset(pulse_at, 0, sizeof(pulse_at));
    if (setjmp(finished) == 0) { fingers_run(); }
    scheduled = 0;
}

static void every(uint32_t from, uint32_t to, uint32_t gap, finger_packet_t packet)
{
    for (uint32_t t = from; t < to; t += gap) {
        assert(scheduled < 64U);
        schedule[scheduled].ms = t;
        schedule[scheduled++].packet = packet;
    }
}

int main(void)
{
    /* Pulses: open and closed limits as in the hand's other modes. */
    assert(fingers_pulse_us(0, 0.0f) == 1100U && fingers_pulse_us(0, 1.0f) == 2400U && fingers_pulse_us(0, 0.5f) == 1750U);
    assert(fingers_pulse_us(1, 0.0f) == 2100U && fingers_pulse_us(4, 1.0f) == 600U && fingers_pulse_us(2, 2.0f) == 600U);

    /* Starts open and holds without packets. */
    run(1500);
    assert(pulse_at[0][1000] == 1100U && pulse_at[1][1000] == 2100U && pulse_at[4][1400] == 2100U);
    assert(strstr(output, "All fingers open now.") && strstr(output, "no finger packets: holding. 0 bytes"));

    /* Packets every 50 ms: valid fingers close at the speed limit, the ring
       finger (not valid) holds, then all hold 250 ms after the last packet. */
    finger_packet_t p = { .valid = FINGER_ALL_VALID & ~(1U << 3), .closure = { 1000, 1000, 500, 1000, 250 } };
    every(100, 1600, 50, p);
    run(3000);
    const uint32_t full_ms = 100000U / FINGERS_SPEED_PCT_S;     /* open to closed at the limit */
    assert(pulse_at[1][100] == 2100U);
    assert(pulse_at[1][100 + full_ms / 2U] < 1500U && pulse_at[1][100 + full_ms / 2U] > 1200U);  /* about halfway */
    assert(pulse_at[1][140 + full_ms] == 600U && pulse_at[0][140 + full_ms] == 2400U);
    assert(pulse_at[2][140 + full_ms] == 1350U && pulse_at[4][140 + full_ms] == 1725U);
    assert(pulse_at[3][1500] == 2100U);
    assert(strstr(output, " M50 R-- P25, following, 19 packets/s"));   /* from 100 ms */
    char quiet[80];     /* the packets of the last second: 1500..1550 ms */
    snprintf(quiet, sizeof(quiet), "holding. %u bytes received in the last second, last: ", 11U * FINGER_PKT_SIZE);
    assert(strstr(output, quiet) && strstr(output, "(a finger packet starts A5 5A 46)"));

    /* A new target partway: the finger turns back right away. */
    finger_packet_t open = { .valid = FINGER_ALL_VALID, .closure = { 0 } };
    const uint32_t turn = 100U + 50U * (full_ms / 2U / 50U);    /* about halfway closed */
    every(100, turn, 50, p);
    every(turn, turn + full_ms + 400U, 50, open);
    run(turn + full_ms + 400U);
    assert(pulse_at[1][turn] < 1900U && pulse_at[1][turn] > 800U);
    for (uint32_t t = turn + 21U; t < turn + full_ms; t += 20) { assert(pulse_at[1][t] >= pulse_at[1][t - 20U]); }
    assert(pulse_at[1][turn + full_ms] == 2100U);

    /* Packets stop: the fingers hold where they are, then follow again. */
    finger_packet_t closed = { .valid = FINGER_ALL_VALID, .closure = { 1000, 1000, 1000, 1000, 1000 } };
    every(100, 300, 50, open);
    every(300, 350, 50, closed);
    every(1300, 2500, 50, closed);
    run(2500);
    uint16_t held = pulse_at[1][300 + FINGERS_LINK_HOLD_MS + 60U];
    const float hold_travel = (float)FINGERS_LINK_HOLD_MS * FINGERS_SPEED_PCT_S / 100000.0f;
    if (hold_travel < 0.9f) { assert(abs((int)held - (int)fingers_pulse_us(1, hold_travel)) <= 40); }  /* stopped partway */
    else { assert(held == 600U); }    /* fast enough to close before holding */
    assert(pulse_at[1][1250] == held);
    assert(pulse_at[1][1340 + full_ms] == 600U);
    assert(strstr(output, "no finger packets: holding."));

    /* All fingers commanded, then the ring finger no longer is: it shows -- and stays put. */
    every(100, 1200, 50, open);
    every(1200, 3000, 50, p);
    run(3000);
    assert(strstr(output, " T0 I0 M0 R0 P0, following"));
    assert(strstr(output, " M50 R-- P25, following"));
    assert(pulse_at[3][2900] == 2100U);

    printf("PASS: hand follows finger packets at the speed limit, holds without packets or valid bits, "
           "turns back right away\n");
    return 0;
}
