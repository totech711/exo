#include "fingers.h"
#include <math.h>
#include <string.h>

static const uint16_t open_us[FINGERS_COUNT] = { 1100U, 2100U, 2100U, 2100U, 2100U };
static const uint16_t closed_us[FINGERS_COUNT] = { 2400U, 600U, 600U, 600U, 600U };

void fingers_init(fingers_state_t *state)
{
    memset(state, 0, sizeof(*state));
}

void fingers_receive(fingers_state_t *state, const finger_packet_t *packet, uint32_t now_ms)
{
    for (unsigned f = 0; f < FINGERS_COUNT; f++) {
        if ((packet->valid & (1U << f)) == 0U) { continue; }
        state->target[f] = (float)packet->closure[f] / (float)FINGER_CLOSED;
        state->has_target[f] = true;
    }
    state->commanded = packet->valid & FINGER_ALL_VALID;
    state->any_packet = true;
    state->last_packet_ms = now_ms;
}

bool fingers_step(fingers_state_t *state, uint32_t now_ms, uint32_t elapsed_ms)
{
    if (!state->any_packet || now_ms - state->last_packet_ms > FINGERS_LINK_HOLD_MS) { return false; }
    const float most = (float)FINGERS_SPEED_PCT_S / 100.0f * (float)elapsed_ms / 1000.0f;
    for (unsigned f = 0; f < FINGERS_COUNT; f++) {
        if (!state->has_target[f]) { continue; }
        float change = state->target[f] - state->closure[f];
        state->closure[f] += fminf(fmaxf(change, -most), most);
    }
    return true;
}

uint16_t fingers_pulse_us(unsigned finger, float closure)
{
    closure = fminf(fmaxf(closure, 0.0f), 1.0f);
    return (uint16_t)lroundf((float)open_us[finger] + closure * ((float)closed_us[finger] - (float)open_us[finger]));
}

#if defined(APP_FINGERS)

#include "arm_clock.h"
#include "finger_link.h"
#include "cy_utils.h"
#include "xmc_ccu4.h"
#include "../library/calibration_terminal.h"

#define STATUS_PERIOD_MS 1000U

static const char finger_letter[FINGERS_COUNT] = { 'T', 'I', 'M', 'R', 'P' };

/* Same timers as the hand's other modes; 2.25 timer counts per microsecond. */
static void set_pulses(const fingers_state_t *state)
{
    XMC_CCU4_SLICE_t *const timers[FINGERS_COUNT] = {
        CCU42_CC41, CCU42_CC42, CCU42_CC43, CCU41_CC40, CCU41_CC41
    };
    for (unsigned f = 0; f < FINGERS_COUNT; f++) {
        uint32_t pulse = fingers_pulse_us(f, state->closure[f]);
        XMC_CCU4_SLICE_SetTimerCompareMatch(timers[f], (uint16_t)((pulse * 9U + 2U) / 4U));
    }
    XMC_CCU4_EnableShadowTransfer(CCU42, XMC_CCU4_SHADOW_TRANSFER_SLICE_1 |
                                         XMC_CCU4_SHADOW_TRANSFER_SLICE_2 |
                                         XMC_CCU4_SHADOW_TRANSFER_SLICE_3);
    XMC_CCU4_EnableShadowTransfer(CCU41, XMC_CCU4_SHADOW_TRANSFER_SLICE_0 |
                                         XMC_CCU4_SHADOW_TRANSFER_SLICE_1);
}

static void print_status(const fingers_state_t *state, bool moving, uint32_t now)
{
    finger_link_report_t report;
    finger_link_get_report(&report);
    if (!state->any_packet || now - state->last_packet_ms > FINGERS_LINK_HOLD_MS) {
        calibration_print("no finger packets: holding. %lu bytes received in the last second",
                          (unsigned long)report.bytes);
        if (report.count > 0U) {
            calibration_print(", last:");
            for (unsigned i = 0; i < report.count; i++) calibration_print(" %02X", report.last[i]);
        }
        calibration_print(report.bytes > 0U ? " (a finger packet starts A5 5A 46)\n" : "\n");
        return;
    }
    calibration_print("fingers closed %%");
    for (unsigned f = 0; f < FINGERS_COUNT; f++) {
        /* -- : the glove does not command this finger (not calibrated there). */
        if (state->commanded & (1U << f)) calibration_print(" %c%ld", finger_letter[f], lroundf(100.0f * state->closure[f]));
        else calibration_print(" %c--", finger_letter[f]);
    }
    calibration_print(", %s, %lu packets/s\n", moving ? "following" : "holding", (unsigned long)report.packets);
}

void fingers_run(void)
{
    if (!arm_clock_init()) { CY_ASSERT(0); }
    finger_link_init();

    fingers_state_t state;
    fingers_init(&state);
    set_pulses(&state);
    calibration_print("\nHand follows the glove: finger packets over XBee (RX P5.1). All fingers open now.\n");
    calibration_print("Fingers move at most %u%% of their travel per second and hold %u ms after the last packet.\n",
                      (unsigned)FINGERS_SPEED_PCT_S, (unsigned)FINGERS_LINK_HOLD_MS);
    calibration_print("Calibrate and follow from the glove board's terminal (c, then Enter).\n\n");

    uint32_t last = arm_clock_ms();
    uint32_t next_status = last + STATUS_PERIOD_MS;
    bool moving = false;
    for (;;) {
        finger_packet_t packet;
        uint32_t now = arm_clock_ms();
        if (finger_link_get(&packet)) { fingers_receive(&state, &packet, now); }
        if (now - last >= FINGERS_STEP_MS) {
            moving = fingers_step(&state, now, now - last);
            last = now;
            set_pulses(&state);
        }
        if ((int32_t)(now - next_status) >= 0) {
            next_status = now + STATUS_PERIOD_MS;
            print_status(&state, moving, now);
        }
    }
}

#endif
