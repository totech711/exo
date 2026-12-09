#if defined(APP_HAND_CALIBRATION)

#include "hand_calibration.h"
#include "../library/calibration_terminal.h"
#include "xmc_ccu4.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifndef HAND_CAL_FINGER
#define HAND_CAL_FINGER 2
#endif
#if HAND_CAL_FINGER < 1 || HAND_CAL_FINGER > 5
#error "HAND_CAL_FINGER must be 1..5."
#endif

static bool parse_command(const char *text, unsigned values[2], unsigned *count)
{
    *count = 0U;
    for (;;) {
        while (*text == ' ' || *text == '\t') { ++text; }
        if (*text == '\0') { return *count != 0U; }
        if (*count == 2U || *text < '0' || *text > '9') { return false; }
        unsigned value = 0U;
        do {
            value = value * 10U + (unsigned)(*text++ - '0');
            if (value > 65535U) { return false; }
        } while (*text >= '0' && *text <= '9');
        if (*text != '\0' && *text != ' ' && *text != '\t') { return false; }
        values[(*count)++] = value;
    }
}

static void print_help(unsigned finger)
{
    calibration_print("Hand calibration: pulse widths in integer microseconds (1500 = 1.5 ms)\n");
    calibration_print("Enter: finger pulse_us, or pulse_us for selected finger %u; ? for help\n", finger);
    calibration_print("1 thumb P3.13: 1100..2400; 2 index P3.12; 3 middle P3.11; 4 ring P3.10; 5 pinky P3.9\n");
    calibration_print("Fingers 2..5: 600..2100. Commands hold position; other fingers keep their current PWM.\n");
    calibration_print("READY,hand-cal\n");
}

void hand_calibration_run(void)
{
    XMC_CCU4_SLICE_t *const timers[] = {
        CCU42_CC41, CCU42_CC42, CCU42_CC43, CCU41_CC40, CCU41_CC41
    };
    const uint32_t masks[] = {
        XMC_CCU4_SHADOW_TRANSFER_SLICE_1, XMC_CCU4_SHADOW_TRANSFER_SLICE_2,
        XMC_CCU4_SHADOW_TRANSFER_SLICE_3, XMC_CCU4_SHADOW_TRANSFER_SLICE_0,
        XMC_CCU4_SHADOW_TRANSFER_SLICE_1
    };
    unsigned selected = HAND_CAL_FINGER;
    print_help(selected);
    char line[48];
    for (;;) {
        calibration_print("> ");
        if (!calibration_read_line(line, sizeof(line))) {
            calibration_print("rejected: invalid or too long command\n");
            continue;
        }
        if (strcmp(line, "?") == 0) { print_help(selected); continue; }
        unsigned values[2], count;
        if (!parse_command(line, values, &count)) {
            calibration_print("usage: finger pulse_us OR pulse_us (integers only)\n");
            continue;
        }
        unsigned finger = count == 2U ? values[0] : selected;
        unsigned pulse = count == 2U ? values[1] : values[0];
        if (finger < 1U || finger > 5U) {
            calibration_print("rejected: finger must be 1..5\n");
            continue;
        }
        unsigned minimum = finger == 1U ? 1100U : 600U;
        unsigned maximum = finger == 1U ? 2400U : 2100U;
        if (pulse < minimum || pulse > maximum) {
            calibration_print("rejected: finger %u allows %u..%u us\n", finger, minimum, maximum);
            continue;
        }
        uint16_t compare = (uint16_t)((pulse * 9U + 2U) / 4U);
        XMC_CCU4_SLICE_SetTimerCompareMatch(timers[finger - 1U], compare);
        XMC_CCU4_EnableShadowTransfer(finger <= 3U ? CCU42 : CCU41, masks[finger - 1U]);
        selected = finger;
        calibration_print("SET,finger=%u,pulse_us=%u,compare=%u\n", finger, pulse, (unsigned)compare);
    }
}

#endif
