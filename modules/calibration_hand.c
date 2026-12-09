#if defined(APP_CALIBRATION_HAND)

#include "calibration_hand.h"
#include "../library/calibration_terminal.h"
#include "xmc_ccu4.h"
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#ifndef HAND_CAL_FINGER
#define HAND_CAL_FINGER 2
#endif
#ifndef HAND_CAL_STEP_US
#define HAND_CAL_STEP_US 50
#endif
#ifndef HAND_CAL_BOTH_DIRECTIONS
#define HAND_CAL_BOTH_DIRECTIONS 1
#endif
#if HAND_CAL_FINGER < 1 || HAND_CAL_FINGER > 5
#error "HAND_CAL_FINGER must be 1..5."
#endif
#if HAND_CAL_STEP_US < 1 || HAND_CAL_STEP_US > 100
#error "HAND_CAL_STEP_US must be 1..100."
#endif
#if HAND_CAL_BOTH_DIRECTIONS != 0 && HAND_CAL_BOTH_DIRECTIONS != 1
#error "HAND_CAL_BOTH_DIRECTIONS must be 0 or 1."
#endif

void calibration_hand_run(void)
{
    enum { MOVE, MATCH, SAVE, FINISHED } state = MOVE;
    XMC_CCU4_SLICE_t *const timers[] = {
        CCU42_CC41, CCU42_CC42, CCU42_CC43, CCU41_CC40, CCU41_CC41
    };
    const uint32_t masks[] = {
        XMC_CCU4_SHADOW_TRANSFER_SLICE_1, XMC_CCU4_SHADOW_TRANSFER_SLICE_2,
        XMC_CCU4_SHADOW_TRANSFER_SLICE_3, XMC_CCU4_SHADOW_TRANSFER_SLICE_0,
        XMC_CCU4_SHADOW_TRANSFER_SLICE_1
    };
    const unsigned span = HAND_CAL_FINGER == 1 ? 1300U : 1500U;
    const unsigned count = (span + HAND_CAL_STEP_US - 1U) / HAND_CAL_STEP_US + 1U;
    const unsigned total = count * (HAND_CAL_BOTH_DIRECTIONS ? 2U : 1U);
    unsigned point = 0U, pulse = 0U;
    const char *direction = "closing";
    char line[48];
    calibration_print("Human calibration: use scripts/calibrate-hand.py to record both boards.\n");
    for (;;) {
        if (!calibration_read_line_allow_empty(line, sizeof(line))) {
            calibration_print("rejected: invalid or too long command\n");
            continue;
        }
        if (strcmp(line, "?") == 0) {
            calibration_print("READY,human-cal,finger=%u,step_us=%u,points=%u\n",
                              (unsigned)HAND_CAL_FINGER, (unsigned)HAND_CAL_STEP_US, total);
        } else if (strcmp(line, "begin") == 0) {
            state = MOVE;
            point = 0U;
            calibration_print("BEGIN,human-cal\n");
        } else if (line[0] == '\0' && state == MOVE) {
            unsigned index = point < count ? point : total - 1U - point;
            unsigned offset = index * HAND_CAL_STEP_US;
            if (offset > span) { offset = span; }
            pulse = HAND_CAL_FINGER == 1 ? 1100U + offset : 2100U - offset;
            direction = point < count ? "closing" : "opening";
            uint16_t compare = (uint16_t)((pulse * 9U + 2U) / 4U);
            XMC_CCU4_SLICE_SetTimerCompareMatch(timers[HAND_CAL_FINGER - 1], compare);
            XMC_CCU4_EnableShadowTransfer(HAND_CAL_FINGER <= 3 ? CCU42 : CCU41,
                                          masks[HAND_CAL_FINGER - 1]);
            state = MATCH;
            calibration_print("POSE,%u,%u,%u,%s\n", point, (unsigned)HAND_CAL_FINGER, pulse, direction);
        } else if (line[0] == '\0' && state == MATCH) {
            state = SAVE;
            calibration_print("CAPTURE,%u,%u,%u,%s\n", point, (unsigned)HAND_CAL_FINGER, pulse, direction);
        } else {
            char expected[32];
            snprintf(expected, sizeof(expected), "saved %u", point);
            if (state == SAVE && strcmp(line, expected) == 0) {
                calibration_print("SAVED,%u\n", point);
                state = ++point == total ? FINISHED : MOVE;
                if (state == FINISHED) { calibration_print("DONE,human-cal\n"); }
            } else {
                calibration_print("rejected: Enter moves or captures; awaiting saved point acknowledgement after capture\n");
            }
        }
    }
}

#endif
