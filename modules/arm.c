#if defined(APP_ARM_TEST)

#include "arm.h"
#include "cybsp.h"
#include "cy_utils.h"
#include "../library/servo_bus.h"

#ifndef ARM_UART_HW
#define ARM_UART_HW XMC_UART1_CH0
#endif

#ifndef ARM_SERVO_ID
#define ARM_SERVO_ID 6
#endif

#ifndef ARM_POSITION_A
#error "Set ARM_POSITION_A to a verified servo position (0..1000)."
#endif

#ifndef ARM_POSITION_B
#error "Set ARM_POSITION_B to a nearby verified servo position (0..1000)."
#endif

#ifndef ARM_DURATION_MS
#define ARM_DURATION_MS 2000
#endif

#if ARM_SERVO_ID < 0 || ARM_SERVO_ID > 253
#error "ARM_SERVO_ID must be an individual ID (0..253)."
#endif

#if ARM_POSITION_A < 0 || ARM_POSITION_A > 1000 || ARM_POSITION_B < 0 || ARM_POSITION_B > 1000
#error "Arm positions must be in the range 0..1000."
#endif

#if ARM_DURATION_MS < 1 || ARM_DURATION_MS > 30000
#error "ARM_DURATION_MS must be in the range 1..30000."
#endif

void arm_run(void)
{
    const uint16_t midpoint = (ARM_POSITION_A + ARM_POSITION_B) / 2U;
    const uint16_t faster_duration = (ARM_DURATION_MS + 1U) / 2U;
    const struct {
        uint16_t position;
        uint16_t duration_ms;
        uint16_t hold_ms;
    } steps[] = {
        { ARM_POSITION_A, ARM_DURATION_MS, 1000U },
        { midpoint, ARM_DURATION_MS, 1000U },
        { ARM_POSITION_B, ARM_DURATION_MS, 1000U },
        { midpoint, ARM_DURATION_MS, 1000U },
        { ARM_POSITION_A, ARM_DURATION_MS, 1000U },
        { ARM_POSITION_B, faster_duration, 1000U },
        { ARM_POSITION_A, faster_duration, 2000U }
    };
    uint32_t step = 0;

    if (!servo_set_torque(ARM_UART_HW, ARM_SERVO_ID, true)) {
        CY_ASSERT(0);
        return;
    }
    XMC_Delay(10U);

    while (1) {
        if (!servo_move(ARM_UART_HW, ARM_SERVO_ID, steps[step].position, steps[step].duration_ms)) {
            CY_ASSERT(0);
            return;
        }
        XMC_Delay((uint32_t)steps[step].duration_ms + steps[step].hold_ms);
        if (++step == sizeof(steps) / sizeof(steps[0])) { step = 1U; }
    }
}

#endif
