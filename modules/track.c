#if defined(APP_TRACK)

#include "track.h"
#include "ik.h"
#include "xbee.h"
#include "arm_clock.h"
#include "../library/track_range.h"
#include "arm_config.h"
#if defined(APP_IMU)
#include "imu.h"
#endif
#include "cybsp.h"
#include "cy_utils.h"
#include "xmc_uart.h"
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>

/* Smaller position changes are ignored so camera jitter does not keep the arm
   twitching. */
#ifndef TRACK_DEADBAND_MM
#define TRACK_DEADBAND_MM 2
#endif

/* The arm moves in short steps and checks for a new target before each one, so
   it can change direction without finishing a long move. */
#ifndef TRACK_STEP_MS
#define TRACK_STEP_MS 50
#endif
/* Extra time each servo gets to finish a step, so steps blend together. With
   this, a step lasts about as long as the time between packets (roughly 85 ms),
   so the arm rarely stops to wait for the next target. */
#ifndef TRACK_STEP_OVERLAP_MS
#define TRACK_STEP_OVERLAP_MS 40
#endif
/* Smaller changes of the hand's roll or pitch are ignored (degrees). */
#ifndef TRACK_ORIENT_DEADBAND_DEG
#define TRACK_ORIENT_DEADBAND_DEG 2
#endif
/* Hold after this long without a valid packet, instead of moving to an old target. */
#ifndef TRACK_LINK_HOLD_MS
#define TRACK_LINK_HOLD_MS 250
#endif
#if TRACK_STEP_MS < 20 || TRACK_STEP_MS > 200
#error "TRACK_STEP_MS must be 20..200"
#endif
#if TRACK_STEP_OVERLAP_MS < 0 || TRACK_STEP_OVERLAP_MS > TRACK_STEP_MS
#error "TRACK_STEP_OVERLAP_MS must be 0..TRACK_STEP_MS"
#endif
/* The steepest calibration segment is 0.3 degrees per servo unit; a step must
   allow at least one unit or the arm could stop short of its target. */
#if ARM_SPEED_DEG_S * TRACK_STEP_MS < 400
#error "Increase TRACK_STEP_MS or ARM_SPEED_DEG_S: their product must be at least 400"
#endif

#define LINK_TIMEOUT_MS 1000U    /* first warning after the last packet */
#define LINK_REPEAT_MS  2000U    /* then repeat while there are none */
#define STATUS_MS       500U     /* least time between status messages */
#define REPORT_MS       500U     /* least time between movement reports */
/* After this long without any message the status is printed again, so a
   terminal opened late, or a long hold, still shows the arm is running. */
#ifndef TRACK_STATUS_REPEAT_MS
#define TRACK_STATUS_REPEAT_MS 5000U
#endif

typedef enum {
    WAITING,            /* no packet to act on yet */
    NOT_FOLLOWING,
    OUT_OF_RANGE,
    LINK_PAUSED,
    REJECTED,
    FOLLOWING           /* the only status in which the arm starts moves */
} status_t;

static bool printed;        /* print() was called; the loop notes when */

static void print(const char *format, ...)
{
    printed = true;
    char buffer[120];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    for (const char *c = buffer; *c != '\0'; ++c) {
        if (*c == '\n') { XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, '\r'); }
        XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, (uint16_t)*c);
    }
}

static void print_link_problem(void)
{
    xbee_report_t report;
    xbee_get_report(&report);
    if (report.bytes == 0U) {
        print("no packets, holding: 0 bytes received (check XBee power, wiring and pairing)\n");
        return;
    }
    print("no packets, holding: %lu bytes received but none valid (check baud and source), last:",
          (unsigned long)report.bytes);
    for (unsigned i = 0; i < report.count; ++i) { print(" %02X", report.last[i]); }
    print("\n");
}

static void print_status(status_t status, uint8_t flags)
{
    switch (status) {
    case WAITING:
        break;
    case NOT_FOLLOWING:
        print("not following; holding (camera A: %s, camera B: %s)\n",
              (flags & TRACK_POS_CAM_A) ? "ball" : "no ball",
              (flags & TRACK_POS_CAM_B) ? "ball" : "no ball");
        print("  see the camera terminal; press Enter there if it asks for the origin\n");
        break;
    case OUT_OF_RANGE:
        print("target outside the tracking range; holding\n");
        break;
    case LINK_PAUSED:
        print("no packet for %u ms; holding\n", (unsigned)TRACK_LINK_HOLD_MS);
        break;
    case REJECTED:
        print("target rejected; holding until it changes\n");
        break;
    case FOLLOWING:
        print("following the ball\n");
        break;
    }
}

void track_run(void)
{
    if (!ik_init() || !arm_clock_init()) {
        CY_ASSERT(0);
        return;
    }
    xbee_rx_init();

    print("\nArm tracking: follows position targets from the camera board over XBee\n");
    print("Deadband %u mm, joint speed limit %u deg/s, %u ms steps, %u ms overlap\n",
          (unsigned)TRACK_DEADBAND_MM, (unsigned)ARM_SPEED_DEG_S, (unsigned)TRACK_STEP_MS,
          (unsigned)TRACK_STEP_OVERLAP_MS);
    print("The first move is one slow move that cannot be interrupted\n");
#if defined(APP_IMU)
    print("Roll and pitch come from the glove IMU on this board, not from the camera board\n");
    imu_init();
#endif

    /* There is no queue: only the newest target is kept. */
    float x = 0.0f, y = 0.0f, z = 0.0f;
    /* The hand's roll (servo 2) and pitch (servo 3) from level and palm down:
       the last ones sent, kept while packets leave them out. */
    float roll = 0.0f, pitch = 0.0f;
    bool oriented = false;      /* the camera board has sent roll or pitch */
    bool have_target = false;
    bool moving = false;        /* not at the target yet */
    bool rejected = false;      /* IK refused this target */

    status_t status = WAITING, shown = WAITING;
    uint8_t flags = 0;
    bool link_lost = false, unreported = false;
    uint32_t packets = 0;       /* since the last movement report */

    uint32_t now = arm_clock_ms();
    uint32_t last_packet = now, link_timer = now, shown_at = now, last_report = now;
    uint32_t last_output = now;     /* the last message of any kind */
    printed = false;
    uint32_t last_step = now - TRACK_STEP_MS;

    for (;;)
    {
        now = arm_clock_ms();

        track_position_t p;
        if (xbee_get_position(&p)) {
            if (link_lost) {
                print("camera board packets received\n");
                shown = WAITING;        /* show the status again */
            }
            link_lost = false;
            last_packet = link_timer = now;
            packets++;
            flags = p.flags;
            /* Restart the byte count so a later warning covers only the silence. */
            xbee_report_t discard;
            xbee_get_report(&discard);

            if ((p.flags & TRACK_POS_VALID) == 0U) {
                status = NOT_FOLLOWING;
            } else if (!track_in_range(p.x_mm, p.y_mm, p.z_mm)) {
                /* Out there, the IK can flip the arm or swing the base. */
                status = OUT_OF_RANGE;
            } else {
                float dx = p.x_mm - x, dy = p.y_mm - y, dz = p.z_mm - z;
                if (!have_target ||
                    sqrtf(dx * dx + dy * dy + dz * dz) >= (float)TRACK_DEADBAND_MM) {
                    x = p.x_mm; y = p.y_mm; z = p.z_mm;
                    have_target = true;
                    moving = true;
                    rejected = false;
                }
#if !defined(APP_IMU)
                const float new_roll = (p.flags & TRACK_POS_ROLL) ? (float)p.roll_ddeg / 10.0f : roll;
                const float new_pitch = (p.flags & TRACK_POS_PITCH) ? (float)p.pitch_ddeg / 10.0f : pitch;
                if (fabsf(new_roll - roll) >= (float)TRACK_ORIENT_DEADBAND_DEG ||
                    fabsf(new_pitch - pitch) >= (float)TRACK_ORIENT_DEADBAND_DEG) {
                    roll = new_roll;
                    pitch = new_pitch;
                    moving = true;
                    rejected = false;
                }
                oriented = oriented || (p.flags & (TRACK_POS_ROLL | TRACK_POS_PITCH)) != 0U;
#endif
                status = rejected ? REJECTED : FOLLOWING;
            }
        } else if (now - last_packet >= TRACK_LINK_HOLD_MS) {
            if (status == FOLLOWING || status == REJECTED) { status = LINK_PAUSED; }
            if (now - link_timer >= (link_lost ? LINK_REPEAT_MS : LINK_TIMEOUT_MS)) {
                link_timer = now;
                link_lost = true;
                print_link_problem();
            }
        }

#if defined(APP_IMU)
        /* The hand's roll and pitch from the glove IMU, with the same deadband. */
        imu_poll(now);
        tilt_angles_t hand;
        if (imu_angles(&hand)) {
            const float new_roll = hand.roll_ok ? hand.roll_deg : roll;
            if (fabsf(new_roll - roll) >= (float)TRACK_ORIENT_DEADBAND_DEG ||
                fabsf(hand.pitch_deg - pitch) >= (float)TRACK_ORIENT_DEADBAND_DEG) {
                roll = new_roll;
                pitch = hand.pitch_deg;
                oriented = true;
                if (have_target) {
                    moving = true;
                    rejected = false;
                }
            }
        }
#endif

        bool stepped = false;
        if (status == FOLLOWING && moving && now - last_step >= TRACK_STEP_MS) {
            switch (ik_step_to_pose(x, y, z, roll, pitch, TRACK_STEP_MS, TRACK_STEP_MS + TRACK_STEP_OVERLAP_MS)) {
            case IK_STEP_MOVING:
                last_step = now;
                stepped = unreported = true;
                break;
            case IK_STEP_ARRIVED:
                moving = false;
                break;
            case IK_STEP_REJECTED:
                moving = false;
                rejected = true;
                status = REJECTED;
                break;
            case IK_STEP_NO_POSE:
                /* The starting position is unknown, so the first move cannot be
                   split into steps. This blocks until it finishes. */
                print_status(FOLLOWING, flags);
                if (!ik_move_to_pose(x, y, z, roll, pitch)) {
                    moving = false;
                    rejected = true;
                    status = REJECTED;
                    break;
                }
                print("first move done\n");
                /* A packet from during the move may be old if the link has
                   since stopped. Drop it and wait for a new one. */
                (void)xbee_get_position(&p);
                status = WAITING;
                shown = FOLLOWING;
                now = arm_clock_ms();
                last_packet = link_timer = shown_at = last_report = now;
                packets = 0;
                break;
            }
        }

        /* Print movement only right after a step or when no step is due, so it
           does not delay the next one. */
        bool step_due = status == FOLLOWING && moving;
        if (unreported && now - last_report >= REPORT_MS && (stepped || !step_due)) {
            uint32_t elapsed = now - last_report;
            print("target %d %d %d mm", (int)x, (int)y, (int)z);
            if (oriented) { print(", roll %ld pitch %ld", lroundf(roll), lroundf(pitch)); }
            print(", %s, %lu packets/s\n", !moving ? "there" : status == FOLLOWING ? "moving" : "holding",
                  (unsigned long)((packets * 1000U + elapsed / 2U) / elapsed));
            ik_print_position();
            unreported = false;
            last_report = now;
            packets = 0;
        }

        if (status != shown && status != WAITING &&
            (shown == WAITING || now - shown_at >= STATUS_MS)) {
            print_status(status, flags);
            shown = status;
            shown_at = now;
        }

        /* Nothing printed for a while (holding, or arrived and still): say
           so again. Following, that is the movement report with packets/s. */
        if (printed) {
            printed = false;
            last_output = now;
        } else if (status != WAITING && now - last_output >= TRACK_STATUS_REPEAT_MS) {
            if (status == FOLLOWING && have_target) { unreported = true; }
            else { print_status(status, flags); }
            printed = false;
            last_output = now;
        }
    }
}

#define SWEEP_PERIOD_MS 4000U    /* one side-to-side or up-and-down cycle */
#define SWEEP_CYCLES    3U
#define SWEEP_Y_MM      40.0f    /* side to side: base turns up to about 31 deg/s */
#define SWEEP_Z_MM      30.0f    /* up and down: shoulder, elbow and wrist */

/* Steps toward (x, y, z), at most once per step period. Returns false if the
   target was rejected. */
static bool sweep_step(float x, float y, float z, uint32_t *last_step, bool *moving)
{
    uint32_t now = arm_clock_ms();
    if (now - *last_step < TRACK_STEP_MS) { return true; }
    ik_step_t result = ik_step_to_xyz(x, y, z, TRACK_STEP_MS, TRACK_STEP_MS + TRACK_STEP_OVERLAP_MS);
    *moving = result == IK_STEP_MOVING;
    if (*moving) { *last_step = now; }
    return result != IK_STEP_REJECTED && result != IK_STEP_NO_POSE;
}

void track_sweep_run(void)
{
    if (!ik_init() || !arm_clock_init()) {
        CY_ASSERT(0);
        return;
    }
    const float home_x = TRACK_HOME_X_MM, home_y = TRACK_HOME_Y_MM, home_z = TRACK_HOME_Z_MM;

    print("\nArm sweep test: no cameras or XBee. A smooth path with the tracking steps,\n");
    print("to see whether the servos move smoothly.\n");
    print("Joint speed limit %u deg/s, %u ms steps, %u ms overlap\n",
          (unsigned)ARM_SPEED_DEG_S, (unsigned)TRACK_STEP_MS, (unsigned)TRACK_STEP_OVERLAP_MS);
    print("First, one slow move to home (%d, %d, %d) that cannot be interrupted\n",
          TRACK_HOME_X_MM, TRACK_HOME_Y_MM, TRACK_HOME_Z_MM);
    if (!ik_move_to_xyz(home_x, home_y, home_z)) {
        print("home rejected; stopping\n");
        for (;;) { XMC_Delay(1000U); }
    }
    XMC_Delay(1000U);

    for (unsigned part = 0; part < 2U; part++) {
        const bool side = part == 0U;
        print("%s +-%d mm, %u cycles of %u s\n", side ? "Side to side" : "Up and down",
              (int)(side ? SWEEP_Y_MM : SWEEP_Z_MM), (unsigned)SWEEP_CYCLES,
              (unsigned)(SWEEP_PERIOD_MS / 1000U));

        uint32_t start = arm_clock_ms(), last_step = start - TRACK_STEP_MS;
        bool moving = false;
        for (uint32_t t = 0; t < SWEEP_CYCLES * SWEEP_PERIOD_MS; t = arm_clock_ms() - start) {
            float wave = sinf(2.0f * 3.14159265f * (float)t / (float)SWEEP_PERIOD_MS);
            float y = home_y + (side ? SWEEP_Y_MM * wave : 0.0f);
            float z = home_z + (side ? 0.0f : SWEEP_Z_MM * wave);
            if (!sweep_step(home_x, y, z, &last_step, &moving)) {
                print("target rejected; stopping\n");
                for (;;) { XMC_Delay(1000U); }
            }
        }

        /* Finish at home, then pause */
        do {
            if (!sweep_step(home_x, home_y, home_z, &last_step, &moving)) { break; }
        } while (moving || arm_clock_ms() - last_step < TRACK_STEP_MS);
        XMC_Delay(1000U);
    }

    print("Sweep done; holding at home. Reset the arm board to run it again.\n");
    for (;;) { XMC_Delay(1000U); }
}

#endif
