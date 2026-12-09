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
#if defined(APP_FSR)
#include "fsr.h"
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
/* DEMO=track ORIENT=glove: after this long without a glove packet, say so (the
   hand keeps its last roll and pitch). */
#ifndef TRACK_GLOVE_HOLD_MS
#define TRACK_GLOVE_HOLD_MS 1000U
#endif
#define GLOVE_START_MS 3000U    /* say so if no glove packet has come by then */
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

/* With roll and pitch from the glove (or an IMU on this board), the hand keeps
   turning and tilting while the arm holds its position: the band out of view
   or out of range, s pressed in the camera terminal, or no camera packets. */
#if defined(APP_ORIENT_GLOVE) || defined(APP_IMU)
#define TURN_WHILE_HOLDING 1
#define HOLDING "holding the position"
#else
#define TURN_WHILE_HOLDING 0
#define HOLDING "holding"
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
    char buffer[256];       /* longer is cut off */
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
    if (report.glove_packets > 0U) {
        print("no camera packets, holding: %lu glove packets arrive, but nothing from the camera board (is "
              "it on, and its XBee sending to this one?)\n", (unsigned long)report.glove_packets);
        return;
    }
    print("no packets, holding: %lu bytes received but none valid (check baud and source), last:",
          (unsigned long)report.bytes);
    for (unsigned i = 0; i < report.count; ++i) { print(" %02X", report.last[i]); }
    print("\n");
}

#if defined(APP_FSR)
/* The fingertip FSRs for the status lines: each one's reading now and at rest,
   which are touching and which aren't used, for example
   " | FSR 812 30 4095 (rest 400 25 4095), touching 1, not used: 3". */
static void print_fsr(void)
{
    print(" | FSR");
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) { print(" %u", (unsigned)fsr_reading[ch]); }
    print(" (rest");
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) { print(" %u", (unsigned)fsr_rest[ch]); }
    const uint8_t touching = fsr_contact_mask, unused = (uint8_t)(FSR_ALL & ~fsr_used_mask);
    print("), touching");
    if (touching == 0U) { print(" none"); }
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
        if (touching & (1U << ch)) { print(" %u", ch + 1U); }
    }
    if (unused != 0U) {
        print(", not used:");
        for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
            if (unused & (1U << ch)) { print(" %u", ch + 1U); }
        }
    }
}

/* A line whenever an FSR starts or stops touching, with its reading and its
   resting reading, and when button 1 has taken new resting readings. */
static void report_fsr(uint8_t *shown, uint16_t *tares)
{
    if (fsr_taring) { return; }     /* contact is cleared meanwhile; nothing to say */
    if (fsr_tares != *tares) {
        *tares = fsr_tares;
        *shown = fsr_contact_mask;
        print("FSRs at rest again (button 1):");
        for (unsigned ch = 0; ch < FSR_NUM; ++ch) { print(" %u", (unsigned)fsr_rest[ch]); }
        print("\n");
        return;
    }
    const uint8_t touching = fsr_contact_mask;
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
        const uint8_t bit = (uint8_t)(1U << ch);
        if (((touching ^ *shown) & bit) == 0U) { continue; }
        print("FSR %u %s: reads %u, rest %u\n", ch + 1U, (touching & bit) ? "touching" : "released",
              (unsigned)fsr_reading[ch], (unsigned)fsr_rest[ch]);
    }
    *shown = touching;
}
#else
static void print_fsr(void) {}
#endif

#if defined(APP_ORIENT_GLOVE)
/* What the glove's packets say, for the status lines. */
typedef struct {
    bool seen, lost, turns;         /* a packet came; none for a while; the last had roll or pitch */
    bool roll_ok, pitch_ok;         /* in the newest packet */
    int16_t roll_ddeg, pitch_ddeg;
    uint32_t last;                  /* when the newest came */
} glove_view_t;
static glove_view_t glove;

/* Ends a status line with the glove's roll and pitch:
   " | glove roll 12 pitch -3", " | glove roll -- pitch 70" (fingers too steep),
   " | glove: no IMU reading" or " | no glove packets"; then the FSRs. */
static void end_line(void)
{
    if (!glove.seen || glove.lost) {
        print(" | no glove packets");
    } else if (!glove.roll_ok && !glove.pitch_ok) {
        print(" | glove: no IMU reading");
    } else {
        print(" | glove roll ");
        if (glove.roll_ok) { print("%ld", lroundf((float)glove.roll_ddeg / 10.0f)); }
        else { print("--"); }
        print(" pitch ");
        if (glove.pitch_ok) { print("%ld", lroundf((float)glove.pitch_ddeg / 10.0f)); }
        else { print("--"); }
    }
    print_fsr();
    print("\n");
}
#else
static void end_line(void)
{
    print_fsr();
    print("\n");
}
#endif

static void print_status(status_t status, uint8_t flags)
{
    switch (status) {
    case WAITING:
        break;
    case NOT_FOLLOWING:
        print("not following; " HOLDING " (camera A: %s, camera B: %s)",
              (flags & TRACK_POS_CAM_A) ? "ball" : "no ball",
              (flags & TRACK_POS_CAM_B) ? "ball" : "no ball");
        end_line();
        print("  see the camera terminal; press Enter there if it asks for the origin\n");
        break;
    case OUT_OF_RANGE:
        print("target outside the tracking range; " HOLDING);
        end_line();
        break;
    case LINK_PAUSED:
        print("no packet for %u ms; " HOLDING, (unsigned)TRACK_LINK_HOLD_MS);
        end_line();
        break;
    case REJECTED:
        print("target rejected; holding until it changes");
        end_line();
        break;
    case FOLLOWING:
        print("following the ball");
        end_line();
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
#elif defined(APP_ORIENT_GLOVE)
    print("Roll and pitch come from the glove's IMU, in the glove board's finger packets\n");
    glove = (glove_view_t){ .last = arm_clock_ms() };
#endif
#if TURN_WHILE_HOLDING
    print("While the arm holds its position, the hand still turns and tilts\n");
#endif

    /* There is no queue: only the newest target is kept. */
    float x = 0.0f, y = 0.0f, z = 0.0f;
    /* The hand's roll (servo 2) and pitch (servo 3) from level and palm down:
       the last ones sent, kept while packets leave them out. */
    float roll = 0.0f, pitch = 0.0f;
    bool oriented = false;      /* roll or pitch has been received */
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
#if defined(APP_FSR)
    uint8_t fsr_shown = fsr_contact_mask;
    uint16_t fsr_tares_shown = fsr_tares;
#endif
#if TURN_WHILE_HOLDING
    bool held = false;          /* holding, and where the arm is is known */
    bool turn = false;          /* holding: the hand may not be at roll and pitch yet */
    bool turn_refused = false;
    float hold_x = 0.0f, hold_y = 0.0f, hold_z = 0.0f;
#endif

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
#if !defined(APP_IMU) && !defined(APP_ORIENT_GLOVE)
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

#if defined(APP_ORIENT_GLOVE)
        /* The hand's roll and pitch from the glove's packets, with the same
           deadband. Without them the hand keeps its last roll and pitch. */
        finger_packet_t g;
        if (xbee_get_glove(&g)) {
            const bool turns = (g.valid & (FINGER_PKT_ROLL | FINGER_PKT_PITCH)) != 0U;
            if (!glove.seen || glove.lost || turns != glove.turns) {
                print(turns ? "glove packets with roll and pitch received\n"
                            : "glove packets received, but without roll and pitch (no IMU reading); holding "
                              "the hand's turn\n");
            }
            glove.seen = true;
            glove.lost = false;
            glove.turns = turns;
            glove.last = now;
            glove.roll_ok = (g.valid & FINGER_PKT_ROLL) != 0U;
            glove.pitch_ok = (g.valid & FINGER_PKT_PITCH) != 0U;
            glove.roll_ddeg = g.roll_ddeg;
            glove.pitch_ddeg = g.pitch_ddeg;
            const float new_roll = glove.roll_ok ? (float)(IMU_ROLL_SIGN) * (float)g.roll_ddeg / 10.0f : roll;
            const float new_pitch = glove.pitch_ok ? (float)g.pitch_ddeg / 10.0f : pitch;
            if (fabsf(new_roll - roll) >= (float)TRACK_ORIENT_DEADBAND_DEG ||
                fabsf(new_pitch - pitch) >= (float)TRACK_ORIENT_DEADBAND_DEG) {
                roll = new_roll;
                pitch = new_pitch;
                oriented = true;
                turn = true;
                turn_refused = false;
                if (have_target) {
                    moving = true;
                    rejected = false;
                }
            }
        } else if (!glove.lost && now - glove.last >= (glove.seen ? TRACK_GLOVE_HOLD_MS : GLOVE_START_MS)) {
            glove.lost = true;
            if (glove.seen) {
                print("no glove packets for %u ms; holding the hand's roll and pitch\n", (unsigned)TRACK_GLOVE_HOLD_MS);
            } else {
                print("no glove packets yet, so the hand stays level (is the glove board on, its XBee "
                      "broadcasting? ORIENT=camera uses the wrist band instead)\n");
            }
        }
#endif

#if defined(APP_IMU)
        /* The hand's roll and pitch from the glove IMU, with the same deadband. */
        imu_poll(now);
        tilt_angles_t hand;
        if (imu_angles(&hand)) {
            const float new_roll = hand.roll_ok ? (float)(IMU_ROLL_SIGN) * hand.roll_deg : roll;
            if (fabsf(new_roll - roll) >= (float)TRACK_ORIENT_DEADBAND_DEG ||
                fabsf(hand.pitch_deg - pitch) >= (float)TRACK_ORIENT_DEADBAND_DEG) {
                roll = new_roll;
                pitch = hand.pitch_deg;
                oriented = true;
                turn = true;
                turn_refused = false;
                if (have_target) {
                    moving = true;
                    rejected = false;
                }
            }
        }
#endif

        bool stepped = false;
#if TURN_WHILE_HOLDING
        /* Holding: the arm stays where it is (not where it was going), and
           only the hand turns and tilts. */
        const bool holding = status == NOT_FOLLOWING || status == OUT_OF_RANGE || status == LINK_PAUSED;
        if (!holding) {
            held = false;
        } else if (!held && ik_position(&hold_x, &hold_y, &hold_z)) {
            held = true;
            turn = true;
            turn_refused = false;
        }
        const bool turn_due = holding && held && turn;
        if (turn_due && now - last_step >= TRACK_STEP_MS) {
            switch (ik_step_to_pose(hold_x, hold_y, hold_z, roll, pitch, TRACK_STEP_MS,
                                    TRACK_STEP_MS + TRACK_STEP_OVERLAP_MS)) {
            case IK_STEP_MOVING:
                last_step = now;
                stepped = unreported = true;
                break;
            case IK_STEP_ARRIVED:
                turn = false;
                break;
            default:
                turn = false;
                if (!turn_refused) { print("the arm refused that roll and pitch here; holding the hand\n"); }
                turn_refused = true;
                break;
            }
        }
#else
        const bool turn_due = false;
#endif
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
        bool step_due = (status == FOLLOWING && moving) || turn_due;
        if (unreported && now - last_report >= REPORT_MS && (stepped || !step_due)) {
            uint32_t elapsed = now - last_report;
            const char *state = !moving ? "there" : status == FOLLOWING ? "moving" : "holding";
#if TURN_WHILE_HOLDING
            if (held) {
                /* Where it holds, not where it was going */
                print("holding at %ld %ld %ld mm", lroundf(hold_x), lroundf(hold_y), lroundf(hold_z));
                state = turn_due ? "turning the hand" : "hand there";
            } else
#endif
            { print("target %d %d %d mm", (int)x, (int)y, (int)z); }
            if (oriented) { print(", roll %ld pitch %ld", lroundf(roll), lroundf(pitch)); }
            print(", %s, %lu packets/s", state, (unsigned long)((packets * 1000U + elapsed / 2U) / elapsed));
            end_line();
            ik_print_position();
            unreported = false;
            last_report = now;
            packets = 0;
        }

#if defined(APP_FSR)
        report_fsr(&fsr_shown, &fsr_tares_shown);
#endif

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
