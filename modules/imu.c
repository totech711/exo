#if defined(APP_IMU) || defined(APP_IMU_TEST)

#include "imu.h"
#include "imu_mount.h"
#include "ik.h"
#include "arm_config.h"
#include "arm_clock.h"
#include "../library/hand_imu.h"
#include "../library/i2c_master.h"
#include "../library/track_range.h"
#include "cybsp.h"
#include "cy_utils.h"
#include "xmc_uart.h"
#if defined(APP_ORIENT_GLOVE)
#include "xbee.h"
#endif
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* I2C clock. 100 kHz is safe on long glove wires; 400 kHz works on short ones. */
#ifndef IMU_I2C_HZ
#define IMU_I2C_HZ 100000U
#endif

/* DEMO=imu, like DEMO=track */
#ifndef TRACK_STEP_MS
#define TRACK_STEP_MS 50
#endif
#ifndef TRACK_STEP_OVERLAP_MS
#define TRACK_STEP_OVERLAP_MS 40
#endif
#define DEADBAND_DEG 2.0f       /* smaller changes of roll or pitch are ignored */
#define STATUS_MS    500U
/* DEMO=imu ORIENT=glove */
#define GLOVE_HOLD_MS   1000U   /* say so when the glove's packets stop this long */
#define GLOVE_START_MS  3000U   /* explain if none came by then, */
#define GLOVE_REPEAT_MS 5000U   /* and again this often while none come */

static void print(const char *format, ...)
{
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

#if defined(APP_IMU)
void imu_init(void)
{
    i2c_master_init(IMU_I2C_HZ);
    print("Glove IMU on this board: SDA P0.5 and SCL P0.11 (software I2C), 3.3 V and GND\n");
#ifdef IMU_MOUNT
    static const float built_in[9] = IMU_MOUNT;
    const float *mount = built_in;
#else
    const float *mount = 0;
#endif
    const hand_imu_config_t config = {
        { i2c_master_write, i2c_master_read, 0 }, print, mount, "IMU_MOUNT in modules/imu_mount.h",
        "To keep it after a reset, paste this line into modules/imu_mount.h:"
    };
    hand_imu_init(&config, arm_clock_ms());
}

void imu_poll(uint32_t now_ms)
{
    const uint32_t flags = XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
                           XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION;
    if (XMC_UART_CH_GetStatusFlag(CYBSP_DEBUG_UART_HW) & flags) {
        XMC_UART_CH_ClearStatusFlag(CYBSP_DEBUG_UART_HW, flags);
        (void)hand_imu_key((char)XMC_UART_CH_GetReceivedData(CYBSP_DEBUG_UART_HW));
    }
    hand_imu_poll(now_ms);
}

bool imu_angles(tilt_angles_t *angles) { return hand_imu_angles(angles); }

void imu_print_status(void) { hand_imu_print_status(); }
#endif

#if defined(APP_IMU_TEST)
#if defined(APP_ORIENT_GLOVE)
/* Roll and pitch from the glove board's finger packets (DEMO=imu ORIENT=glove). */
typedef struct {
    bool seen, lost, turns;     /* a packet came; none for a while; the last had roll or pitch */
    uint32_t last, warned;      /* when the last came; when the last warning was */
    uint32_t packets;           /* since the last status line */
    bool roll_ok, pitch_ok;     /* in the newest packet */
    float roll, pitch;
} glove_link_t;
static glove_link_t glove;

static void warn_no_glove(void)
{
    if (glove.seen) {
        print("no glove packets for %u ms; holding the hand's roll and pitch\n", (unsigned)GLOVE_HOLD_MS);
        return;
    }
    xbee_report_t report;
    xbee_get_report(&report);
    if (report.bytes == 0U) {
        print("no glove packets: 0 bytes received. Check this XBee's power and wiring, and that it has the same "
              "CH and ID as the glove's, which broadcasts (DH 0, DL FFFF)\n");
        return;
    }
    print("no glove packets: %lu bytes received but no glove packet (is the glove running the firmware with the "
          "IMU, at 9600 baud?), last:", (unsigned long)report.bytes);
    for (unsigned i = 0; i < report.count; ++i) { print(" %02X", report.last[i]); }
    print("\n");
}

/* The newest glove packet's roll and pitch into roll and pitch, each only if
   it has them. False if no packet came. */
static bool glove_turn(uint32_t now, float *roll, float *pitch)
{
    finger_packet_t g;
    if (!xbee_get_glove(&g)) {
        if (!glove.lost) {
            /* Stopped (said once), or never came (explained, then again every GLOVE_REPEAT_MS) */
            if (now - glove.last >= (glove.seen ? GLOVE_HOLD_MS : GLOVE_START_MS)) {
                glove.lost = true;
                glove.warned = now;
                warn_no_glove();
            }
        } else if (!glove.seen && now - glove.warned >= GLOVE_REPEAT_MS) {
            glove.warned = now;
            warn_no_glove();
        }
        return false;
    }
    const bool turns = (g.valid & (FINGER_PKT_ROLL | FINGER_PKT_PITCH)) != 0U;
    if (!glove.seen || glove.lost || turns != glove.turns) {
        print(turns ? "glove packets with roll and pitch received\n"
                    : "glove packets received, but without roll and pitch (no IMU reading on the glove: see the "
                      "glove terminal); holding\n");
    }
    glove.seen = true;
    glove.lost = false;
    glove.turns = turns;
    glove.last = now;
    glove.packets++;
    glove.roll_ok = (g.valid & FINGER_PKT_ROLL) != 0U;
    glove.pitch_ok = (g.valid & FINGER_PKT_PITCH) != 0U;
    glove.roll = (float)g.roll_ddeg / 10.0f;
    glove.pitch = (float)g.pitch_ddeg / 10.0f;
    if (glove.roll_ok) { *roll = (float)(IMU_ROLL_SIGN) * glove.roll; }
    if (glove.pitch_ok) { *pitch = glove.pitch; }
    return true;
}

/* "glove roll 12 pitch -3, 20 packets/s; arm there", while packets come. */
static void glove_status(uint32_t elapsed, bool moving, bool refused)
{
    if (glove.packets == 0U) { return; }
    print("glove ");
    if (glove.roll_ok) { print("roll %ld", lroundf(glove.roll)); }
    else { print("roll --"); }
    if (glove.pitch_ok) { print(" pitch %ld", lroundf(glove.pitch)); }
    else { print(" pitch --"); }
    print(", %lu packets/s; arm %s\n", (unsigned long)((glove.packets * 1000U + elapsed / 2U) / elapsed),
          refused ? "refused that, holding" : moving ? "turning" : "there");
    glove.packets = 0;
}
#endif

void imu_run(void)
{
    if (!ik_init() || !arm_clock_init()) {
        CY_ASSERT(0);
        return;
    }
#if defined(APP_IMU)
    print("\nIMU test: the arm goes home, then servo 2 turns and servo 3 tilts its hand like the glove.\n");
    print("IMU wired to this board; no cameras or XBee. Speed limit %u deg/s, %u ms steps\n",
          (unsigned)ARM_SPEED_DEG_S, (unsigned)TRACK_STEP_MS);
    imu_init();
#else
    print("\nIMU test: the arm goes home, then servo 2 turns and servo 3 tilts its hand with the glove's roll and "
          "pitch,\n");
    print("received over XBee from the glove board. No cameras. Speed limit %u deg/s, %u ms steps\n",
          (unsigned)ARM_SPEED_DEG_S, (unsigned)TRACK_STEP_MS);
    print("Calibrate the IMU in the glove terminal (z, then Enter at each of 4 poses)\n");
    memset(&glove, 0, sizeof(glove));
    xbee_rx_init();
#endif
    const float x = TRACK_HOME_X_MM, y = TRACK_HOME_Y_MM, z = TRACK_HOME_Z_MM;
    print("First, one slow move to home (%d, %d, %d) that cannot be interrupted\n", TRACK_HOME_X_MM,
          TRACK_HOME_Y_MM, TRACK_HOME_Z_MM);
    if (!ik_move_to_xyz(x, y, z)) {
        print("home rejected; stopping\n");
        for (;;) { XMC_Delay(1000U); }
    }

    float roll = 0.0f, pitch = 0.0f;
    bool moving = false, refused = false;
    uint32_t now = arm_clock_ms();
    uint32_t last_step = now - TRACK_STEP_MS, last_status = now;
#if defined(APP_ORIENT_GLOVE)
    glove.last = now;
#endif
    for (;;) {
        now = arm_clock_ms();
        float new_roll = roll, new_pitch = pitch;
#if defined(APP_IMU)
        imu_poll(now);
        tilt_angles_t a;
        const bool got = imu_angles(&a);
        if (got) {
            if (a.roll_ok) { new_roll = (float)(IMU_ROLL_SIGN) * a.roll_deg; }
            new_pitch = a.pitch_deg;
        }
#else
        const bool got = glove_turn(now, &new_roll, &new_pitch);
#endif
        if (got && (fabsf(new_roll - roll) >= DEADBAND_DEG || fabsf(new_pitch - pitch) >= DEADBAND_DEG)) {
            roll = new_roll;
            pitch = new_pitch;
            moving = true;
            refused = false;
        }
        if (moving && now - last_step >= TRACK_STEP_MS) {
            switch (ik_step_to_pose(x, y, z, roll, pitch, TRACK_STEP_MS, TRACK_STEP_MS + TRACK_STEP_OVERLAP_MS)) {
            case IK_STEP_MOVING:
                last_step = now;
                refused = false;
                break;
            case IK_STEP_ARRIVED:
                moving = false;
                break;
            default:
                moving = false;
                if (!refused) { print("the arm refused that roll and pitch; holding\n"); }
                refused = true;
                break;
            }
        }
#if defined(APP_IMU)
        if (now - last_status >= STATUS_MS && !hand_imu_calibrating()) {
            last_status = now;
            imu_print_status();
        }
#else
        if (now - last_status >= STATUS_MS) {
            glove_status(now - last_status, moving, refused);
            last_status = now;
        }
#endif
    }
}
#endif

#endif
