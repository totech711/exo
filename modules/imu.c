#if defined(APP_IMU)

#include "imu.h"
#include "imu_mount.h"
#include "ik.h"
#include "arm_clock.h"
#include "../library/lsm303.h"
#include "../library/i2c_master.h"
#include "../library/track_range.h"
#include "cybsp.h"
#include "cy_utils.h"
#include "xmc_uart.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

/* The chip makes 100 readings a second; read each one. */
#ifndef IMU_PERIOD_MS
#define IMU_PERIOD_MS 10U
#endif
/* I2C clock. 100 kHz is safe on long glove wires; 400 kHz works on short ones. */
#ifndef IMU_I2C_HZ
#define IMU_I2C_HZ 100000U
#endif
#define RETRY_MS        2000U   /* look for a missing chip this often */
#define MAX_FAILURES    5U      /* missed readings in a row before the chip counts as lost */
#define CAPTURE_READS   30U     /* a calibration pose: 0.3 s of readings */
#define CAPTURE_MAX_DEG 4.0f    /* each within this of their average, or the hand moved */

/* DEMO=imu, like DEMO=track */
#ifndef TRACK_STEP_MS
#define TRACK_STEP_MS 50
#endif
#ifndef TRACK_STEP_OVERLAP_MS
#define TRACK_STEP_OVERLAP_MS 40
#endif
#define DEADBAND_DEG 2.0f       /* smaller changes of roll or pitch are ignored */
#define STATUS_MS    500U

static lsm303_t chip;
static bool found;              /* chip answered at the last look */
static tilt_filter_t filter;
static tilt_mount_t mount;
static const char *mount_from = "the default (chip flat, x arrow toward the fingers)";
static float level_up[3];       /* palm down and level, from z */
static bool level_saved;
static float last_reading[3];
static uint32_t last_read, last_look;
static unsigned failures;

static char capturing;          /* 0, or the key whose pose is being captured */
static unsigned captured;
static float capture[CAPTURE_READS][3];

static void print(const char *format, ...)
{
    char buffer[160];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    for (const char *c = buffer; *c != '\0'; ++c) {
        if (*c == '\n') { XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, '\r'); }
        XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, (uint16_t)*c);
    }
}

/* v with places decimals, without printf's float support (not linked in). */
static const char *fixed(char *text, size_t size, float v, unsigned places)
{
    long scale = 1;
    for (unsigned i = 0; i < places; i++) { scale *= 10; }
    long n = lroundf(v * (float)scale);
    const char *sign = n < 0 ? "-" : "";
    n = labs(n);
    if (places == 0U) { snprintf(text, size, "%s%ld", sign, n); }
    else { snprintf(text, size, "%s%ld.%0*ld", sign, n / scale, (int)places, n % scale); }
    return text;
}

static void print_mount(void)
{
    char t[9][16];
    print("#define IMU_MOUNT { ");
    for (unsigned r = 0; r < 3U; r++) {
        for (unsigned c = 0; c < 3U; c++) {
            print("%s%s", fixed(t[3U * r + c], sizeof(t[0]), mount.axis[r][c], 4U), r == 2U && c == 2U ? "" : ", ");
        }
    }
    print(" }\n");
}

static bool look(void)
{
    const lsm303_bus_t bus = { i2c_master_write, i2c_master_read, 0 };
    found = lsm303_init(&chip, &bus);
    failures = 0;
    tilt_filter_init(&filter);
    return found;
}

void imu_init(void)
{
    i2c_master_init(IMU_I2C_HZ);
#ifdef IMU_MOUNT
    static const float built_in[9] = IMU_MOUNT;
    for (unsigned i = 0; i < 9U; i++) { mount.axis[i / 3U][i % 3U] = built_in[i]; }
    mount_from = "IMU_MOUNT (modules/imu_mount.h)";
#else
    tilt_mount_default(&mount);
#endif
    print("Glove IMU on SDA P0.5 and SCL P0.11 (software I2C), 3.3 V and GND\n");
    if (look()) { print("Found %s at 0x%02X\n", lsm303_name(chip.chip), (unsigned)chip.address); }
    else { print("No LSM303 found: check the wiring and 3.3 V; looking again every %u s\n", RETRY_MS / 1000U); }
    print("Mounting: %s\n", mount_from);
    print("Keys: z = palm down and level, then u = fingers tilted up about 45 degrees (calibrates the\n"
          "mounting); i = show the IMU now\n");
    last_look = last_read = arm_clock_ms();
}

/* Average of the captured readings' directions, and the largest angle (degrees)
   of any from it. */
static void capture_average(float average[3], float *worst)
{
    average[0] = average[1] = average[2] = 0.0f;
    for (unsigned i = 0; i < CAPTURE_READS; i++) {
        const float *r = capture[i];
        const float n = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
        for (unsigned k = 0; k < 3U; k++) { average[k] += r[k] / n / (float)CAPTURE_READS; }
    }
    const float n = sqrtf(average[0] * average[0] + average[1] * average[1] + average[2] * average[2]);
    *worst = 0.0f;
    for (unsigned i = 0; i < CAPTURE_READS; i++) {
        const float *r = capture[i];
        const float m = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
        float c = (r[0] * average[0] + r[1] * average[1] + r[2] * average[2]) / (m * n);
        c = c > 1.0f ? 1.0f : c;
        const float angle = acosf(c) * 57.2957795f;
        if (angle > *worst) { *worst = angle; }
    }
}

static void finish_capture(void)
{
    float up[3], worst;
    capture_average(up, &worst);
    const char key = capturing;
    capturing = 0;
    char t[16];
    if (worst > CAPTURE_MAX_DEG) {
        print("The hand moved (%s degrees): hold it still and press %c again\n", fixed(t, sizeof(t), worst, 0U), key);
        return;
    }
    if (key == 'z') {
        for (unsigned k = 0; k < 3U; k++) { level_up[k] = up[k]; }
        level_saved = true;
        tilt_mount_t level;
        if (tilt_mount_from_level(up, &mount, &level)) {
            mount = level;
            mount_from = "z (level only; the fingers' direction is kept)";
            print("Level saved: roll and pitch read 0 now. Tilt the fingers up about 45 degrees and press u\n");
        } else {
            print("Level saved, but the fingers' direction from before points straight up in it: press u to set it\n");
        }
        return;
    }
    float tilt;
    tilt_mount_t both;
    if (!tilt_mount_from_poses(level_up, up, &both, &tilt)) {
        print("The fingers tilted only %s degrees from level (at least %u): tilt them further and press u\n",
              fixed(t, sizeof(t), tilt, 0U), (unsigned)TILT_MIN_TILT_DEG);
        return;
    }
    mount = both;
    mount_from = "z and u";
    print("Mounting calibrated (fingers tilted %s degrees). To keep it after a reset, paste this line into "
          "modules/imu_mount.h:\n", fixed(t, sizeof(t), tilt, 0U));
    print_mount();
}

static void handle_key(char key)
{
    if (key == 'i' || key == 'I') {
        print("IMU: %s, mounting from %s\n", found ? lsm303_name(chip.chip) : "not found", mount_from);
        print_mount();
        imu_print_status();
        return;
    }
    if (key != 'z' && key != 'Z' && key != 'u' && key != 'U') { return; }
    key = (char)(key | 0x20);   /* lower case */
    if (!found) { print("No IMU to calibrate\n"); return; }
    if (key == 'u' && !level_saved) { print("Press z first, with the palm down and level\n"); return; }
    print("%s: hold still...\n", key == 'z' ? "Palm down and level" : "Fingers tilted up");
    capturing = key;
    captured = 0;
}

void imu_poll(uint32_t now_ms)
{
    const uint32_t flags = XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
                           XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION;
    if (XMC_UART_CH_GetStatusFlag(CYBSP_DEBUG_UART_HW) & flags) {
        XMC_UART_CH_ClearStatusFlag(CYBSP_DEBUG_UART_HW, flags);
        handle_key((char)XMC_UART_CH_GetReceivedData(CYBSP_DEBUG_UART_HW));
    }

    if (!found) {
        if (now_ms - last_look >= RETRY_MS) {
            last_look = now_ms;
            if (look()) { print("Found %s at 0x%02X\n", lsm303_name(chip.chip), (unsigned)chip.address); }
        }
        return;
    }
    if (now_ms - last_read < IMU_PERIOD_MS) { return; }
    const float dt = (float)(now_ms - last_read);
    last_read = now_ms;

    int16_t raw[3];
    if (!lsm303_read(&chip, raw)) {
        if (++failures >= MAX_FAILURES) {
            found = false;
            capturing = 0;
            last_look = now_ms;
            print("The IMU stopped answering: holding the hand's roll and pitch, looking again every %u s\n",
                  RETRY_MS / 1000U);
        }
        return;
    }
    failures = 0;
    for (unsigned k = 0; k < 3U; k++) { last_reading[k] = (float)raw[k]; }
    tilt_filter_update(&filter, last_reading, dt > 100.0f ? 100.0f : dt);

    if (capturing) {
        for (unsigned k = 0; k < 3U; k++) { capture[captured][k] = last_reading[k]; }
        if (++captured == CAPTURE_READS) { finish_capture(); }
    }
}

bool imu_angles(tilt_angles_t *angles)
{
    return found && filter.started && tilt_angles(&mount, filter.up, angles);
}

void imu_print_status(void)
{
    tilt_angles_t a;
    if (!imu_angles(&a)) {
        print("IMU: no reading\n");
        return;
    }
    char t[6][16];
    const float size = sqrtf(last_reading[0] * last_reading[0] + last_reading[1] * last_reading[1] +
                             last_reading[2] * last_reading[2]);
    print("IMU: roll %s, pitch %s degrees | up %s %s %s, %s g\n",
          a.roll_ok ? fixed(t[0], sizeof(t[0]), a.roll_deg, 0U) : "held (fingers too steep)",
          fixed(t[1], sizeof(t[1]), a.pitch_deg, 0U), fixed(t[2], sizeof(t[2]), filter.up[0], 2U),
          fixed(t[3], sizeof(t[3]), filter.up[1], 2U), fixed(t[4], sizeof(t[4]), filter.up[2], 2U),
          fixed(t[5], sizeof(t[5]), filter.g > 0.0f ? size / filter.g : 0.0f, 2U));
}

#if defined(APP_IMU_TEST)
void imu_run(void)
{
    if (!ik_init() || !arm_clock_init()) {
        CY_ASSERT(0);
        return;
    }
    print("\nIMU test: the arm goes home, then servo 2 turns and servo 3 tilts its hand like the glove.\n");
    print("No cameras or XBee. Speed limit %u deg/s, %u ms steps\n", (unsigned)ARM_SPEED_DEG_S,
          (unsigned)TRACK_STEP_MS);
    imu_init();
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
    for (;;) {
        now = arm_clock_ms();
        imu_poll(now);

        tilt_angles_t a;
        if (imu_angles(&a)) {
            const float new_roll = a.roll_ok ? a.roll_deg : roll;
            if (fabsf(new_roll - roll) >= DEADBAND_DEG || fabsf(a.pitch_deg - pitch) >= DEADBAND_DEG) {
                roll = new_roll;
                pitch = a.pitch_deg;
                moving = true;
            }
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
        if (now - last_status >= STATUS_MS && !capturing) {
            last_status = now;
            imu_print_status();
        }
    }
}
#endif

#endif
