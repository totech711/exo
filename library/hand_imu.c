#include "hand_imu.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DEG_PER_RAD 57.2957795f

static hand_imu_config_t config;
static lsm303_t chip;
static bool found;              /* chip answered at the last look */
static tilt_filter_t filter;
static tilt_mount_t mount;
static const char *mount_from;
static float level_up[3];       /* palm down and level, from z */
static bool level_saved;
static float last_reading[3];
static uint32_t last_read, last_look;
static unsigned failures;

static char capturing;          /* 0, or the key whose pose is being captured */
static unsigned captured;
static float capture[HAND_IMU_CAPTURE_READS][3];

#define print config.print

const char *hand_imu_fixed(char *text, unsigned size, float v, unsigned places)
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

/* The calibration line, or for i only the numbers (so a terminal that saves
   calibration lines does not save it again). */
static void print_mount(bool line)
{
    char t[16];
    print(line ? HAND_IMU_LINE " { " : "IMU mounting { ");
    for (unsigned r = 0; r < 3U; r++) {
        for (unsigned c = 0; c < 3U; c++) {
            print("%s%s", hand_imu_fixed(t, sizeof(t), mount.axis[r][c], 4U), r == 2U && c == 2U ? "" : ", ");
        }
    }
    print(" }\n");
}

static bool look(void)
{
    found = lsm303_init(&chip, &config.bus);
    failures = 0;
    tilt_filter_init(&filter);
    return found;
}

static void say_found(void)
{
    print("IMU: found %s at 0x%02X\n", lsm303_name(chip.chip), (unsigned)chip.address);
}

void hand_imu_init(const hand_imu_config_t *settings, uint32_t now_ms)
{
    config = *settings;
    capturing = 0;
    level_saved = false;
    if (config.mount) {
        for (unsigned i = 0; i < 9U; i++) { mount.axis[i / 3U][i % 3U] = config.mount[i]; }
        mount_from = config.mount_from;
    } else {
        tilt_mount_default(&mount);
        mount_from = "the default (" TILT_MOUNT_TEXT ")";
    }
    if (look()) { say_found(); }
    else { print("IMU: no LSM303 found; check the wiring and 3.3 V. Looking again every %u s\n",
                 HAND_IMU_RETRY_MS / 1000U); }
    print("IMU mounting: %s\n", mount_from);
    print("IMU keys: z = calibrate with the palm down and level; then t = fingers tilted up about 45 degrees,\n"
          "only if the chip is not mounted as: " TILT_MOUNT_TEXT "; i = show the IMU\n");
    last_look = last_read = now_ms;
}

/* Average of the captured readings' directions, and the largest angle (degrees)
   of any from it. */
static void capture_average(float average[3], float *worst)
{
    average[0] = average[1] = average[2] = 0.0f;
    for (unsigned i = 0; i < HAND_IMU_CAPTURE_READS; i++) {
        const float *r = capture[i];
        const float n = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
        for (unsigned k = 0; k < 3U; k++) { average[k] += r[k] / n / (float)HAND_IMU_CAPTURE_READS; }
    }
    const float n = sqrtf(average[0] * average[0] + average[1] * average[1] + average[2] * average[2]);
    *worst = 0.0f;
    for (unsigned i = 0; i < HAND_IMU_CAPTURE_READS; i++) {
        const float *r = capture[i];
        const float m = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
        float c = (r[0] * average[0] + r[1] * average[1] + r[2] * average[2]) / (m * n);
        c = c > 1.0f ? 1.0f : c;
        const float angle = acosf(c) * DEG_PER_RAD;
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
    if (worst > HAND_IMU_CAPTURE_DEG) {
        print("IMU: the hand moved (%s degrees); hold it still and press %c again\n",
              hand_imu_fixed(t, sizeof(t), worst, 0U), key);
        return;
    }
    if (key == 'z') {
        for (unsigned k = 0; k < 3U; k++) { level_up[k] = up[k]; }
        level_saved = true;
        /* The fingers' direction comes from how the chip is mounted, not from
           the mounting in use, which may be an older calibration. */
        tilt_mount_t mounted, level;
        tilt_mount_default(&mounted);
        if (tilt_mount_from_level(up, &mounted, &level)) {
            mount = level;
            mount_from = "z (level, " TILT_MOUNT_TEXT ")";
            print("IMU calibrated: roll and pitch read 0 with the palm down and level. %s\n", config.save_text);
            print_mount(true);
            print("(If the chip is not mounted as: " TILT_MOUNT_TEXT ", also tilt the fingers up about "
                  "45 degrees and press t.)\n");
        } else {
            print("IMU: level saved, but the chip's mounting (" TILT_MOUNT_TEXT ") puts the fingers nearly "
                  "straight up in it; press t to set their direction\n");
        }
        return;
    }
    float tilt;
    tilt_mount_t both;
    if (!tilt_mount_from_poses(level_up, up, &both, &tilt)) {
        print("IMU: the fingers tilted only %s degrees from level (at least %u); tilt them further and "
              "press t\n", hand_imu_fixed(t, sizeof(t), tilt, 0U), (unsigned)TILT_MIN_TILT_DEG);
        return;
    }
    mount = both;
    mount_from = "z and t";
    print("IMU mounting calibrated (fingers tilted %s degrees). %s\n", hand_imu_fixed(t, sizeof(t), tilt, 0U),
          config.save_text);
    print_mount(true);
}

static const char *skip_spaces(const char *at)
{
    while (isspace((unsigned char)*at)) { at++; }
    return at;
}

static const char *expect(const char *at, char c)
{
    at = skip_spaces(at);
    return *at == c ? at + 1 : NULL;
}

bool hand_imu_parse_mount(const char *line, float m[9])
{
    const size_t start = strlen(HAND_IMU_LINE);
    if (strncmp(line, HAND_IMU_LINE, start) != 0) { return false; }
    const char *at = expect(line + start, '{');
    for (unsigned i = 0; i < 9U && at != NULL; i++) {
        char *end;
        m[i] = strtof(at, &end);
        at = end != at && isfinite(m[i]) ? expect(end, i < 8U ? ',' : '}') : NULL;
    }
    if (at == NULL || *skip_spaces(at) != '\0') { return false; }
    for (unsigned r = 0; r < 3U; r++) {         /* printed with 4 decimals: within 0.01 */
        for (unsigned s = r; s < 3U; s++) {
            const float dot = m[3U * r] * m[3U * s] + m[3U * r + 1U] * m[3U * s + 1U] + m[3U * r + 2U] * m[3U * s + 2U];
            if (fabsf(dot - (r == s ? 1.0f : 0.0f)) > 0.01f) { return false; }
        }
    }
    return true;
}

void hand_imu_set_mount(const float m[9], const char *from)
{
    for (unsigned i = 0; i < 9U; i++) { mount.axis[i / 3U][i % 3U] = m[i]; }
    mount_from = from;
}

bool hand_imu_key(char key)
{
    if (key == 'i' || key == 'I') {
        print("\nIMU: %s, mounting from %s\n", found ? lsm303_name(chip.chip) : "not found", mount_from);
        print_mount(false);
        hand_imu_print_status();
        return true;
    }
    if (key != 'z' && key != 'Z' && key != 't' && key != 'T') { return false; }
    key = (char)(key | 0x20);   /* lower case */
    if (!found) {
        print("\nIMU: no chip to calibrate\n");
    } else if (key == 't' && !level_saved) {
        print("\nIMU: press z first, with the palm down and level\n");
    } else {
        print("\nIMU: %s, hold still...\n", key == 'z' ? "palm down and level" : "fingers tilted up");
        capturing = key;
        captured = 0;
    }
    return true;
}

void hand_imu_poll(uint32_t now_ms)
{
    if (!found) {
        if (now_ms - last_look >= HAND_IMU_RETRY_MS) {
            last_look = now_ms;
            if (look()) {
                say_found();
                last_read = now_ms;
            }
        }
        return;
    }
    if (now_ms - last_read < HAND_IMU_PERIOD_MS) { return; }
    const float dt = (float)(now_ms - last_read);
    last_read = now_ms;

    int16_t raw[3];
    if (!lsm303_read(&chip, raw)) {
        if (++failures >= HAND_IMU_MAX_FAILURES) {
            found = false;
            capturing = 0;
            last_look = now_ms;
            print("IMU: stopped answering; roll and pitch are not sent. Looking again every %u s\n",
                  HAND_IMU_RETRY_MS / 1000U);
        }
        return;
    }
    failures = 0;
    for (unsigned k = 0; k < 3U; k++) { last_reading[k] = (float)raw[k]; }
    tilt_filter_update(&filter, last_reading, dt > 100.0f ? 100.0f : dt);

    if (capturing) {
        for (unsigned k = 0; k < 3U; k++) { capture[captured][k] = last_reading[k]; }
        if (++captured == HAND_IMU_CAPTURE_READS) { finish_capture(); }
    }
}

bool hand_imu_angles(tilt_angles_t *angles)
{
    return found && filter.started && tilt_angles(&mount, filter.up, angles);
}

bool hand_imu_capturing(void) { return capturing != 0; }

void hand_imu_print_status(void)
{
    tilt_angles_t a;
    if (!hand_imu_angles(&a)) {
        print("IMU: no reading\n");
        return;
    }
    char t[6][16];
    const float size = sqrtf(last_reading[0] * last_reading[0] + last_reading[1] * last_reading[1] +
                             last_reading[2] * last_reading[2]);
    print("IMU: roll %s, pitch %s degrees | up %s %s %s, %s g\n",
          a.roll_ok ? hand_imu_fixed(t[0], sizeof(t[0]), a.roll_deg, 0U) : "held (fingers too steep)",
          hand_imu_fixed(t[1], sizeof(t[1]), a.pitch_deg, 0U), hand_imu_fixed(t[2], sizeof(t[2]), filter.up[0], 2U),
          hand_imu_fixed(t[3], sizeof(t[3]), filter.up[1], 2U), hand_imu_fixed(t[4], sizeof(t[4]), filter.up[2], 2U),
          hand_imu_fixed(t[5], sizeof(t[5]), filter.g > 0.0f ? size / filter.g : 0.0f, 2U));
}
