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
static float last_reading[3];
static uint32_t last_read, last_look;
static unsigned failures;

static void (*on_calibrated)(const float mount[9]);
static int pose = -1;           /* the calibration pose being held (tilt_pose_t), or -1: not calibrating */
static float pose_up[TILT_POSES][3];
static bool capturing;          /* averaging the readings of that pose */
static unsigned captured;
static float capture[HAND_IMU_CAPTURE_READS][3];

static const char *const pose_text[TILT_POSES] = {
    "palm down and level",
    "fingers tilted up about 45 degrees (bend the wrist up, without turning the hand)",
    "fingers tilted down about 45 degrees (bend the wrist down, without turning the hand)",
    ("fingers level, the hand turned about 45 degrees so the thumb side goes up (for a right hand: the left "
     "side, clockwise as you look along your forearm)"),
};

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
    capturing = false;
    pose = -1;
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
    print("IMU keys: z = calibrate (%u poses, Enter at each); i = show the IMU\n", (unsigned)TILT_POSES);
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

static void prompt(void)
{
    print("Pose %d of %u: %s. Hold still and press Enter.\n", pose + 1, (unsigned)TILT_POSES, pose_text[pose]);
}

/* The chip axis label nearest to v (unit, chip axes), and the angle from it. */
static const char *nearest_label(const float v[3], float *off_deg)
{
    static const char *const labels[3][2] = { { "+x", "-x" }, { "+y", "-y" }, { "+z", "-z" } };
    unsigned best = 0;
    for (unsigned k = 1; k < 3U; k++) {
        if (fabsf(v[k]) > fabsf(v[best])) { best = k; }
    }
    const float c = fabsf(v[best]) > 1.0f ? 1.0f : fabsf(v[best]);
    *off_deg = acosf(c) * DEG_PER_RAD;
    return labels[best][v[best] < 0.0f ? 1 : 0];
}

static void calibrated(const tilt_fit_t *fit)
{
    char t[4][16];
    mount_from = "z (the poses)";
    print("IMU calibrated with %u poses: roll and pitch read 0 with the palm down and level. %s\n",
          (unsigned)TILT_POSES, config.save_text);
    print_mount(true);
    print("Poses: fingers up %s, fingers down %s, thumb side up %s degrees; they agree within %s degrees.\n",
          hand_imu_fixed(t[0], sizeof(t[0]), fit->tilt_deg[TILT_POSE_FINGERS_UP], 0U),
          hand_imu_fixed(t[1], sizeof(t[1]), fit->tilt_deg[TILT_POSE_FINGERS_DOWN], 0U),
          hand_imu_fixed(t[2], sizeof(t[2]), fit->tilt_deg[TILT_POSE_LEFT_UP], 0U),
          hand_imu_fixed(t[3], sizeof(t[3]), fit->off_deg, 0U));
    float off;
    const char *label = nearest_label(mount.axis[0], &off);
    print("The fingers point along the chip's %s label (%s degrees off it).\n", label,
          hand_imu_fixed(t[0], sizeof(t[0]), off, 0U));
    if (on_calibrated) {
        float m[9];
        for (unsigned i = 0; i < 9U; i++) { m[i] = mount.axis[i / 3U][i % 3U]; }
        on_calibrated(m);
    }
    tilt_mount_t assumed;
    tilt_mount_default(&assumed);
    const float *a = assumed.axis[0], *x = mount.axis[0];
    if (a[0] * x[0] + a[1] * x[1] + a[2] * x[2] < 0.7f) {
        print("(Without a calibration the glove assumes: " TILT_MOUNT_TEXT ". That is not how this chip "
              "sits: change TILT_FINGERS_X and TILT_FINGERS_Y in library/hand_tilt.h.)\n");
    }
}

static void finish_capture(void)
{
    float up[3], worst;
    capture_average(up, &worst);
    capturing = false;
    char t[2][16];
    if (worst > HAND_IMU_CAPTURE_DEG) {
        print("IMU: the hand moved (%s degrees); hold it still and press Enter again\n",
              hand_imu_fixed(t[0], sizeof(t[0]), worst, 0U));
        return;
    }
    for (unsigned k = 0; k < 3U; k++) { pose_up[pose][k] = up[k]; }
    tilt_mount_t fitted;
    tilt_fit_t fit;
    if (tilt_mount_fit((const float (*)[3])pose_up, (tilt_pose_t)pose, &fitted, &fit)) {
        if (pose == TILT_POSE_LEFT_UP) {
            mount = fitted;
            pose = -1;
            calibrated(&fit);
            return;
        }
        if (pose == TILT_POSE_LEVEL) { print("Pose 1 saved.\n"); }
        else { print("Pose %d saved: %s degrees from level.\n", pose + 1,
                     hand_imu_fixed(t[0], sizeof(t[0]), fit.tilt_deg[pose], 0U)); }
        pose++;
        prompt();
        return;
    }
    hand_imu_fixed(t[0], sizeof(t[0]), fit.off_deg, 0U);
    switch (fit.result) {
    case TILT_FIT_TOO_LITTLE:
        print("IMU: only %s degrees from level (at least %u); tilt further and press Enter\n",
              hand_imu_fixed(t[1], sizeof(t[1]), fit.tilt_deg[pose], 0U), (unsigned)TILT_MIN_TILT_DEG);
        break;
    case TILT_FIT_WRONG_WAY:
        if (pose == TILT_POSE_FINGERS_DOWN) {
            print("IMU: that did not tilt the fingers the other way from pose 2 (%s degrees off); point them "
                  "down and press Enter, or b to redo pose 2\n", t[0]);
        } else if (fit.off_deg > 135.0f) {
            print("IMU: that turned the other side up; turn the thumb side up and press Enter\n");
        } else {
            print("IMU: that tilted the fingers more than it turned the hand (%s degrees off); keep the fingers "
                  "level, turn the thumb side up and press Enter\n", t[0]);
        }
        break;
    case TILT_FIT_DISAGREE:
        print("IMU: the poses disagree by %s degrees (pose %d is furthest off; was the hand turned while "
              "tilting?). Press b to go back and redo poses, or z to start again\n", t[0], (int)fit.pose + 1);
        break;
    default:
        print("IMU: no reading; press Enter again\n");
        break;
    }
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

void hand_imu_on_calibrated(void (*calibrated)(const float mount[9])) { on_calibrated = calibrated; }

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
    if (key == 'z' || key == 'Z') {
        capturing = false;
        if (!found) {
            pose = -1;
            print("\nIMU: no chip to calibrate\n");
            return true;
        }
        print("\nIMU calibration, %u poses: hold each still and press Enter. b = back one pose, s = stop "
              "(keeps the mounting in use)\n", (unsigned)TILT_POSES);
        pose = TILT_POSE_LEVEL;
        prompt();
        return true;
    }
    if (pose < 0) { return false; }     /* Enter, b and s are the board's when not calibrating */
    if (key == '\r' || key == '\n') {
        if (!capturing) {
            print("IMU: hold still...\n");
            capturing = true;
            captured = 0;
        }
        return true;
    }
    if (key == 'b' || key == 'B') {
        capturing = false;
        if (pose > TILT_POSE_LEVEL) { pose--; }
        print("\nIMU: back to pose %d.\n", pose + 1);
        prompt();
        return true;
    }
    if (key == 's' || key == 'S') {
        capturing = false;
        pose = -1;
        print("\nIMU calibration stopped; still using the mounting from %s.\n", mount_from);
        return true;
    }
    return false;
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
            capturing = false;
            if (pose >= 0) { print("IMU calibration stopped.\n"); }
            pose = -1;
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

bool hand_imu_calibrating(void) { return pose >= 0; }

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
