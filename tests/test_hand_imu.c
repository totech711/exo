/* The glove IMU's board-independent part (library/hand_imu.c), on a simulated
   LSM303 whose reading follows a simulated hand: finding the chip (late, or
   after it drops out), the angles, the four-pose calibration (z, then Enter at
   each pose) and its refusals, and the printed calibration line read back. */

#include "library/hand_imu.h"

#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define RAD (3.14159265358979 / 180.0)

/* ---- What the board printed ---- */

static char out[8192];
static size_t out_len;

static void board_print(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    const int n = vsnprintf(out + out_len, sizeof(out) - out_len, format, args);
    va_end(args);
    if (n > 0) { out_len += (size_t)n < sizeof(out) - out_len ? (size_t)n : sizeof(out) - out_len - 1U; }
}

static bool printed(const char *text)
{
    const bool found = strstr(out, text) != NULL;
    return found;
}

static void clear(void) { out_len = 0; out[0] = '\0'; }

/* ---- A simulated LSM303AGR at 0x19 ---- */

static bool present = true;
static uint8_t regs[128];

static bool bus_write(void *context, uint8_t address, uint8_t reg, uint8_t value)
{
    (void)context;
    if (!present || address != 0x19U) { return false; }
    regs[reg & 0x7FU] = value;
    return true;
}

static bool bus_read(void *context, uint8_t address, uint8_t reg, uint8_t *data, unsigned count)
{
    (void)context;
    if (!present || address != 0x19U) { return false; }
    const bool increment = (reg & 0x80U) != 0U;
    reg &= 0x7FU;
    for (unsigned i = 0; i < count; i++) {
        const uint8_t r = (uint8_t)(reg + (increment ? i : 0U));
        data[i] = r == 0x0FU ? 0x33U : regs[r];
    }
    return true;
}

/* ---- The hand: chip axes (columns of chip) in the hand's axes ---- */

typedef double mat3[3][3];
static mat3 chip_in_hand;

static void turn(int axis, double degrees, mat3 m)
{
    const double c = cos(degrees * RAD), s = sin(degrees * RAD);
    memset(m, 0, sizeof(mat3));
    const int a = (axis + 1) % 3, b = (axis + 2) % 3;
    m[axis][axis] = 1.0;
    m[a][a] = c; m[a][b] = -s;
    m[b][a] = s; m[b][b] = c;
}

/* The chip mounted as library/hand_tilt.h says, exactly flat. */
static void mounted(mat3 m) { turn(2, -atan2(TILT_FINGERS_Y, TILT_FINGERS_X) / RAD, m); }

static void multiply(mat3 a, mat3 b, mat3 result)
{
    mat3 t;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            t[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
    memcpy(result, t, sizeof(t));
}

/* The chip's reading for the hand pointed heading, fingers pitch up, turned roll
   (+ = left side up), as library/hand_tilt.h defines them; 1 g = 16000 counts. */
static void pose(double heading, double pitch, double roll)
{
    const double ch = cos(heading * RAD), sh = sin(heading * RAD), cp = cos(pitch * RAD), sp = sin(pitch * RAD);
    const double cr = cos(roll * RAD), sr = sin(roll * RAD);
    const double x[3] = { cp * ch, cp * sh, sp }, y0[3] = { -sh, ch, 0.0 }, z0[3] = { -sp * ch, -sp * sh, cp };
    mat3 hand, chip;
    for (int i = 0; i < 3; i++) {
        hand[i][0] = x[i];
        hand[i][1] = cr * y0[i] + sr * z0[i];
        hand[i][2] = -sr * y0[i] + cr * z0[i];
    }
    multiply(hand, chip_in_hand, chip);
    for (int i = 0; i < 3; i++) {
        const int16_t counts = (int16_t)lround(16000.0 * chip[2][i]);   /* world up in the chip's axes */
        regs[0x28 + 2 * i] = (uint8_t)((uint16_t)counts & 0xFFU);
        regs[0x29 + 2 * i] = (uint8_t)((uint16_t)counts >> 8);
    }
}

static uint32_t now;

static void run_ms(uint32_t ms)
{
    for (uint32_t end = now + ms; now < end; now++) { hand_imu_poll(now); }
}

/* Holds the hand in a pose and presses Enter (CR LF: the LF comes while the
   pose is captured, and is ignored); the pose takes 0.3 s. */
static void hold(double heading, double pitch, double roll)
{
    pose(heading, pitch, roll);
    run_ms(200);
    assert(hand_imu_key('\r') && hand_imu_key('\n'));
    run_ms(400);
}

static void expect(double roll, double pitch, double within)
{
    tilt_angles_t a;
    assert(hand_imu_angles(&a) && a.roll_ok);
    if (fabs(a.roll_deg - roll) > within || fabs(a.pitch_deg - pitch) > within) {
        printf("expected roll %.1f pitch %.1f, got %.1f %.1f\n", roll, pitch, a.roll_deg, a.pitch_deg);
        assert(0);
    }
}

int main(void)
{
    const hand_imu_config_t config = { { bus_write, bus_read, 0 }, board_print, 0, "unused", "SAVE IT:" };
    mounted(chip_in_hand);
    tilt_angles_t a;

    /* No chip at first: said so, no angles; it is found within 2 s of appearing. */
    present = false;
    hand_imu_init(&config, now);
    assert(printed("no LSM303 found") && printed("IMU keys: z") && printed("the default"));
    run_ms(500);
    assert(!hand_imu_angles(&a));
    clear();
    present = true;
    pose(0.0, 0.0, 30.0);
    run_ms(2100);
    assert(printed("found LSM303AGR at 0x19"));
    expect(30.0, 0.0, 0.5);
    assert(regs[0x20] == 0x57U && regs[0x23] == 0x88U);

    /* Keys: Enter, b and s are the board's until z; t and others never the IMU's. */
    clear();
    assert(!hand_imu_key('\r') && !hand_imu_key('b') && !hand_imu_key('s') && !hand_imu_key('t'));
    assert(!hand_imu_key('c') && !hand_imu_key('u') && !hand_imu_calibrating() && out_len == 0U);

    /* The chip mounted crooked: wrong until calibrated. */
    mat3 t;
    turn(2, 120.0, chip_in_hand);
    turn(0, 25.0, t);
    multiply(chip_in_hand, t, chip_in_hand);
    pose(40.0, 0.0, 0.0);
    run_ms(1500);
    assert(hand_imu_angles(&a) && (fabs(a.roll_deg) > 10.0 || fabs(a.pitch_deg) > 10.0));

    /* z: four poses, Enter at each, the hand pointed elsewhere each time, each
       said as saved. Then the line to save, how the poses agree, where the
       fingers point on the chip, and every pose reads right. */
    clear();
    assert(hand_imu_key('Z') && hand_imu_calibrating() && printed("Pose 1 of 4: palm down and level."));
    hold(40.0, 0.0, 0.0);
    assert(printed("Pose 1 saved.\nPose 2 of 4: fingers tilted up about 45 degrees"));
    hold(-30.0, 45.0, 0.0);
    assert(printed("Pose 2 saved: 45 degrees from level.\nPose 3 of 4: fingers tilted down"));
    hold(10.0, -35.0, 0.0);
    assert(printed("Pose 3 saved: 35 degrees from level.\nPose 4 of 4: fingers level, the hand turned"));
    assert(hand_imu_calibrating());
    hold(70.0, 0.0, 40.0);
    assert(!hand_imu_calibrating());
    assert(printed("IMU calibrated with 4 poses: roll and pitch read 0 with the palm down and level. SAVE IT:\n"
                   "#define IMU_MOUNT { "));
    assert(printed("Poses: fingers up 45, fingers down 35, thumb side up 40 degrees; they agree within 0 degrees.\n"));
    assert(printed("The fingers point along the chip's") && printed("change TILT_FINGERS_X"));
    const double poses[][3] = { { 0, 20, -40 }, { 90, -30, 60 }, { -120, 50, 150 }, { 10, 0, -170 } };
    for (unsigned i = 0; i < 4U; i++) {
        pose(poses[i][0], poses[i][1], poses[i][2]);
        run_ms(1500);
        expect(poses[i][2], poses[i][1], 1.0);
    }

    /* The printed line reads back as the same mounting (as the glove terminal
       sends a saved one): after the flat default spoils it, setting it makes
       every pose right again. Lines that are not a mounting are refused. */
    char line[200];
    const char *start = strstr(out, "#define IMU_MOUNT { ");
    const char *end = strchr(start, '\n');
    memcpy(line, start, (size_t)(end - start));
    line[end - start] = '\0';
    float saved[9];
    assert(hand_imu_parse_mount(line, saved));
    pose(0.0, 0.0, 0.0);
    run_ms(1000);
    const float flat[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    hand_imu_set_mount(flat, "a test");
    pose(0.0, 20.0, -40.0);
    run_ms(1500);
    assert(hand_imu_angles(&a) && (fabs(a.roll_deg + 40.0) > 5.0 || fabs(a.pitch_deg - 20.0) > 5.0));
    hand_imu_set_mount(saved, "a test");
    for (unsigned i = 0; i < 4U; i++) {
        pose(poses[i][0], poses[i][1], poses[i][2]);
        run_ms(1500);
        expect(poses[i][2], poses[i][1], 1.0);
    }
    float bad[9];
    assert(hand_imu_parse_mount("#define IMU_MOUNT { 1, 0, 0, 0, 1, 0, 0, 0, 1 }  ", bad));
    assert(!hand_imu_parse_mount("#define IMU_MOUNT { 1, 0, 0, 0, 1, 0, 0, 0 }", bad));          /* 8 */
    assert(!hand_imu_parse_mount("#define IMU_MOUNT { 1, 0, 0, 0, 1, 0, 0, 0, 1, 0 }", bad));    /* 10 */
    assert(!hand_imu_parse_mount("#define IMU_MOUNT { 1, 0, 0, 1, 0, 0, 0, 0, 1 }", bad));       /* rows alike */
    assert(!hand_imu_parse_mount("#define IMU_MOUNT { 2, 0, 0, 0, 1, 0, 0, 0, 1 }", bad));       /* not unit */
    assert(!hand_imu_parse_mount("#define IMU_MOUNT { 1, 0, 0, 0, 1, x, 0, 0, 1 }", bad));
    assert(!hand_imu_parse_mount("#define FLEX_CALIBRATION { 1, 0, 0, 0, 1, 0, 0, 0, 1 }", bad));
    assert(!hand_imu_parse_mount("#define IMU_MOUNT { 1, 0, 0, 0, 1, 0, 0, 0, 1 } extra", bad));

    /* Refusals: each pose is checked as it is held, and the calibration stays at
       that pose. */
    clear();
    assert(hand_imu_key('z'));
    hold(0.0, 0.0, 0.0);
    hold(0.0, 8.0, 0.0);
    assert(printed("IMU: only 8 degrees from level (at least 15); tilt further and press Enter\n"));
    hold(0.0, 40.0, 0.0);
    assert(printed("Pose 2 saved: 40 degrees from level."));
    hold(0.0, 30.0, 0.0);                       /* up again */
    assert(printed("IMU: that did not tilt the fingers the other way from pose 2"));
    hold(0.0, -30.0, 0.0);
    assert(printed("Pose 3 saved: 30 degrees from level."));
    hold(0.0, 0.0, -40.0);                      /* the other side up */
    assert(printed("IMU: that turned the other side up; turn the thumb side up and press Enter\n"));
    hold(0.0, 30.0, 0.0);                       /* tilted, not turned */
    assert(printed("IMU: that tilted the fingers more than it turned the hand (90 degrees off)"));
    hold(0.0, 30.0, 40.0);                      /* tilted and turned */
    assert(printed("IMU: the poses disagree by 28 degrees (pose 4 is furthest off;"));
    assert(hand_imu_calibrating() && !printed("IMU calibrated"));

    /* b goes back a pose, and not before the first; the hand moving during a
       capture is refused. */
    clear();
    assert(hand_imu_key('b') && printed("IMU: back to pose 3.\nPose 3 of 4"));
    assert(hand_imu_key('B') && hand_imu_key('b') && hand_imu_key('b') && printed("IMU: back to pose 1.\nPose 1"));
    clear();
    assert(hand_imu_key('\r'));
    for (unsigned i = 0; i < 40U; i++) {
        pose(0.0, 0.0, (i & 1U) ? 15.0 : -15.0);
        run_ms(10);
    }
    assert(printed("the hand moved") && printed("press Enter again") && hand_imu_calibrating());

    /* s stops: the mounting in use stays, and Enter is the board's again. */
    clear();
    assert(hand_imu_key('s') && printed("IMU calibration stopped; still using the mounting from a test.\n"));
    assert(!hand_imu_calibrating() && !hand_imu_key('\r'));
    pose(0.0, 20.0, -40.0);
    run_ms(1500);
    expect(-40.0, 20.0, 1.0);

    /* i shows the mounting and the angles. */
    clear();
    assert(hand_imu_key('i') && printed("IMU: LSM303AGR") && printed("IMU mounting { ") && printed("IMU: roll"));
    assert(!printed("#define IMU_MOUNT"));     /* not saved again by the glove terminal */

    /* The chip stops answering during a calibration: no angles, said once, the
       calibration stopped; z says there is no chip; found again later. */
    clear();
    assert(hand_imu_key('z') && hand_imu_calibrating());
    present = false;
    run_ms(100);
    assert(!hand_imu_angles(&a) && printed("stopped answering") && printed("IMU calibration stopped.\n"));
    assert(!hand_imu_calibrating() && hand_imu_key('z') && printed("no chip to calibrate") && !hand_imu_calibrating());
    present = true;
    run_ms(2100);
    assert(printed("found LSM303AGR"));
    run_ms(1000);
    assert(hand_imu_angles(&a));

    /* A built-in mounting (IMU_MOUNT) is used from the start. */
    clear();
    const float identity[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    const hand_imu_config_t built_in = { { bus_write, bus_read, 0 }, board_print, identity,
                                         "calibration/imu/2026-12-09_10-00-00.h", "SAVE IT:" };
    turn(0, 0.0, chip_in_hand);
    pose(0.0, -25.0, 70.0);
    hand_imu_init(&built_in, now);
    assert(printed("IMU mounting: calibration/imu/2026-12-09_10-00-00.h\n"));
    run_ms(1500);
    expect(70.0, -25.0, 1.0);

    /* The user's chip (+x label toward the wrist, tilted about 20 degrees) with
       a saved calibration whose fingers' direction is backwards (z alone before
       December 9, 2026 took the +x label as the fingers): tilting the fingers up
       reads down. The four poses fix it, and say the fingers are along -x. */
    clear();
    const hand_imu_config_t backwards = { { bus_write, bus_read, 0 }, board_print, identity,
                                          "calibration/imu/2026-12-09_08-00-00.h", "SAVE IT:" };
    mat3 users;
    turn(2, 180.0, chip_in_hand);
    turn(0, 12.0, users);
    multiply(chip_in_hand, users, chip_in_hand);
    turn(1, -16.0, users);
    multiply(chip_in_hand, users, chip_in_hand);
    pose(10.0, 0.0, 0.0);
    hand_imu_init(&backwards, now);
    run_ms(1500);
    assert(hand_imu_angles(&a));
    const float level_pitch = a.pitch_deg;
    pose(10.0, 30.0, 0.0);
    run_ms(1500);
    assert(hand_imu_angles(&a) && a.pitch_deg - level_pitch < -20.0);   /* up reads down */
    clear();
    assert(hand_imu_key('z'));
    hold(10.0, 0.0, 0.0);
    hold(10.0, 40.0, 0.0);
    hold(10.0, -40.0, 0.0);
    hold(10.0, 0.0, 45.0);
    assert(printed("IMU calibrated with 4 poses") && printed("The fingers point along the chip's -x label ("));
    assert(!printed("TILT_FINGERS_X"));        /* as the firmware assumes without a calibration */
    const double fixed_poses[][3] = { { 0, 30, 0 }, { 45, -20, 40 }, { -90, 15, -60 } };
    for (unsigned i = 0; i < 3U; i++) {
        pose(fixed_poses[i][0], fixed_poses[i][1], fixed_poses[i][2]);
        run_ms(1500);
        expect(fixed_poses[i][2], fixed_poses[i][1], 1.0);
    }

    char text[16];
    assert(strcmp(hand_imu_fixed(text, sizeof(text), -0.04f, 1U), "-0.0") == 0 || strcmp(text, "0.0") == 0);
    assert(strcmp(hand_imu_fixed(text, sizeof(text), -12.345f, 2U), "-12.35") == 0 ||
           strcmp(text, "-12.34") == 0);
    assert(strcmp(hand_imu_fixed(text, sizeof(text), 7.0f, 0U), "7") == 0);

    puts("PASS: glove IMU module (found late and after dropping out, angles, the four-pose calibration for a "
         "crooked chip, the printed line read back, refusals, b and s, built-in mounting, the user's chip fixed "
         "from a backwards saved calibration)");
    return 0;
}
