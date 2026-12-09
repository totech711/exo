/* The glove IMU's board-independent part (library/hand_imu.c), on a simulated
   LSM303 whose reading follows a simulated hand: finding the chip (late, or
   after it drops out), the angles, calibrating a tilted chip with z alone and a
   crooked one with z and t, and the printed calibration line read back. */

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

    /* Keys: t needs z first; others are not the IMU's. */
    clear();
    assert(hand_imu_key('t') && printed("press z first") && !hand_imu_capturing());
    assert(!hand_imu_key('c') && !hand_imu_key('u') && !hand_imu_key('\r'));

    /* A chip mounted as the firmware expects (its +x label toward the wrist) but
       tilted 12 degrees: z alone, palm down and level, calibrates it, and prints
       the line to save. */
    mat3 tilt12;
    mounted(chip_in_hand);
    turn(1, 12.0, tilt12);
    multiply(chip_in_hand, tilt12, chip_in_hand);
    pose(25.0, 0.0, 0.0);
    run_ms(1500);
    assert(hand_imu_angles(&a) && fabs(a.pitch_deg) > 10.0);
    clear();
    assert(hand_imu_key('z'));
    run_ms(400);
    assert(printed("IMU calibrated: roll and pitch read 0 with the palm down and level. SAVE IT:\n"
                   "#define IMU_MOUNT { "));
    assert(printed("also tilt the fingers up about 45 degrees and press t"));
    const double flat_poses[][3] = { { 0, 30, 0 }, { 80, -20, 45 }, { -60, 10, -120 } };
    for (unsigned i = 0; i < 3U; i++) {
        pose(flat_poses[i][0], flat_poses[i][1], flat_poses[i][2]);
        run_ms(1500);
        expect(flat_poses[i][2], flat_poses[i][1], 1.0);
    }

    /* The chip mounted crooked: wrong until calibrated. */
    mat3 t;
    turn(2, 120.0, chip_in_hand);
    turn(0, 25.0, t);
    multiply(chip_in_hand, t, chip_in_hand);
    pose(40.0, 0.0, 0.0);
    run_ms(1500);
    assert(hand_imu_angles(&a) && (fabs(a.roll_deg) > 10.0 || fabs(a.pitch_deg) > 10.0));

    /* z, palm down and level: reads 0 from then on. */
    clear();
    assert(hand_imu_key('Z') && hand_imu_capturing() && printed("hold still"));
    run_ms(400);
    assert(!hand_imu_capturing() && printed("IMU calibrated: roll and pitch read 0"));
    expect(0.0, 0.0, 0.5);

    /* t with the fingers up 45 degrees (pointed elsewhere now): calibrated, the
       line to paste printed, and every pose reads right. */
    clear();
    pose(-30.0, 45.0, 0.0);
    run_ms(1000);
    assert(hand_imu_key('t'));
    run_ms(400);
    assert(printed("mounting calibrated (fingers tilted 45 degrees). SAVE IT:\n#define IMU_MOUNT { "));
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

    /* Too little tilt for t: refused, the mounting stays. (z alone takes the
       fingers' direction from the chip's mounting, so this is a chip mounted
       that way; a crooked one needs z and t together each time.) */
    clear();
    mounted(chip_in_hand);
    pose(0.0, 0.0, 0.0);
    run_ms(1000);
    assert(hand_imu_key('z'));
    run_ms(400);
    pose(0.0, 8.0, 0.0);
    run_ms(1000);
    assert(hand_imu_key('t'));
    run_ms(400);
    assert(printed("tilted only 8 degrees"));
    pose(0.0, 20.0, -40.0);
    run_ms(1500);
    expect(-40.0, 20.0, 1.0);

    /* The hand moves during a capture: refused. */
    clear();
    assert(hand_imu_key('z'));
    for (unsigned i = 0; i < 40U; i++) {
        pose(0.0, 0.0, (i & 1U) ? 15.0 : -15.0);
        run_ms(10);
    }
    assert(printed("the hand moved") && !hand_imu_capturing());

    /* i shows the mounting and the angles. */
    clear();
    assert(hand_imu_key('i') && printed("IMU: LSM303AGR") && printed("IMU mounting { ") && printed("IMU: roll"));
    assert(!printed("#define IMU_MOUNT"));     /* not saved again by the glove terminal */

    /* The chip stops answering: no angles, said once; found again later. */
    clear();
    present = false;
    run_ms(100);
    assert(!hand_imu_angles(&a) && printed("stopped answering"));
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

    /* A saved calibration with the fingers' direction backwards (z before
       December 9, 2026, when the firmware expected the +x label toward the
       fingers): tilting the fingers up reads down. z, palm down and level, fixes
       it, since it takes the fingers' direction from the chip's mounting. */
    clear();
    const hand_imu_config_t backwards = { { bus_write, bus_read, 0 }, board_print, identity,
                                          "calibration/imu/2026-12-09_08-00-00.h", "SAVE IT:" };
    mounted(chip_in_hand);
    pose(10.0, 30.0, 0.0);
    hand_imu_init(&backwards, now);
    run_ms(1500);
    assert(hand_imu_angles(&a) && a.pitch_deg < -25.0);
    pose(10.0, 0.0, 0.0);
    run_ms(1500);
    clear();
    assert(hand_imu_key('z'));
    run_ms(400);
    assert(printed("IMU calibrated: roll and pitch read 0") && printed("chip flat, its +x label toward the wrist"));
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

    puts("PASS: glove IMU module (found late and after dropping out, angles, z alone for a tilted chip, z and t "
         "for a crooked one, the printed line read back, refusals, built-in mounting, z fixing a backwards "
         "saved calibration)");
    return 0;
}
