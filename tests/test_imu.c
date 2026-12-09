/* The glove IMU without hardware: the LSM303 driver on a simulated I2C bus, and
   the hand's roll and pitch from gravity (library/hand_tilt.c) for a hand turned,
   tilted and pointed any way, with the chip mounted any way. */

#include "library/lsm303.h"
#include "library/hand_tilt.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define RAD (3.14159265358979 / 180.0)

/* ---- A simulated LSM303 on the bus ---- */

typedef struct {
    uint8_t address;        /* 0: none on the bus */
    int who_am_i;           /* -1: no WHO_AM_I register (DLHC reads 0) */
    bool msb_increment;     /* the sub-address MSB makes it read registers in a row */
    bool keeps_settings;
    bool answers;           /* false: stops acknowledging */
    uint8_t reg[128];
} fake_t;

static bool fake_write(void *context, uint8_t address, uint8_t reg, uint8_t value)
{
    fake_t *f = context;
    if (f->address == 0U || address != f->address || !f->answers) { return false; }
    if (f->keeps_settings) { f->reg[reg & 0x7FU] = value; }
    return true;
}

static bool fake_read(void *context, uint8_t address, uint8_t reg, uint8_t *data, unsigned count)
{
    fake_t *f = context;
    if (f->address == 0U || address != f->address || !f->answers) { return false; }
    bool increment = !f->msb_increment;     /* the C always moves on */
    if (f->msb_increment) {
        increment = (reg & 0x80U) != 0U;
        reg &= 0x7FU;
    } else if (reg & 0x80U) {
        memset(data, 0, count);             /* no such register */
        return true;
    }
    for (unsigned i = 0; i < count; i++) {
        const uint8_t r = (uint8_t)(reg + (increment ? i : 0U));
        data[i] = (r == 0x0FU) ? (uint8_t)(f->who_am_i < 0 ? 0 : f->who_am_i) : f->reg[r & 0x7FU];
    }
    return true;
}

static fake_t chip_at(uint8_t address, int who_am_i, bool msb_increment)
{
    fake_t f;
    memset(&f, 0, sizeof(f));
    f.address = address;
    f.who_am_i = who_am_i;
    f.msb_increment = msb_increment;
    f.keeps_settings = true;
    f.answers = true;
    /* A reading of x 100, y -200, z 16384 */
    const int16_t xyz[3] = { 100, -200, 16384 };
    for (unsigned i = 0; i < 3U; i++) {
        f.reg[0x28U + 2U * i] = (uint8_t)((uint16_t)xyz[i] & 0xFFU);
        f.reg[0x29U + 2U * i] = (uint8_t)((uint16_t)xyz[i] >> 8);
    }
    return f;
}

static void expect_chip(fake_t f, lsm303_chip_t chip, const char *name)
{
    const lsm303_bus_t bus = { fake_write, fake_read, &f };
    lsm303_t dev;
    assert(lsm303_init(&dev, &bus) && dev.chip == chip && dev.address == f.address);
    assert(strcmp(lsm303_name(dev.chip), name) == 0);
    int16_t xyz[3];
    assert(lsm303_read(&dev, xyz) && xyz[0] == 100 && xyz[1] == -200 && xyz[2] == 16384);
    /* 100 readings a second, +-2 g, each chip its own way */
    if (chip == LSM303_DLHC || chip == LSM303_AGR) { assert(f.reg[0x20] == 0x57U && f.reg[0x23] == 0x88U); }
    if (chip == LSM303_D) { assert(f.reg[0x20] == 0x6FU && f.reg[0x21] == 0x00U); }
    if (chip == LSM303_C) { assert(f.reg[0x20] == 0x3FU && f.reg[0x23] == 0x04U); }
    /* It stops answering: the reading fails. */
    f.answers = false;
    assert(!lsm303_read(&dev, xyz));
}

static void test_driver(void)
{
    expect_chip(chip_at(0x19U, 0x33, true), LSM303_AGR, "LSM303AGR");
    expect_chip(chip_at(0x19U, -1, true), LSM303_DLHC, "LSM303DLHC");
    expect_chip(chip_at(0x1EU, 0x49, true), LSM303_D, "LSM303D");
    expect_chip(chip_at(0x1DU, 0x49, true), LSM303_D, "LSM303D");
    expect_chip(chip_at(0x1DU, 0x41, false), LSM303_C, "LSM303C");

    lsm303_t dev;
    int16_t xyz[3];
    fake_t none = chip_at(0U, 0, true);
    lsm303_bus_t bus = { fake_write, fake_read, &none };
    assert(!lsm303_init(&dev, &bus) && dev.chip == LSM303_NONE && !lsm303_read(&dev, xyz));
    assert(strcmp(lsm303_name(LSM303_NONE), "none") == 0);

    fake_t other = chip_at(0x1DU, 0x68, true);     /* something else at 0x1D */
    bus.context = &other;
    assert(!lsm303_init(&dev, &bus) && dev.chip == LSM303_NONE);

    fake_t forgetful = chip_at(0x19U, 0x33, true);  /* does not keep its settings */
    forgetful.keeps_settings = false;
    bus.context = &forgetful;
    assert(!lsm303_init(&dev, &bus) && dev.chip == LSM303_NONE);
    puts("  LSM303AGR, DLHC, D (both addresses), C found and read; none, another chip, one that forgets: not used");
}

/* ---- The hand in the world ---- */

typedef double mat3[3][3];      /* columns: axes */

/* The hand's x, y, z axes in the world (x forward, y left, z up): pointed
   heading degrees left of forward, fingers pitch up, then turned roll about the
   fingers (+ = left side up), like the arm's servo 3 then servo 2. */
static void hand_axes(double heading, double pitch, double roll, mat3 h)
{
    const double ch = cos(heading * RAD), sh = sin(heading * RAD);
    const double cp = cos(pitch * RAD), sp = sin(pitch * RAD);
    const double cr = cos(roll * RAD), sr = sin(roll * RAD);
    const double x[3] = { cp * ch, cp * sh, sp };
    const double y0[3] = { -sh, ch, 0.0 };
    const double z0[3] = { -sp * ch, -sp * sh, cp };
    for (int i = 0; i < 3; i++) {
        h[i][0] = x[i];
        h[i][1] = cr * y0[i] + sr * z0[i];
        h[i][2] = -sr * y0[i] + cr * z0[i];
    }
}

/* A turn of degrees about axis (0 x, 1 y, 2 z). */
static void turn(int axis, double degrees, mat3 m)
{
    const double c = cos(degrees * RAD), s = sin(degrees * RAD);
    memset(m, 0, sizeof(mat3));
    const int a = (axis + 1) % 3, b = (axis + 2) % 3;
    m[axis][axis] = 1.0;
    m[a][a] = c; m[a][b] = -s;
    m[b][a] = s; m[b][b] = c;
}

/* The chip mounted as library/hand_tilt.h says, exactly flat (columns: its axes
   in the hand's). */
static void mounted(mat3 m) { turn(2, -atan2(TILT_FINGERS_Y, TILT_FINGERS_X) / RAD, m); }

static void multiply(mat3 a, mat3 b, mat3 out)
{
    mat3 t;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            t[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
    memcpy(out, t, sizeof(t));
}

/* The chip's reading (counts, 1 g = g) for the hand in that pose, the chip's
   axes in the hand's axes being mount (columns), plus an acceleration (world, g). */
static void reading(mat3 mount, double heading, double pitch, double roll, const double accel[3], double g,
                    float out[3])
{
    mat3 h, chip;
    hand_axes(heading, pitch, roll, h);
    multiply(h, mount, chip);   /* chip axes in the world */
    const double up[3] = { accel[0], accel[1], 1.0 + accel[2] };
    for (int i = 0; i < 3; i++) {
        out[i] = (float)(g * (chip[0][i] * up[0] + chip[1][i] * up[1] + chip[2][i] * up[2]));
    }
}

static const double still[3] = { 0.0, 0.0, 0.0 };

static double wrap(double d) { return d - 360.0 * floor((d + 180.0) / 360.0); }

/* Largest roll and pitch errors over poses all over the range. Uncalibrated
   (exact false), a pose may read too steep to give a roll; it is skipped. */
static void sweep(const tilt_mount_t *m, mat3 chip, bool exact, double *roll_worst, double *pitch_worst)
{
    *roll_worst = *pitch_worst = 0.0;
    for (double heading = -120.0; heading <= 120.0; heading += 60.0) {
        for (double pitch = -60.0; pitch <= 60.0; pitch += 15.0) {
            for (double roll = -170.0; roll <= 170.0; roll += 17.0) {
                float r[3];
                reading(chip, heading, pitch, roll, still, 1000.0, r);
                tilt_angles_t a;
                assert(tilt_angles(m, r, &a) && (a.roll_ok || !exact));
                if (a.roll_ok) { *roll_worst = fmax(*roll_worst, fabs(wrap(a.roll_deg - roll))); }
                *pitch_worst = fmax(*pitch_worst, fabs(a.pitch_deg - pitch));
            }
        }
    }
}

static void test_angles(void)
{
    mat3 flat;
    mounted(flat);
    tilt_mount_t m;
    tilt_mount_default(&m);
    double rw, pw;

    /* The chip as the default expects: exact, wherever the hand points. */
    sweep(&m, flat, true, &rw, &pw);
    assert(rw < 0.01 && pw < 0.01);

    /* Signs: the left side up is + roll, so up leans toward the chip's y (the
       arm turns servo 2 the other way); fingers up is + pitch. */
    float r[3];
    tilt_angles_t a;
    reading(flat, 0.0, 0.0, 30.0, still, 1000.0, r);
    const float left = -TILT_FINGERS_Y * r[0] + TILT_FINGERS_X * r[1];      /* the hand's y in the chip */
    assert(left > 0.0f && tilt_angles(&m, r, &a) && fabs(a.roll_deg - 30.0) < 0.01 && fabs(a.pitch_deg) < 0.01);
    reading(flat, 0.0, 20.0, 0.0, still, 1000.0, r);
    assert(TILT_FINGERS_X * r[0] + TILT_FINGERS_Y * r[1] > 0.0f && tilt_angles(&m, r, &a) && fabs(a.pitch_deg - 20.0) < 0.01 && fabs(a.roll_deg) < 0.01);

    /* Fingers near straight up: the roll cannot be told. */
    reading(flat, 0.0, 80.0, 40.0, still, 1000.0, r);
    assert(tilt_angles(&m, r, &a) && !a.roll_ok && fabs(a.pitch_deg - 80.0) < 0.01);
    reading(flat, 0.0, 65.0, 40.0, still, 1000.0, r);
    assert(tilt_angles(&m, r, &a) && a.roll_ok && fabs(a.roll_deg - 40.0) < 0.01);
    const float zero[3] = { 0.0f, 0.0f, 0.0f };
    assert(!tilt_angles(&m, zero, &a));
    printf("  chip mounted as expected: roll %.3f, pitch %.3f degrees at most, any heading\n", rw, pw);

    /* The chip mounted crooked: wrong without calibration, exact after the four
       poses, even with the heading changed between them and the tilts uneven. */
    mat3 crooked, t;
    turn(2, -50.0, crooked);
    turn(0, 30.0, t);
    multiply(crooked, t, crooked);
    turn(1, 15.0, t);
    multiply(crooked, t, crooked);
    sweep(&m, crooked, false, &rw, &pw);
    assert(rw > 20.0);
    printf("  chip mounted crooked, not calibrated: roll off by up to %.0f degrees\n", rw);
    float up[TILT_POSES][3];
    reading(crooked, 20.0, 0.0, 0.0, still, 1000.0, up[TILT_POSE_LEVEL]);
    reading(crooked, -10.0, 45.0, 0.0, still, 1000.0, up[TILT_POSE_FINGERS_UP]);
    reading(crooked, 60.0, -30.0, 0.0, still, 1000.0, up[TILT_POSE_FINGERS_DOWN]);
    reading(crooked, 0.0, 0.0, 40.0, still, 1000.0, up[TILT_POSE_LEFT_UP]);
    tilt_mount_t cal = m;
    tilt_fit_t fit;
    /* Checked pose by pose: the mounting is set only after the last. */
    for (int p = TILT_POSE_LEVEL; p < TILT_POSE_LEFT_UP; p++) {
        assert(tilt_mount_fit((const float (*)[3])up, (tilt_pose_t)p, &cal, &fit) && fit.result == TILT_FIT_OK);
        assert(memcmp(&cal, &m, sizeof(cal)) == 0);
    }
    assert(tilt_mount_fit((const float (*)[3])up, TILT_POSE_LEFT_UP, &cal, &fit));
    assert(fabs(fit.tilt_deg[TILT_POSE_FINGERS_UP] - 45.0) < 0.01 && fabs(fit.tilt_deg[TILT_POSE_FINGERS_DOWN] - 30.0) < 0.01);
    assert(fabs(fit.tilt_deg[TILT_POSE_LEFT_UP] - 40.0) < 0.01 && fit.off_deg < 0.1);
    sweep(&cal, crooked, true, &rw, &pw);
    assert(rw < 0.01 && pw < 0.01);

    /* The user's chip (December 9, 2026): +x label toward the wrist, tilted 20
       degrees. The poses find it whatever the labels say. */
    mat3 users;
    turn(2, 180.0, users);
    turn(0, 12.0, t);
    multiply(users, t, users);
    turn(1, -16.0, t);
    multiply(users, t, users);
    reading(users, 0.0, 0.0, 0.0, still, 1000.0, up[TILT_POSE_LEVEL]);
    reading(users, 0.0, 40.0, 0.0, still, 1000.0, up[TILT_POSE_FINGERS_UP]);
    reading(users, 0.0, -40.0, 0.0, still, 1000.0, up[TILT_POSE_FINGERS_DOWN]);
    reading(users, 0.0, 0.0, 45.0, still, 1000.0, up[TILT_POSE_LEFT_UP]);
    assert(tilt_mount_fit((const float (*)[3])up, TILT_POSE_LEFT_UP, &cal, &fit));
    assert(cal.axis[0][0] < -0.9f);     /* the fingers along the chip's -x */
    sweep(&cal, users, true, &rw, &pw);
    assert(rw < 0.01 && pw < 0.01);

    /* Each pose turned or tilted 6 degrees off by mistake: averaged, the angles
       stay within a few degrees. */
    reading(crooked, 20.0, 0.0, 0.0, still, 1000.0, up[TILT_POSE_LEVEL]);
    reading(crooked, 0.0, 45.0, 6.0, still, 1000.0, up[TILT_POSE_FINGERS_UP]);
    reading(crooked, 0.0, -40.0, -6.0, still, 1000.0, up[TILT_POSE_FINGERS_DOWN]);
    reading(crooked, 0.0, 6.0, 40.0, still, 1000.0, up[TILT_POSE_LEFT_UP]);
    assert(tilt_mount_fit((const float (*)[3])up, TILT_POSE_LEFT_UP, &cal, &fit) && fit.off_deg < 15.0);
    sweep(&cal, crooked, true, &rw, &pw);
    assert(rw < 8.0 && pw < 5.0);
    printf("  calibrated with 4 poses: exact; with each pose 6 degrees off: roll %.1f, pitch %.1f at most "
           "(poses agree within %.0f)\n", rw, pw, fit.off_deg);

    /* Refused: too little tilt, the wrong way, or poses that disagree. */
    reading(crooked, 0.0, 10.0, 0.0, still, 1000.0, up[TILT_POSE_FINGERS_UP]);
    assert(!tilt_mount_fit((const float (*)[3])up, TILT_POSE_FINGERS_UP, &cal, &fit));
    assert(fit.result == TILT_FIT_TOO_LITTLE && fit.pose == TILT_POSE_FINGERS_UP &&
           fabs(fit.tilt_deg[TILT_POSE_FINGERS_UP] - 10.0) < 0.01);
    reading(crooked, 0.0, 45.0, 0.0, still, 1000.0, up[TILT_POSE_FINGERS_UP]);
    reading(crooked, 0.0, 30.0, 0.0, still, 1000.0, up[TILT_POSE_FINGERS_DOWN]);        /* up again */
    assert(!tilt_mount_fit((const float (*)[3])up, TILT_POSE_FINGERS_DOWN, &cal, &fit));
    assert(fit.result == TILT_FIT_WRONG_WAY && fit.pose == TILT_POSE_FINGERS_DOWN && fit.off_deg > 170.0);
    reading(crooked, 0.0, -30.0, 0.0, still, 1000.0, up[TILT_POSE_FINGERS_DOWN]);
    reading(crooked, 0.0, 0.0, -40.0, still, 1000.0, up[TILT_POSE_LEFT_UP]);            /* the right side up */
    assert(!tilt_mount_fit((const float (*)[3])up, TILT_POSE_LEFT_UP, &cal, &fit));
    assert(fit.result == TILT_FIT_WRONG_WAY && fit.pose == TILT_POSE_LEFT_UP && fit.off_deg > 170.0);
    reading(crooked, 0.0, 30.0, 0.0, still, 1000.0, up[TILT_POSE_LEFT_UP]);             /* tilted, not turned */
    assert(!tilt_mount_fit((const float (*)[3])up, TILT_POSE_LEFT_UP, &cal, &fit));
    assert(fit.result == TILT_FIT_WRONG_WAY && fabs(fit.off_deg - 90.0) < 0.01);
    reading(crooked, 0.0, 30.0, 40.0, still, 1000.0, up[TILT_POSE_LEFT_UP]);            /* both */
    assert(!tilt_mount_fit((const float (*)[3])up, TILT_POSE_LEFT_UP, &cal, &fit));
    assert(fit.result == TILT_FIT_DISAGREE && fit.pose == TILT_POSE_LEFT_UP && fit.off_deg > TILT_FIT_MAX_DEG);
    printf("  refused: 10 degrees of tilt, fingers up twice, the other side up, a tilt for the turn, "
           "a pose %.0f degrees off\n", fit.off_deg);
    const float none[TILT_POSES][3] = { { 0 } };
    assert(!tilt_mount_fit(none, TILT_POSE_LEVEL, &cal, &fit) && fit.result == TILT_FIT_NO_READING);
}

static void test_filter(void)
{
    mat3 flat;
    mounted(flat);
    tilt_mount_t m;
    tilt_mount_default(&m);
    tilt_filter_t f;
    tilt_filter_init(&f);
    float r[3];
    tilt_angles_t a;

    /* Still: settles on the reading; the first one starts it. */
    reading(flat, 0.0, 0.0, 0.0, still, 1000.0, r);
    tilt_filter_update(&f, r, 10.0f);
    assert(f.started && fabsf(f.g - 1000.0f) < 0.01f);
    assert(tilt_angles(&m, f.up, &a) && fabs(a.roll_deg) < 0.01);

    /* A quick turn to 60 degrees: about two thirds there after one time
       constant (150 ms), there within 1 degree after a second. */
    double at_150 = 0.0;
    for (int ms = 10; ms <= 1000; ms += 10) {
        reading(flat, 0.0, 0.0, 60.0, still, 1000.0, r);
        tilt_filter_update(&f, r, 10.0f);
        if (ms == 150) { assert(tilt_angles(&m, f.up, &a)); at_150 = a.roll_deg; }
    }
    assert(at_150 > 30.0 && at_150 < 45.0);
    assert(tilt_angles(&m, f.up, &a) && fabs(a.roll_deg - 60.0) < 1.0);

    /* Moving the hand sideways at 0.8 g for 0.3 s: not gravity, ignored. */
    const double shove[3] = { 0.0, 0.8, 0.0 };
    for (int ms = 0; ms < 300; ms += 10) {
        reading(flat, 0.0, 0.0, 60.0, shove, 1000.0, r);
        tilt_filter_update(&f, r, 10.0f);
    }
    assert(tilt_angles(&m, f.up, &a) && fabs(a.roll_deg - 60.0) < 1.0);

    /* A brisk 10 cm move sideways in 0.5 s, speeding up then slowing down (up
       to 0.26 g). Sideways the reading's size hardly changes (3 %), so it cannot
       be told from a turn and is not ignored; only the smoothing helps, about
       halving it. No gyro, so slow moves are best. */
    double worst = 0.0, raw_worst = 0.0;
    for (int ms = 0; ms < 800; ms += 10) {
        const double t = ms / 1000.0, period = 0.5;
        const double push[3] = { 0.0, t < period ? 2.0 * 3.14159265 * 0.1 / (period * period) / 9.81 *
                                                    sin(2.0 * 3.14159265 * t / period) : 0.0, 0.0 };
        reading(flat, 0.0, 0.0, 60.0, push, 1000.0, r);
        tilt_filter_update(&f, r, 10.0f);
        tilt_angles_t raw;
        assert(tilt_angles(&m, f.up, &a) && tilt_angles(&m, r, &raw));
        worst = fmax(worst, fabs(a.roll_deg - 60.0));
        raw_worst = fmax(raw_worst, fabs(raw.roll_deg - 60.0));
    }
    assert(raw_worst > 12.0 && worst < 0.6 * raw_worst);
    printf("  filter: 60 degree turn %.0f degrees in after 150 ms; 0.8 g shove ignored; 10 cm move in 0.5 s "
           "%.1f degrees off (raw %.1f)\n", at_150, worst, raw_worst);
}

int main(void)
{
    test_driver();
    test_angles();
    test_filter();
    puts("PASS: glove IMU (LSM303 found and read on each address, hand roll and pitch from gravity with any "
         "mounting, four-pose calibration, filter)");
    return 0;
}
