#ifndef HAND_TILT_H
#define HAND_TILT_H

/*
 * The hand's roll and pitch from an accelerometer on the back of the glove.
 *
 * Held still, an accelerometer reads 1 g straight up, so the direction of the
 * reading says how the hand is turned and tilted relative to level. That is
 * what the arm's servo 2 (roll) and servo 3 (pitch) need: both are measured from
 * palm down and level. Which way the hand points around the vertical (heading)
 * cannot be told from gravity, and is not needed: the base turns with the
 * position.
 *
 * Hand axes: x along the fingers, y to the hand's left (the thumb side of a right
 * hand) when palm down, z out of the back of the hand. Like the arm:
 *   pitch: the fingers' angle above level (+ = up), -90..90 degrees;
 *   roll:  the turn about the fingers' direction from palm down, + = the left
 *          side up (the thumb side of a right hand), -180..180 degrees. The arm
 *          turns servo 2 up for + (IMU_ROLL_SIGN, modules/arm_config.h, can
 *          reverse it).
 * These are the arm's joint order: servo 3 tilts the hand, servo 2 then turns it
 * about the fingers, so the pitch does not depend on the roll.
 *
 * No hardware here: the board reads the chip (library/lsm303.h) and passes the
 * readings in.
 */

#include <stdbool.h>

/* The filter's time constant (ms): longer is steadier but lags more. */
#ifndef TILT_FILTER_MS
#define TILT_FILTER_MS 150.0f
#endif
/* Readings this far from 1 g (as a fraction) are ignored: the hand is speeding up
   or slowing down, so the reading is not just gravity. Closer to 1 g they count
   less the farther they are. */
#ifndef TILT_MAX_ACCEL
#define TILT_MAX_ACCEL 0.25f
#endif
/* Time constant (ms) of the slowly learned size of 1 g in the chip's counts. */
#ifndef TILT_G_MS
#define TILT_G_MS 3000.0f
#endif
/* Beyond this pitch (fingers near straight up or down) the roll cannot be told
   from gravity, so it is not measured. */
#ifndef TILT_ROLL_MAX_PITCH_DEG
#define TILT_ROLL_MAX_PITCH_DEG 70.0f
#endif
/* The second calibration pose must tilt the fingers at least this far. */
#ifndef TILT_MIN_TILT_DEG
#define TILT_MIN_TILT_DEG 15.0f
#endif

/* How the chip is mounted: flat on the back of the hand, top facing out, the
   fingers along (TILT_FINGERS_X, TILT_FINGERS_Y) in its printed axes. Since
   December 9, 2026 its +x label points toward the wrist and +y to the user's
   right, so the fingers are along -x. The default mounting, and z (palm down and
   level) takes the fingers' direction from it; t is for a chip mounted another
   way. */
#ifndef TILT_FINGERS_X
#define TILT_FINGERS_X (-1.0f)
#endif
#ifndef TILT_FINGERS_Y
#define TILT_FINGERS_Y 0.0f
#endif
#ifndef TILT_MOUNT_TEXT
#define TILT_MOUNT_TEXT "chip flat, its +x label toward the wrist"
#endif

/* How the chip sits on the hand: the hand's x, y and z axes in the chip's axes
   (each row a unit vector). */
typedef struct { float axis[3][3]; } tilt_mount_t;

/* The chip mounted as TILT_FINGERS_X and TILT_FINGERS_Y say, exactly flat. */
void tilt_mount_default(tilt_mount_t *mount);

/* From palm down and level (up_level: the reading then), keeping the fingers'
   direction of base. False if base's fingers point nearly straight up in that
   reading. */
bool tilt_mount_from_level(const float up_level[3], const tilt_mount_t *base, tilt_mount_t *mount);

/* From palm down and level, then fingers tilted up (up_tilted). Fills tilt_deg
   with how far the fingers tilted. False if under TILT_MIN_TILT_DEG or a reading
   is zero. */
bool tilt_mount_from_poses(const float up_level[3], const float up_tilted[3], tilt_mount_t *mount,
                           float *tilt_deg);

/* Smoothed direction of up in the chip's axes. */
typedef struct {
    float up[3];    /* unit vector */
    float g;        /* size of 1 g, chip counts */
    bool started;
} tilt_filter_t;

void tilt_filter_init(tilt_filter_t *filter);

/* One reading (any units) dt_ms after the last. */
void tilt_filter_update(tilt_filter_t *filter, const float reading[3], float dt_ms);

typedef struct {
    float roll_deg, pitch_deg;
    bool roll_ok;   /* false with the fingers near straight up or down */
} tilt_angles_t;

/* The angles for up (in the chip's axes). False if up is zero. */
bool tilt_angles(const tilt_mount_t *mount, const float up[3], tilt_angles_t *angles);

#endif
