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
/* Each tilted calibration pose must be at least this far from level. */
#ifndef TILT_MIN_TILT_DEG
#define TILT_MIN_TILT_DEG 15.0f
#endif
/* The fingers' direction from each tilted pose must be within this of their
   average, or the poses disagree (the hand turned while tilting, say). */
#ifndef TILT_FIT_MAX_DEG
#define TILT_FIT_MAX_DEG 25.0f
#endif

/* How the chip is mounted when there is no calibration: flat on the back of the
   hand, top facing out, the fingers along (TILT_FINGERS_X, TILT_FINGERS_Y) in its
   printed axes. Since December 9, 2026 its +x label points toward the wrist and
   +y to the user's right, so the fingers are along -x. The calibration
   (tilt_mount_fit) finds the mounting from the poses instead, whatever the
   labels say. */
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

/* The calibration poses, in the order they are held. Gravity is the same 1 g in
   every pose, so once the chip's axes are known the angles are exact: the poses
   only show which way the hand's axes point, and any tilt of at least
   TILT_MIN_TILT_DEG does (about 45 degrees is best). */
typedef enum {
    TILT_POSE_LEVEL,            /* palm down and level: roll and pitch read 0 here */
    TILT_POSE_FINGERS_UP,       /* fingers tilted up, the hand not turned */
    TILT_POSE_FINGERS_DOWN,     /* fingers tilted down */
    TILT_POSE_LEFT_UP,          /* the hand turned, its left side (a right hand's thumb) up, fingers level */
    TILT_POSES
} tilt_pose_t;

typedef enum {
    TILT_FIT_OK,
    TILT_FIT_NO_READING,        /* a reading is zero */
    TILT_FIT_TOO_LITTLE,        /* the pose is under TILT_MIN_TILT_DEG from level */
    TILT_FIT_WRONG_WAY,         /* the pose went over 45 degrees from the way it should */
    TILT_FIT_DISAGREE           /* the poses' directions of the fingers differ by over TILT_FIT_MAX_DEG */
} tilt_fit_result_t;

typedef struct {
    tilt_fit_result_t result;
    tilt_pose_t pose;           /* the pose at fault; for TILT_FIT_DISAGREE the one furthest off */
    float tilt_deg[TILT_POSES]; /* each pose's angle from level, as far as checked */
    float off_deg;              /* the pose at fault: how far from the way it should go. When good: the
                                   largest angle of any pose's direction of the fingers from the result */
} tilt_fit_t;

/* The mounting from the readings ("up" in the chip's axes) at the poses: level
   sets 0, fingers up and down give the fingers' direction, the turn gives the
   hand's left, averaged. Checks the poses up to `through`, so each can be
   checked as soon as it is held; only when through is TILT_POSE_LEFT_UP and all
   are good does it set mount. False (fit->result says why) if one is not. */
bool tilt_mount_fit(const float up[TILT_POSES][3], tilt_pose_t through, tilt_mount_t *mount, tilt_fit_t *fit);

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
