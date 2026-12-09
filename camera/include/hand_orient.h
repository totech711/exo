#ifndef HAND_ORIENT_H
#define HAND_ORIENT_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Hand orientation from colored balls located in 3D (arm mm) by the camera
 * calibration. See context/hand-tracking-markers.md.
 *
 * Roll (servo 2): each wrist-band ball's angle around the forearm, looking
 * forward (+x): 0 = straight up, increasing toward +y. Orientation calibration
 * learns each ball's angle with the hand palm down, and how much the angles
 * change per degree the arm's hand turns. With TRACK_BAND_ORDER (the colors in
 * their order around the band), the balls are taken as evenly spaced in that
 * order: one angle is learned for the whole band, so a ball learned a little off
 * is corrected and a ball never seen during calibration still counts. Without
 * it, each ball's angle is learned on its own and the order does not matter.
 *
 * Pitch (servo 3): the angle above horizontal of the line from the band center
 * to a knuckle ball: top (back of the hand) or bottom (palm side), on the middle
 * finger's knuckle. Calibration learns each ball's angle with the hand level, and
 * how much it changes per degree of the arm's pitch. Turning the hand moves the
 * two balls around the knuckle; the roll corrects for that.
 *
 * A ball both cameras see is located from both. A ball only one camera sees is
 * placed on that camera's line of sight at the ball's distance from the band
 * center, learned during calibration from the times both saw it. So each ball
 * needs to face only one camera.
 *
 * All angles are in degrees.
 */

#define TRACK_ORIENT_SIGS    7U         /* Pixy signatures 1..7 */
#define TRACK_ORIENT_UNKNOWN 1000.0f    /* an angle that was never learned */

/* Orientation calibration: the arm shows these poses at home, and the user
   matches each with the hand. Pose 0 (palm down, level) counts for both. The
   turns go both ways (servo 2 has room both ways from palm down since the hand
   was remounted on December 8, 2026). Until December 9 pose 4 turned 135 degrees,
   which brought the palm-side knuckle ball into view so its distance was learned;
   the counterclockwise turns now stop at 80, so a run that never has that ball in
   both views keeps the distance it had (hand_track.c, ball_distance). */
#define TRACK_ORIENT_POSES 9U

/* A fit is used only if its gain is this close to 1 (the user turns the hand
   about as far as the arm) and its typical error is at most this. */
#define TRACK_ORIENT_MIN_GAIN      0.3f
#define TRACK_ORIENT_MAX_GAIN      3.0f
#define TRACK_ORIENT_MAX_ROLL_RMS  20.0f
#define TRACK_ORIENT_MAX_PITCH_RMS 15.0f

/* TRACK_BAND_ORDER: the band's signature numbers in their order around the
   band, one digit each, either way round and starting anywhere: 25164 for
   S2 S5 S1 S6 S4 (camera/Makefile sets it from its list). The learned angles
   are replaced by evenly spaced ones only if they are typically within this
   many degrees of them; otherwise the order is probably wrong. */
#define TRACK_ORIENT_MAX_ORDER_RMS 35.0f

/* Distances from the band center, arm mm: to the wrist balls, to the top and to
   the bottom knuckle ball. */
enum { TRACK_ORIENT_RING, TRACK_ORIENT_TOP, TRACK_ORIENT_BOTTOM, TRACK_ORIENT_DISTANCES };

typedef struct {
    float roll_gain;                    /* ball degrees per degree of arm roll; 0 = roll not calibrated */
    float ball_deg[TRACK_ORIENT_SIGS];  /* each wrist ball's angle palm down; TRACK_ORIENT_UNKNOWN if never seen */
    float pitch_gain;                   /* 0 = pitch not calibrated */
    float top_deg, bottom_deg;          /* each knuckle ball's angle with the hand level; or TRACK_ORIENT_UNKNOWN */
    float distance_mm[TRACK_ORIENT_DISTANCES];   /* 0 = not known: one camera alone cannot place that ball */
} track_orient_cal_t;

/* What one reading measured. */
typedef struct {
    uint8_t wrist;                      /* bit s-1: wrist ball s measured */
    float ball_deg[TRACK_ORIENT_SIGS];
    bool top, bottom;                   /* knuckle balls measured */
    float top_deg, bottom_deg;
} track_orient_raw_t;

/* The arm's roll and pitch for pose 0..TRACK_ORIENT_POSES-1, and its name. */
void track_orient_pose(unsigned pose, float *roll_deg, float *pitch_deg);
const char *track_orient_pose_name(unsigned pose);

/* Measures the angles. center: band center; ball[s-1]: wrist ball s, for each
   bit s-1 set in wrist; top, bottom: knuckle balls, or NULL if not located.
   A ball too close to the band center to give an angle is left out. */
void track_orient_measure(const float center[3], const float ball[][3], uint8_t wrist,
                          const float *top, const float *bottom, track_orient_raw_t *raw);

/* How one part (roll or pitch) of an orientation fit went. */
typedef enum {
    TRACK_ORIENT_FIT_OK,        /* fits: in use */
    TRACK_ORIENT_FIT_UNSEEN,    /* no ball was measured at two of its poses */
    TRACK_ORIENT_FIT_GAIN,      /* the hand moved much less or more than the arm's
                                   (gain outside TRACK_ORIENT_MIN_GAIN..MAX_GAIN) */
    TRACK_ORIENT_FIT_SCATTER    /* the poses do not line up: typical error over the limit */
} track_orient_fit_t;

typedef struct {
    track_orient_fit_t fit;
    float gain;     /* as fitted, used or not; 0 if UNSEEN. Its size is how far the
                       hand moved for each degree the arm did; its sign, which way. */
    float rms;      /* typical error, degrees, used or not; 0 if UNSEEN. For a roll
                       that fits, with the band order used if it fits
                       (track_orient_use_band_order). */
} track_orient_part_t;

typedef struct { track_orient_part_t roll, pitch; } track_orient_result_t;

/* Fits roll from the poses that only turn the hand and pitch from those that
   only tilt it; pose[i] holds what pose i measured. A part that does not fit
   gets gain 0 in cal; result says how each part went. Returns false if neither
   part fits. The distances are left as they are. */
bool track_orient_fit(const track_orient_raw_t pose[TRACK_ORIENT_POSES], track_orient_cal_t *cal,
                      track_orient_result_t *result);

/* With TRACK_BAND_ORDER: replaces the band balls' angles by the evenly spaced
   ones in the band order that best fit the angles learned (weight[s-1]: how
   much ball s counts, e.g. the poses that measured it; NULL = all the same),
   which also gives the balls never learned. spread: how far the learned angles
   typically were from those (0 if not done). Returns false, leaving the angles,
   without TRACK_BAND_ORDER, if roll is not calibrated, fewer than two band balls
   were learned, or they are not near evenly spaced in that order. Fitting and
   loading an orientation calibration do this. */
bool track_orient_use_band_order(track_orient_cal_t *cal, const unsigned weight[TRACK_ORIENT_SIGS],
                                 float *spread);

/* Roll is calibrated and the band balls are evenly spaced in TRACK_BAND_ORDER. */
bool track_orient_in_band_order(const track_orient_cal_t *cal);

/* Arm roll from the wrist balls measured. Returns false if roll is not
   calibrated or no known ball was measured. */
bool track_orient_roll(const track_orient_cal_t *cal, const track_orient_raw_t *raw, float *roll_deg);

/* Arm pitch from the knuckle balls measured, with the hand turned roll_deg.
   Returns false if pitch is not calibrated or no known ball was measured. */
bool track_orient_pitch(const track_orient_cal_t *cal, const track_orient_raw_t *raw, float roll_deg,
                        float *pitch_deg);

#endif
