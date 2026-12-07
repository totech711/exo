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
 * change per degree the arm's hand turns, so the order of the colors around the
 * band does not matter.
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
   matches each with the hand. Pose 0 (palm down, level) counts for both. */
#define TRACK_ORIENT_POSES 8U

/* A fit is used only if its gain is this close to 1 (the user turns the hand
   about as far as the arm) and its typical error is at most this. */
#define TRACK_ORIENT_MIN_GAIN      0.3f
#define TRACK_ORIENT_MAX_GAIN      3.0f
#define TRACK_ORIENT_MAX_ROLL_RMS  20.0f
#define TRACK_ORIENT_MAX_PITCH_RMS 15.0f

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

/* Fits roll from the poses that only turn the hand and pitch from those that
   only tilt it; pose[i] holds what pose i measured. A part that does not fit
   gets gain 0. rms: typical error of each fit (0 if not fitted). Returns false
   if neither part fits. The distances are left as they are. */
bool track_orient_fit(const track_orient_raw_t pose[TRACK_ORIENT_POSES], track_orient_cal_t *cal,
                      float *roll_rms, float *pitch_rms);

/* Arm roll from the wrist balls measured. Returns false if roll is not
   calibrated or no known ball was measured. */
bool track_orient_roll(const track_orient_cal_t *cal, const track_orient_raw_t *raw, float *roll_deg);

/* Arm pitch from the knuckle balls measured, with the hand turned roll_deg.
   Returns false if pitch is not calibrated or no known ball was measured. */
bool track_orient_pitch(const track_orient_cal_t *cal, const track_orient_raw_t *raw, float roll_deg,
                        float *pitch_deg);

#endif
