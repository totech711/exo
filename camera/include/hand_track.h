#ifndef HAND_TRACK_H
#define HAND_TRACK_H

#include <stdbool.h>
#include <stdint.h>
#include "hand_orient.h"
#include "pixy.h"
#include "track_calibrate.h"
#include "track_packet.h"
#include "track_range.h"

/*
 * Absolute position control with a band of colored balls (or just one ball).
 * Both cameras must see at least one listed color, not necessarily the same
 * one; otherwise the packet is not valid and the arm holds. The target is
 * limited to the range in track_range.h, then smoothed (EMA).
 *
 * Calibrated (press c, or a saved file in calibration/arm/): the arm visits
 * a few positions and the user puts the band at the matching place for each.
 * The board learns each camera's view from that, so cameras can be turned, tilted
 * and placed anywhere both see the hand, and the hand area can be bigger than
 * the arm's. Then
 *
 *   arm target = the arm position matching the band
 *
 * Hand orientation (TRACK_ORIENT, needs the calibration above): the band's balls
 * give the hand's roll for servo 2, and two knuckle balls its pitch for servo 3
 * (hand_orient.h). Orientation calibration (the end of c, or o alone) has the
 * arm show a few hand poses at home, and the user matches each.
 *
 * Not calibrated: the cameras must be set up as described below, and
 *
 *   arm target = arm home + scale * (band center - origin)
 *
 * Hand frame (mm), used only when not calibrated: zero where the two camera
 * center lines cross, +x forward
 * toward camera A, +y to the user's left, +z up. It matches the arm's frame
 * when the arm faces the same way as the user. Camera A faces the user and
 * camera B views from one side. Both are level, at the same height, at 90
 * degrees to each other. Each camera gives the direction to the band center and
 * the other camera gives its depth.
 *
 * The values in the #ifndef blocks can be set in camera/Makefile.
 */

/* Colors to track: TRACK_COLORS in camera/Makefile defines TRACK_S1..TRACK_S7
   as 1 for each listed Pixy signature. S4 if none are defined. */
#if !defined(TRACK_S1) && !defined(TRACK_S2) && !defined(TRACK_S3) && !defined(TRACK_S4) && \
    !defined(TRACK_S5) && !defined(TRACK_S6) && !defined(TRACK_S7)
#define TRACK_S4 1
#endif
#ifndef TRACK_S1
#define TRACK_S1 0
#endif
#ifndef TRACK_S2
#define TRACK_S2 0
#endif
#ifndef TRACK_S3
#define TRACK_S3 0
#endif
#ifndef TRACK_S4
#define TRACK_S4 0
#endif
#ifndef TRACK_S5
#define TRACK_S5 0
#endif
#ifndef TRACK_S6
#define TRACK_S6 0
#endif
#ifndef TRACK_S7
#define TRACK_S7 0
#endif
#define TRACK_SIGMAP ((TRACK_S1 ? PIXY_SIG(1) : 0U) | (TRACK_S2 ? PIXY_SIG(2) : 0U) | \
                      (TRACK_S3 ? PIXY_SIG(3) : 0U) | (TRACK_S4 ? PIXY_SIG(4) : 0U) | \
                      (TRACK_S5 ? PIXY_SIG(5) : 0U) | (TRACK_S6 ? PIXY_SIG(6) : 0U) | \
                      (TRACK_S7 ? PIXY_SIG(7) : 0U))
#define TRACK_NUM_SIGS 7U

/* Knuckle balls for the hand's pitch (servo 3), on the middle finger's knuckle:
   top on the back of the hand, bottom on the palm side. Pixy signature numbers,
   0 = none; TRACK_KNUCKLE_TOP and TRACK_KNUCKLE_BOTTOM in camera/Makefile. They
   must not be band colors. Orientation (roll and pitch) is on when either is set. */
#ifndef TRACK_KNUCKLE_TOP
#define TRACK_KNUCKLE_TOP 0
#endif
#ifndef TRACK_KNUCKLE_BOTTOM
#define TRACK_KNUCKLE_BOTTOM 0
#endif
#if TRACK_KNUCKLE_TOP < 0 || TRACK_KNUCKLE_TOP > 7 || TRACK_KNUCKLE_BOTTOM < 0 || TRACK_KNUCKLE_BOTTOM > 7
#error "TRACK_KNUCKLE_TOP and TRACK_KNUCKLE_BOTTOM must be 0 (none) or a signature 1..7"
#endif
#if TRACK_KNUCKLE_TOP != 0 && TRACK_KNUCKLE_TOP == TRACK_KNUCKLE_BOTTOM
#error "TRACK_KNUCKLE_TOP and TRACK_KNUCKLE_BOTTOM must be different colors"
#endif
/* Signature s's bit, and its index, both 0 for s = 0 (none). */
#define TRACK_SIG_BIT(s)   ((s) > 0 ? 1U << (((s) > 0 ? (s) : 1) - 1) : 0U)
#define TRACK_SIG_INDEX(s) ((s) > 0 ? (s) - 1 : 0)
#define TRACK_KNUCKLE_SIGMAP (TRACK_SIG_BIT(TRACK_KNUCKLE_TOP) | TRACK_SIG_BIT(TRACK_KNUCKLE_BOTTOM))
#if (TRACK_KNUCKLE_SIGMAP & TRACK_SIGMAP) != 0
#error "a knuckle color is also a band color (TRACK_COLORS)"
#endif
#define TRACK_ORIENT (TRACK_KNUCKLE_SIGMAP != 0U)
/* Signatures read from the cameras. */
#define TRACK_REQUEST_SIGMAP (TRACK_SIGMAP | TRACK_KNUCKLE_SIGMAP)
/* A knuckle ball counts only within this many band sizes of the band center. */
#define TRACK_KNUCKLE_REACH 2.0f
/* A ball is located in 3D only if both cameras' pixels are within this many
   pixels of matching one place. */
#define TRACK_BALL_MISMATCH_PX 30.0f

/* Lens to the point where the camera center lines cross: about the distance to
   the hand area. Sets how big the band looks (TRACK_BAND_PX); without
   calibration, also used to calculate the position. */
#ifndef TRACK_DIST_A_MM
#define TRACK_DIST_A_MM 600
#endif
#ifndef TRACK_DIST_B_MM
#define TRACK_DIST_B_MM 600
#endif

/* Not calibrated only: 1 = camera B is on the user's right, 0 = on the user's left. */
#ifndef TRACK_CAM_B_ON_RIGHT
#define TRACK_CAM_B_ON_RIGHT 1
#endif

/* Not calibrated only: arm mm per hand mm. A negative value reverses that axis.
   Calibration learns the scale from where the user puts the band. */
#ifndef TRACK_SCALE_X
#define TRACK_SCALE_X 0.5
#endif
#ifndef TRACK_SCALE_Y
#define TRACK_SCALE_Y 0.5
#endif
#ifndef TRACK_SCALE_Z
#define TRACK_SCALE_Z 0.5
#endif

/* EMA: filtered += alpha * (new - filtered). 1 = no smoothing. */
#ifndef TRACK_EMA_ALPHA
#define TRACK_EMA_ALPHA 0.4
#endif

/* Most distance between any two balls on the band. Listed colors farther apart
   than this are not part of the same band. */
#ifndef TRACK_BAND_MM
#define TRACK_BAND_MM 100
#endif

/* Objects within this many pixels of the image edge are ignored: part of the ball
   may be outside the image, which moves its reported center inward. 0 = off. */
#ifndef TRACK_EDGE_PX
#define TRACK_EDGE_PX 2
#endif
#define TRACK_IMAGE_RIGHT_PX  315   /* largest x and y a Pixy2 reports */
#define TRACK_IMAGE_BOTTOM_PX 207

/* Objects narrower or shorter than this many pixels are ignored. */
#ifndef TRACK_MIN_SIZE_PX
#define TRACK_MIN_SIZE_PX 4
#endif

/* Pixel where each camera sees the crossing point. Nominal image center; a ball
   placed exactly at the crossing point gives the real values. */
#define TRACK_A_CENTER_X_PX 157.5f
#define TRACK_A_CENTER_Y_PX 103.5f
#define TRACK_B_CENTER_X_PX 157.5f
#define TRACK_B_CENTER_Y_PX 103.5f

/* Focal length in pixels, from the Pixy2's nominal 60 x 40 degree view. */
#define TRACK_FOCAL_X_PX 273.7f
#define TRACK_FOCAL_Y_PX 285.7f

/* Time between position packets, and between calls to track_update. Every new
   camera image in between is used. */
#ifndef TRACK_PERIOD_MS
#define TRACK_PERIOD_MS 50U
#endif

/* Calibrated and following: while only one camera sees the band, for up to this
   long after both last did, the arm goes on with the point on that camera's line
   of sight nearest to the last position both cameras gave. That camera then sees
   the moves across its view but not toward or away from it, and roll and pitch
   hold. 0 = off: the arm holds whenever either camera loses the band. Not
   calibrated, it always holds. */
#ifndef TRACK_ONE_CAM_MS
#define TRACK_ONE_CAM_MS 300U
#endif

/* With no new image for this long, a camera counts as not seeing the band. Short,
   so an old position from one camera is not combined with new ones from the
   other for long. */
#define TRACK_STALE_MS 150U

/* Band size in the image when it is 150 mm closer than the crossing point. */
#define TRACK_BAND_PX(dist_mm) (TRACK_BAND_MM * TRACK_FOCAL_X_PX / ((dist_mm) - 150.0f))

/* Each camera remembers where each ball is relative to the band center, so the
   center does not jump when balls appear or disappear. These are times, so they
   do not depend on how many images a camera takes per second. */
#ifndef TRACK_BAND_LEARN_MS
#define TRACK_BAND_LEARN_MS 150.0f      /* for remembered positions to follow the visible balls */
#endif
#ifndef TRACK_BAND_RECENTER_MS
#define TRACK_BAND_RECENTER_MS 2700.0f  /* for the center to move to the middle of the known balls */
#endif
#ifndef TRACK_BAND_MEMORY_MS
#define TRACK_BAND_MEMORY_MS 5000U      /* until an unseen ball is forgotten */
#endif
#define TRACK_BAND_RECENT_MS 300U       /* how long the last center can still be reused */
#define TRACK_MAX_IMAGE_GAP_MS 100U     /* longest gap between images that counts toward learning */

/* Most images combined into one reading; only the newest are used. */
#define TRACK_READING_IMAGES 8U

/* The origin is the average of this many good readings after pressing Enter:
   fresh ones in which both cameras see the band. Other readings are skipped. On each
   axis, the lowest and highest quarter (rounded down) are left out of the
   average, so a few bad readings do not shift the origin. */
#ifndef TRACK_ORIGIN_SAMPLES
#define TRACK_ORIGIN_SAMPLES 10
#endif
#if TRACK_ORIGIN_SAMPLES < 1 || TRACK_ORIGIN_SAMPLES > 50
#error "TRACK_ORIGIN_SAMPLES must be 1..50"
#endif
/* Give up after this many readings, good or not. */
#define TRACK_ORIGIN_MAX_POLLS (100U + 2U * TRACK_ORIGIN_SAMPLES)

/* Not calibrated only. The height is always the average of both cameras. Their difference at the
   origin is normal; a large change from it means a camera may be following
   something else, which can also make x or y wrong.
   0 = keep following and only warn. Above 0 = hold when the difference has
   changed by more than this many mm. */
#ifndef TRACK_MAX_Z_GAP_MM
#define TRACK_MAX_Z_GAP_MM 0
#endif
#define TRACK_Z_GAP_WARN_MM 40.0f   /* show a warning above this change */

/* Calibration: the arm visits 9 positions (home, then the corners of a box
   around it) this many times, and the user matches each one. Visiting them
   twice averages out placement errors about as well as 27 different positions,
   and lets a badly placed point be found. */
#ifndef TRACK_CAL_ROUNDS
#define TRACK_CAL_ROUNDS 2
#endif
#if TRACK_CAL_ROUNDS < 1 || TRACK_CAL_ROUNDS > 3
#error "TRACK_CAL_ROUNDS must be 1..3"
#endif
#define TRACK_CAL_SPOTS 9U
#define TRACK_CAL_POINTS (TRACK_CAL_SPOTS * (unsigned)TRACK_CAL_ROUNDS)

/* The box corners are this far from home, in arm mm. */
#define TRACK_CAL_DX_MM 20
#define TRACK_CAL_DY_MM 70
#define TRACK_CAL_DZ_MM 33
#if TRACK_HOME_X_MM - TRACK_CAL_DX_MM < TRACK_X_MIN_MM || TRACK_HOME_X_MM + TRACK_CAL_DX_MM > TRACK_X_MAX_MM || \
    TRACK_HOME_Y_MM - TRACK_CAL_DY_MM < TRACK_Y_MIN_MM || TRACK_HOME_Y_MM + TRACK_CAL_DY_MM > TRACK_Y_MAX_MM || \
    TRACK_HOME_Z_MM - TRACK_CAL_DZ_MM < TRACK_Z_MIN_MM || TRACK_HOME_Z_MM + TRACK_CAL_DZ_MM > TRACK_Z_MAX_MM
#error "calibration positions must be inside the tracking range"
#endif

/* After calibrating, a point is redone if it is this far (arm mm) from where the
   other points put it, and over 3 times as far as the typical point. */
#define TRACK_CAL_BAD_MM 20.0f

/* Calibrated: warn when the cameras' pixels are this far from matching one
   place in every reading between two status lines. Normal is a few pixels;
   much more means a camera is probably seeing something else, or the cameras
   moved since calibrating. */
#define TRACK_MISMATCH_WARN_PX 15.0f

typedef struct {
    bool seen;
    bool fresh;     /* from at least one new image */
    float x, y;     /* image pixels */
} track_cam_point_t;

/* One camera's view of the band, in image pixels. ball[0] is signature 1. */
typedef struct {
    struct {
        bool known;
        float x, y;         /* position relative to the band center */
        uint32_t seen_ms;   /* when it was last seen */
    } ball[TRACK_NUM_SIGS];
    bool started;           /* x and y hold an earlier result */
    float x, y;             /* band center in the newest image that shows it */
    uint32_t found_ms;      /* when that image was read */
    bool has_image;
    uint32_t image_ms;      /* when the newest image was read */

    /* Since the last reading: */
    unsigned images;        /* new images */
    unsigned found;         /* those showing the band */
    float found_x[TRACK_READING_IMAGES], found_y[TRACK_READING_IMAGES];
    uint8_t found_colors;   /* signatures used, as in TRACK_SIGMAP */

    /* The last reading: */
    uint8_t colors;
    track_cam_point_t center;

    /* Each ball, signature s at [s-1]: the band's balls, and knuckle balls near
       the band. Averaged over the images since the last reading. */
    struct { float x, y; unsigned count; } sig_sum[TRACK_NUM_SIGS];
    track_cam_point_t sig_point[TRACK_NUM_SIGS];    /* the last reading */
} track_band_t;

/* Band position, mm. Calibrated: the matching arm position, z_gap 0. Not
   calibrated: hand frame, z is the average of both cameras and z_gap is camera
   A's z minus B's. */
typedef struct { float x, y, z, z_gap; } track_hand_t;

typedef enum {
    TRACK_WAITING,      /* arm holds */
    TRACK_CAPTURING,    /* averaging the origin: arm holds */
    TRACK_FOLLOWING,
    TRACK_CALIBRATING   /* arm goes to calibration points */
} track_mode_t;

typedef enum {
    TRACK_EVENT_NONE,
    TRACK_EVENT_ORIGIN_SET,
    TRACK_EVENT_ORIGIN_NOT_SEEN,    /* failed: too few good readings */
    TRACK_EVENT_CAL_POINT_SAVED,    /* the arm goes on to cal_point */
    TRACK_EVENT_CAL_NOT_SEEN,       /* point not saved: too few good readings */
    TRACK_EVENT_CAL_REDO,           /* point cal_point does not fit: the arm goes back to it */
    TRACK_EVENT_CAL_DONE,           /* calibration in use; with c, the orientation poses follow */
    TRACK_EVENT_CAL_FAILED,         /* the points do not fit together: start again */
    TRACK_EVENT_ORIENT_POSE_SAVED,  /* the arm goes on to orient_pose */
    TRACK_EVENT_ORIENT_NOT_SEEN,    /* pose not saved: the balls it needs were not located */
    TRACK_EVENT_ORIENT_DONE,        /* orientation calibration in use (each part that fitted) */
    TRACK_EVENT_ORIENT_FAILED       /* neither roll nor pitch fitted: the previous one stays */
} track_event_t;

typedef struct {
    track_mode_t mode;
    bool located;               /* both cameras see the band; hand is current */
    float z_gap_change;         /* change in the height difference since the origin, mm */
    bool disagree;              /* holding because it is over TRACK_MAX_Z_GAP_MM */
    float mismatch_px;          /* calibrated: how far the cameras are from agreeing */
    track_hand_t hand, origin;
    /* Following on one camera (TRACK_ONE_CAM_MS) */
    bool both_set;              /* both_xyz holds the last position both cameras gave */
    float both_xyz[3];
    unsigned since_both;        /* updates since then */
    int one_cam;                /* this update: following on camera 0 (A) or 1 (B) alone; -1 = not */
    bool target_set;            /* x, y, z hold a target */
    float x, y, z;              /* smoothed arm target, mm */
    track_hand_t readings[TRACK_ORIGIN_SAMPLES];
    track_hand_t spread;        /* highest minus lowest origin reading, per axis */
    unsigned samples, polls;

    track_calibration_t cal;    /* in use when cal.valid */
    track_calibration_t fitted; /* while redoing a point: the fit without the redo, if any */
    unsigned cal_point;         /* calibration point the arm is at */
    bool cal_capturing;         /* averaging the band's pixels for it */
    bool cal_redo;              /* redoing one point, then fitting again */
    float cal_pixel[2][TRACK_CAL_POINTS][2];  /* per camera and point: band pixel x, y */
    float cal_reading[TRACK_ORIGIN_SAMPLES][4];
    float cal_spread_px;        /* most the last point's readings varied */
    float cal_error_mm[TRACK_CAL_POINTS];     /* per point, from the last fit */
    float cal_rms_mm, cal_worst_mm;           /* typical and largest of those */

    /* Orientation (TRACK_ORIENT) */
    track_orient_cal_t orient;      /* in use where its gains are not 0 */
    track_cam_point_t balls[2][TRACK_NUM_SIGS];     /* per camera, from track_set_balls */
    track_orient_raw_t raw;         /* angles measured in the last update */
    bool roll_now, pitch_now;       /* following: measured in the last update */
    bool roll_set, pitch_set;       /* roll and pitch hold values */
    float roll, pitch;              /* arm roll and pitch sent, degrees (smoothed while following) */
    bool cal_orient;                /* calibrating: the orientation poses */
    bool cal_then_orient;           /* calibrating: the orientation poses follow the points (c) */
    unsigned orient_pose;           /* orientation pose the arm shows */
    track_orient_raw_t orient_reading[TRACK_ORIGIN_SAMPLES];
    track_orient_raw_t orient_saved[TRACK_ORIENT_POSES];
    track_orient_result_t orient_fit;   /* how each part of the last orientation fit went */
    float distance_sum[TRACK_ORIENT_DISTANCES];     /* calibrating: of balls both cameras saw */
    unsigned distance_count[TRACK_ORIENT_DISTANCES];

    /* A calibration run (c, p or o) changed the calibration in use. Once the run
       has ended, main prints the calibration for saving and clears this. */
    bool cal_unsaved;
} track_state_t;

/* Finds the band center in one new image. Start with a zeroed band and use a
   separate one for each camera. Call it once for each new image, not for repeated
   (busy) frames or read errors. It uses the group of nearby listed colors with
   the most different colors (then the largest total area), so one visible color
   is enough. now_ms is a millisecond clock. Returns whether the band was found. */
bool track_add_image(track_band_t *band, float band_px, const pixy_block_t *blocks,
                     uint8_t count, uint32_t now_ms);

/* Combines the images added since the last call into one reading (also of each
   ball, in band->sig_point), and returns band->center. On each axis it is the middle value, so one image of something
   else does not move it when there are at least three. Images without the band
   are skipped. With no new images, it repeats the last reading, marked not fresh,
   until TRACK_STALE_MS. */
track_cam_point_t track_read_band(track_band_t *band, uint32_t now_ms);

/* Band center from both cameras' image points. */
track_hand_t track_locate(track_cam_point_t a, track_cam_point_t b);

/* Starts waiting, with the calibration built in (track_calibration.h: the file
   chosen in calibration/arm/) if there is one. */
void track_init(track_state_t *state);

/* Not calibrated: stops following and averages a new origin. When it succeeds,
   the arm target starts at home. */
void track_set_origin(track_state_t *state);

/* Calibrated: starts following. The arm goes to the position matching the band.
   Returns false if not calibrated. */
bool track_follow(track_state_t *state);

/* Stops following or calibrating. A finished calibration stays in use. */
void track_stop(track_state_t *state);

/* Goes back to the hand frame settings (not calibrated) and stops. */
void track_forget_calibration(track_state_t *state);

/* Before each track_update: each ball's pixels in the two cameras
   (band->sig_point of each camera). Without it, no orientation is measured. */
void track_set_balls(track_state_t *state, const track_cam_point_t a[TRACK_NUM_SIGS],
                     const track_cam_point_t b[TRACK_NUM_SIGS]);

/* Calibration. Start sends the arm to the first point. Capture averages the
   band's pixels for the current point; the arm then goes to the next point.
   After the last point, both cameras are fitted. Previous goes back one point
   (false if there is none, or while redoing a point). Accept uses the fit
   while a point is being redone (false if there is no fit to use).

   With TRACK_ORIENT, the orientation poses follow the points: the arm goes home
   and shows each pose (track_orient_pose), and capture saves the angles the user's
   hand gives. After the last pose, roll and pitch are fitted. Each part that fits
   replaces the old one; one that does not keeps it. Stopping during the poses
   keeps the new camera calibration. Start position runs only the points (p).
   Start orientation runs only the poses (o); it returns false without
   TRACK_ORIENT or the camera calibration. */
void track_start_calibration(track_state_t *state);
void track_start_position(track_state_t *state);
bool track_start_orientation(track_state_t *state);
void track_capture_point(track_state_t *state);
bool track_previous_point(track_state_t *state);
bool track_accept_calibration(track_state_t *state);

/* Arm position (mm) of calibration point 0..TRACK_CAL_POINTS-1, and its
   direction from home in words, such as "forward, left, up". Forward is +x
   (reaching out), left is +y and up is +z, all from the arm's point of view. */
void track_cal_target(unsigned point, float xyz[3]);
const char *track_cal_name(unsigned point);

/* A saved calibration, sent by scripts/camera-terminal.py (l), one line at a
   time as the board prints them. Parse reads "#define TRACK_CALIBRATION
   { { 12 numbers }, { 12 numbers } }" or "#define TRACK_ORIENT_CALIBRATION
   { 14 numbers }" and returns false unless the line is complete. Load
   calibration stops any run, uses it and clears the orientation: a saved file
   holds its own orientation line, sent next, if it has one. Load orientation
   returns false without a camera calibration; it applies TRACK_BAND_ORDER
   (track_orient_use_band_order), as does the built-in TRACK_ORIENT_CALIBRATION
   at startup. */
bool track_parse_calibration(const char *line, track_calibration_t *cal);
bool track_parse_orientation(const char *line, track_orient_cal_t *orient);
void track_load_calibration(track_state_t *state, const track_calibration_t *cal);
bool track_load_orientation(track_state_t *state, const track_orient_cal_t *orient);

/* Call once per pair of camera readings, every TRACK_PERIOD_MS. Fills the
   packet's flags (valid while calibrating, and while following with a good
   position, from one camera for up to TRACK_ONE_CAM_MS) and x, y, z. Roll and
   pitch: while calibrating, the pose (level and palm down during the points);
   while following, when measured (both cameras). */
track_event_t track_update(track_state_t *state, track_cam_point_t a, track_cam_point_t b,
                           track_position_t *position);

#endif
