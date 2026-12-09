#ifndef GLOVE_TRACK_H
#define GLOVE_TRACK_H

#include <stdbool.h>
#include <stdint.h>
#include "finger_packet.h"
#include "flex_fit.h"

/*
 * Glove board: turns the five flex sensors' readings into finger closures for
 * the hand (0 = open, 1 = closed), sent over XBee every 50 ms.
 *
 * Calibration (press c): the hand closes all five fingers together in
 * FLEX_CAL_LEVELS even steps of its servo travel, then opens them the same way.
 * At each pose the user bends their own fingers to match and presses Enter, and
 * the board averages each sensor. Each finger then gets a divider-shaped curve
 * (flex_fit.h) from its sensor's reading to the closure the hand was at, so
 * neither the sensor nor the hand's linkage needs to be linear. Visiting each
 * pose while closing and while opening averages out the sensors' hysteresis.
 *
 * Sensor i (ADC channel i) belongs to finger i: 0 thumb, 1 index, 2 middle,
 * 3 ring, 4 pinky. A sensor that barely changes during calibration (missing or
 * loose) leaves its finger uncalibrated; the hand then holds that finger.
 *
 * The values in the #ifndef blocks can be set in flexsensor/Makefile.
 */

#define GLOVE_FINGERS FINGER_PKT_FINGERS

/* Hand poses per direction, open and closed included. */
#ifndef FLEX_CAL_LEVELS
#define FLEX_CAL_LEVELS 7
#endif
#if FLEX_CAL_LEVELS < 3 || FLEX_CAL_LEVELS > 11
#error "FLEX_CAL_LEVELS must be 3..11"
#endif
#define FLEX_CAL_POINTS (2U * (unsigned)FLEX_CAL_LEVELS)

/* Readings averaged for each point, one per packet. The lowest and highest
   quarter of each sensor's readings are left out. */
#ifndef FLEX_CAL_SAMPLES
#define FLEX_CAL_SAMPLES 10
#endif
#if FLEX_CAL_SAMPLES < 1 || FLEX_CAL_SAMPLES > 50
#error "FLEX_CAL_SAMPLES must be 1..50"
#endif
/* Give up on a point after this many packets without enough good readings. */
#define FLEX_CAL_MAX_POLLS (100U + 2U * FLEX_CAL_SAMPLES)

/* A sensor whose open and closed readings differ by less than this many ADC
   counts is treated as missing: its finger is not calibrated. */
#ifndef FLEX_MIN_SPAN
#define FLEX_MIN_SPAN 100
#endif

/* After fitting, a point is redone if a finger there is this far off (fraction
   of the travel) and over 3 times as far off as the typical point. Matching by
   eye and the sensors' hysteresis give up to about 15% at single points. */
#define FLEX_CAL_BAD 0.20f

/* A finger whose curve misses its points by more than this overall (RMS,
   fraction of the travel) is not calibrated, unless redoing one point fixes it. */
#define FLEX_CAL_MAX_RMS 0.15f

/* A divider with a flex sensor never reaches the ADC's limits: a reading this
   close to 0 or 4095 means a sensor or resistor wire is off. */
#define FLEX_ADC_MARGIN 30U

/* Warn when a sensor's readings for one point varied by more than this. */
#define FLEX_SPREAD_WARN 40.0f

/* EMA: sent += alpha * (new - sent). 1 = no smoothing. */
#ifndef FLEX_EMA_ALPHA
#define FLEX_EMA_ALPHA 0.5
#endif

typedef enum {
    GLOVE_WAITING,      /* hand holds */
    GLOVE_FOLLOWING,    /* calibrated fingers follow the sensors */
    GLOVE_CALIBRATING   /* hand goes to calibration poses */
} glove_mode_t;

typedef enum {
    GLOVE_EVENT_NONE,
    GLOVE_EVENT_POINT_SAVED,    /* the hand goes on to point */
    GLOVE_EVENT_NOT_READ,       /* point not saved: the ADC did not give enough readings */
    GLOVE_EVENT_REDO,           /* point does not fit: the hand goes back to it */
    GLOVE_EVENT_DONE,           /* calibration in use */
    GLOVE_EVENT_FAILED          /* no finger could be calibrated */
} glove_event_t;

typedef enum {
    GLOVE_FIT_OK,
    GLOVE_FIT_NO_SENSOR,        /* the reading barely changed between open and closed */
    GLOVE_FIT_WIRE_OFF,         /* the sensor read 0 or 4095 at some point: those readings are unusable */
    GLOVE_FIT_FAILED,           /* the readings do not fit a curve well enough */
    GLOVE_FIT_SKIPPED           /* not being calibrated: its curve stays as it is */
} glove_fit_t;

typedef struct {
    glove_mode_t mode;
    flex_model_t model[GLOVE_FINGERS];      /* in use where valid */
    bool target_set;                        /* closure[] holds targets */
    float closure[GLOVE_FINGERS];           /* smoothed closures sent, 0..1 */
    uint8_t sent_valid;                     /* fingers in the last packet's valid bits */

    /* Calibration */
    flex_model_t fitted[GLOVE_FINGERS];     /* last fit; used when accepted while redoing */
    bool has_fitted;                        /* fitted[] holds a fit that can be accepted */
    unsigned point;                         /* point the hand is at */
    bool capturing, redo;
    float reading[FLEX_CAL_POINTS][GLOVE_FINGERS];  /* averaged readings per point */
    uint8_t cal_fingers;                    /* the fingers being calibrated */
    float samples_read[FLEX_CAL_SAMPLES][GLOVE_FINGERS];
    uint8_t samples_off[FLEX_CAL_SAMPLES];  /* per sample: sensors that read 0 or 4095 */
    unsigned samples, polls;
    uint8_t wire_off[FLEX_CAL_POINTS];      /* per point: sensors that read 0 or 4095 for most of its samples */
    float spread;                           /* most one sensor varied at the last point, counts */
    unsigned spread_finger;                 /* the sensor that varied that much */

    /* Results of the last fit */
    glove_fit_t fit[GLOVE_FINGERS];
    float span[GLOVE_FINGERS];              /* closed minus open reading, counts */
    bool kept[GLOVE_FINGERS];               /* no new curve: the previous one stays */
    float rms[GLOVE_FINGERS], worst[GLOVE_FINGERS];     /* error, fraction of travel */
    float error[FLEX_CAL_POINTS];           /* per point: the largest finger error */
    unsigned bad_finger;                    /* while redoing: the finger that was off */
} glove_state_t;

/* Starts waiting, with the built-in calibration if any: the file from
   calibration/glove/ that flexsensor/Makefile picks (FLEX_CALIBRATION_FILE). */
void glove_init(glove_state_t *state);

/* A calibration as one line, as the board prints it after calibrating, as saved
   in calibration/glove/, and as scripts/glove-terminal.py sends it to load one:
     #define FLEX_CALIBRATION { { valid, a, b, d, mid, half }, ...five fingers }
   valid is 1 or 0; a finger with 0 (or no range) is not calibrated. */
#define GLOVE_CAL_LINE "#define FLEX_CALIBRATION"

/* Reads such a line into model[]. Returns false, changing nothing, unless it is
   complete: five fingers of six numbers, and nothing after. */
bool glove_parse_calibration(const char *line, flex_model_t model[GLOVE_FINGERS]);

/* Puts a loaded calibration in use and stops; a calibration in progress ends. */
void glove_set_calibration(glove_state_t *state, const flex_model_t model[GLOVE_FINGERS]);

/* Starts following. Returns false if no finger is calibrated. */
bool glove_follow(glove_state_t *state);

/* Stops following or calibrating. A finished calibration stays in use. */
void glove_stop(glove_state_t *state);

/* Drops the calibration and stops. */
void glove_forget_calibration(glove_state_t *state);

/* Calibration. Start sends the hand to the first pose. Capture averages the
   sensors for the current point; the hand then goes on. After the last point
   each finger is fitted. Previous goes back one point (false if there is none,
   or while redoing a point). Accept uses the last fit while a point is being
   redone (false if there is no fit to use).

   fingers: the bits of the fingers to calibrate (FINGER_ALL_VALID for all).
   Only those move through the poses and get new curves; the hand holds the
   others, and their curves stay as they are.

   Samples during which a sensor read 0 or 4095 are left out. A point where
   that leaves fewer than half of them is unusable for that finger. A finger
   with an unusable point, or whose reading barely changed, keeps its previous
   curve, if it had one. A finger whose readings simply do not fit is not
   calibrated. */
void glove_start_calibration(glove_state_t *state, uint8_t fingers);
void glove_capture_point(glove_state_t *state);
bool glove_previous_point(glove_state_t *state);
bool glove_accept_calibration(glove_state_t *state);

/* Closure (0..1) the hand is at for calibration point 0..FLEX_CAL_POINTS-1,
   and whether the hand is "closing" or "opening" there. */
float glove_cal_closure(unsigned point);
const char *glove_cal_direction(unsigned point);

/* Bits of the fingers with a calibration in use. */
uint8_t glove_calibrated(const glove_state_t *state);

/* Call once per packet with each sensor's newest averaged reading (ADC counts).
   fresh: all five were read since the last call. wire_off: bits of the sensors
   with a reading within FLEX_ADC_MARGIN of 0 or 4095 since the last call; while
   following, those fingers are not sent (the hand holds them). Fills the
   packet's valid bits and closures (not seq). */
glove_event_t glove_update(glove_state_t *state, const float reading[GLOVE_FINGERS], bool fresh,
                           uint8_t wire_off, finger_packet_t *packet);

#endif
