#ifndef HAND_IMU_H
#define HAND_IMU_H

/*
 * The glove's IMU on whichever board reads it: the glove board, which sends the
 * angles to the arm in its finger packets, or the arm board for DEMO=imu. Finds
 * the LSM303 (library/lsm303.h), reads it every HAND_IMU_PERIOD_MS, smooths the
 * readings and gives the hand's roll and pitch (library/hand_tilt.h).
 *
 * Keys typed in the board's terminal calibrate how the chip sits on the hand:
 *   z  palm down and level: roll and pitch read 0 there. This alone is a
 *      calibration, for a chip mounted as TILT_MOUNT_TEXT says
 *      (library/hand_tilt.h; a little tilted is fine).
 *   t  then fingers tilted up about 45 degrees, without turning the hand: also
 *      sets which way the fingers point, for a chip mounted any other way
 *   i  show the chip, the mounting and the angles
 * After z and after t it prints a "#define IMU_MOUNT { ... }" line (HAND_IMU_LINE).
 * On the glove, scripts/glove-terminal.py saves it in calibration/imu/; on the
 * arm, paste it into modules/imu_mount.h.
 *
 * The board passes in how to reach the chip and how to print, so this has no
 * hardware code. Numbers are printed without printf's float support, which the
 * arm board does not link.
 */

#include <stdbool.h>
#include <stdint.h>
#include "hand_tilt.h"
#include "lsm303.h"

/* The chip makes 100 readings a second; read each one. */
#ifndef HAND_IMU_PERIOD_MS
#define HAND_IMU_PERIOD_MS 10U
#endif
#define HAND_IMU_RETRY_MS      2000U    /* look for a missing chip this often */
#define HAND_IMU_MAX_FAILURES  5U       /* missed readings in a row before the chip counts as lost */
#define HAND_IMU_CAPTURE_READS 30U      /* a calibration pose: 0.3 s of readings */
#define HAND_IMU_CAPTURE_DEG   4.0f     /* each within this of their average, or the hand moved */

#define HAND_IMU_LINE "#define IMU_MOUNT"

typedef void (*hand_imu_print_t)(const char *format, ...);

typedef struct {
    lsm303_bus_t bus;
    hand_imu_print_t print;
    const float *mount;         /* 9 numbers (IMU_MOUNT), or 0 for the default mounting */
    const char *mount_from;     /* where those came from, for the messages */
    const char *save_text;      /* printed just before a new HAND_IMU_LINE: how it is kept */
} hand_imu_config_t;

/* Looks for the chip and prints what it found, the mounting and the keys. */
void hand_imu_init(const hand_imu_config_t *config, uint32_t now_ms);

/* Call often: reads the chip when due, finishes a calibration pose, and looks
   for a missing chip every HAND_IMU_RETRY_MS. */
void hand_imu_poll(uint32_t now_ms);

/* A key typed in the board's terminal. True if it was z, t or i. */
bool hand_imu_key(char key);

/* The hand's angles now. False with no chip or before its first reading. */
bool hand_imu_angles(tilt_angles_t *angles);

/* Capturing a calibration pose (z or t): the board can hold its status lines. */
bool hand_imu_capturing(void);

/* The 9 numbers of a complete "#define IMU_MOUNT { ... }" line, if they are a
   mounting (three unit rows at right angles). */
bool hand_imu_parse_mount(const char *line, float mount[9]);

/* Use this mounting from now on (a saved calibration sent from the terminal). */
void hand_imu_set_mount(const float mount[9], const char *from);

/* "IMU: roll 12, pitch -3 degrees | up 0.10 0.21 0.97, 1.00 g" */
void hand_imu_print_status(void);

/* v with places decimals, without printf's float support. */
const char *hand_imu_fixed(char *text, unsigned size, float v, unsigned places);

#endif
