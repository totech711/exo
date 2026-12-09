#ifndef IMU_H
#define IMU_H

/*
 * The glove's IMU (LSM303 accelerometer) wired to the arm board instead of the
 * glove board, for testing: the hand's roll (servo 2) and pitch (servo 3) from
 * gravity (APP_IMU). The work is in library/hand_imu.c, which the glove board
 * uses too. See context/imu.md.
 *
 * DEMO=imu: imu_run(), the arm at home turning and tilting its hand with the
 * glove, no cameras. ORIENT=glove (APP_ORIENT_GLOVE): roll and pitch from the
 * glove board's packets over XBee; ORIENT=imu (APP_IMU): from the chip here.
 * DEMO=track ORIENT=imu: track_run() takes roll and pitch from the chip here
 * instead of from the glove's packets.
 */

#include <stdbool.h>
#include <stdint.h>
#include "../library/hand_tilt.h"

/* Finds the chip (SDA P0.5, SCL P0.11) and prints what it found and the keys.
   Without a chip, imu_poll() keeps looking. */
void imu_init(void);

/* Call often: reads the chip every HAND_IMU_PERIOD_MS, and handles a key typed in
   the arm terminal (z, i, and Enter, b, s while calibrating). */
void imu_poll(uint32_t now_ms);

/* The hand's angles now. False until the chip has given a reading. */
bool imu_angles(tilt_angles_t *angles);

/* One status line: the angles, the reading's direction and size. */
void imu_print_status(void);

/* DEMO=imu */
void imu_run(void);

#endif
