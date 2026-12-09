#ifndef IMU_H
#define IMU_H

/*
 * The glove's IMU (LSM303 accelerometer) read on the arm board for now: the
 * hand's roll (servo 2) and pitch (servo 3) from gravity. Later it moves to the
 * glove board, which sends the angles in the packet's roll and pitch instead
 * (library/track_packet.h); library/lsm303.c, hand_tilt.c and i2c_master.c go
 * with it. See context/imu.md.
 *
 * DEMO=imu: imu_run(), the arm at home turning and tilting its hand with the
 * glove, no cameras or XBee. DEMO=track IMU=1: track_run() takes roll and pitch
 * from here instead of from the camera board.
 */

#include <stdbool.h>
#include <stdint.h>
#include "../library/hand_tilt.h"

/* Finds the chip (SDA P0.5, SCL P0.11) and prints what it found and the keys.
   Without a chip, imu_poll() keeps looking. */
void imu_init(void);

/* Call often: reads the chip every IMU_PERIOD_MS, and handles a key typed in the
   arm terminal (z, u, i). */
void imu_poll(uint32_t now_ms);

/* The hand's angles now. False until the chip has given a reading. */
bool imu_angles(tilt_angles_t *angles);

/* One status line: the angles, the reading's direction and size. */
void imu_print_status(void);

/* DEMO=imu */
void imu_run(void);

#endif
