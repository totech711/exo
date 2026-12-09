#ifndef IMU_MOUNT_H
#define IMU_MOUNT_H

/* How the glove's LSM303 sits on the hand, built in, for an IMU wired to the
   arm board (DEMO=imu, ORIENT=imu; on the glove board it is saved in
   calibration/imu/ instead). Calibrate in the arm terminal (z: palm down and
   level; then t: fingers tilted up, only for a turned chip), and paste the
   "#define IMU_MOUNT { ... }" line it prints here, replacing the comment, to keep
   it after a reset. Without it the board starts with the chip mounted as
   TILT_FINGERS_X and TILT_FINGERS_Y say (library/hand_tilt.h; context/imu.md). */

/* #define IMU_MOUNT { 1, 0, 0, 0, 1, 0, 0, 0, 1 } */

#endif
