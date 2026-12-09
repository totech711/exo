#ifndef IMU_MOUNT_H
#define IMU_MOUNT_H

/* How the glove's LSM303 sits on the hand, built in. Calibrate in the arm
   terminal (z: palm down and level, then u: fingers tilted up), and paste the
   "#define IMU_MOUNT { ... }" line it prints here, replacing the comment, to keep
   it after a reset. Without it the board starts with the chip flat on the back
   of the hand, its printed x arrow toward the fingers and its top facing out
   (context/imu.md). */

/* #define IMU_MOUNT { 1, 0, 0, 0, 1, 0, 0, 0, 1 } */

#endif
