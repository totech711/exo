# Glove IMU calibrations

One file per IMU calibration of the glove, saved by `scripts/glove-terminal.py`.
Each holds the `#define IMU_MOUNT { … }` line the glove board prints after the
four-pose calibration (**z**, then Enter at each pose): how the LSM303 sits on
the hand. The two files from the morning of December 9, 2026 came from z alone
(palm flat), which took the fingers' direction from the chip's printed labels
rather than measuring it; calibrate again. See [glove IMU](../../context/imu.md#calibrate-the-mounting-keys-in-the-glove-terminal).

They are kept like the finger calibrations in `calibration/glove/`:

- Each file is named by the time it was saved, such as `2026-12-09_15-42-10.h`.
  No file is ever replaced.
- The glove board is built with the most recent one (`IMU_CALIBRATION_FILE` in
  `flexsensor/Makefile`; with none, the default mounting: chip flat, x arrow
  toward the fingers).
- When the board starts with an older one than the most recent here, the glove
  terminal sends the most recent. So every restart uses the latest calibration
  while the terminal runs.
- To go back to an older one, delete (or move away) the newer files.
