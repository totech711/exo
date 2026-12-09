# Arm (camera) calibrations

One file per calibration run on the camera board, saved by
`scripts/camera-terminal.py`. Each holds the whole calibration in use after that
run: the `#define TRACK_CALIBRATION { … }` line (the two camera models, for the
position) and, once the hand orientation is calibrated, the
`#define TRACK_ORIENT_CALIBRATION { … }` line (wrist roll and pitch).

- Each file is named by the time it was saved, such as `2026-12-07_15-42-10.h`:
  **c** (position and orientation), **p** (position only) and **o**
  (orientation only) alike. No file is ever replaced.
- The camera board is built with the most recent one and follows it at startup,
  about a second after it starts, without pressing Enter. (With no time-named
  file, the first `.h` file by name.)
- When the board starts with an older one than the most recent here (a
  calibration saved since the last F5), the camera terminal sends the most
  recent in that second. So every restart uses the latest calibration while the
  terminal runs.
- In the camera terminal, **l** loads any of them while the board runs, and the
  arm follows it.
- To go back to an older one, delete (or move away) the newer files.

See [saved calibrations](../../context/dual-board-debug.md#saved-calibrations).
