# Glove calibrations

One file per glove calibration, saved by `scripts/glove-terminal.py`. Each holds
the `#define FLEX_CALIBRATION { … }` line the glove board prints after
calibrating.

- Each file is named by the time it was saved, such as `2026-12-09_15-42-10.h`,
  one finger (1–5) included. No file is ever replaced.
- The glove board is built with the most recent one and follows it at startup,
  about a second after it starts, without pressing Enter. (With no time-named
  file, the first `.h` file by name.)
- When the board starts with an older one than the most recent here (a
  calibration saved since the last F5), the glove terminal sends the most
  recent in that second. So every restart uses the latest calibration while the
  terminal runs.
- In the glove terminal, **l** loads any of them while the board runs.
- To go back to an older one, delete (or move away) the newer files.

See [glove calibration](../../context/glove-calibration.md#saved-calibrations).
