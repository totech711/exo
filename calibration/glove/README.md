# Glove calibrations

One file per glove calibration, saved by `scripts/glove-terminal.py`. Each holds
the `#define FLEX_CALIBRATION { … }` line the glove board prints after
calibrating.

- `main.h` is the one the glove board is built with and follows at startup. If
  it is missing, the first file by name (the oldest) is used. The first
  calibration saved into an empty folder is named `main.h`.
- Every later calibration, one finger included, gets a new file named by the
  time it was saved, such as `2026-12-07_15-42-10.h`.
- In the glove terminal, **l** loads any of them while the board runs.
- To start with another one, copy it over `main.h` and press F5.

See [glove calibration](../../context/glove-calibration.md#saved-calibrations).
