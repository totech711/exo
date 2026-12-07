/*
 * Saved flex sensor calibration, loaded at startup by the glove board.
 *
 * After calibrating (press c, or 1-5 for one finger, in the glove board's
 * terminal), the board prints a line starting with #define FLEX_CALIBRATION.
 * scripts/glove-terminal.py writes it at the end of this file, replacing any
 * older one; with screen, paste it here yourself. The next build (F5) starts
 * with it. Delete the line to start uncalibrated. Calibrate again after moving a
 * sensor on the glove, or changing a divider resistor or the supply.
 */

/* Saved by scripts/glove-terminal.py on 2026-12-06 22:46 */
#define FLEX_CALIBRATION { { 1, 0.558108211, -0.621413469, -0.122856781, 2425.40723, 401.524475 }, { 1, 0.385096669, -0.410623074, 0.221901, 3251.20703, 351.43042 }, { 1, 0.507359862, -0.516476989, 0.0593603551, 1505.46692, 546.936401 }, { 1, 0.423400491, -0.420107484, 0.274078846, 1652.92212, 599.401184 }, { 1, 0.38874951, -0.473418534, 0.161635369, 1556.30505, 504.998413 } }
