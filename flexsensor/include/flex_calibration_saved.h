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
