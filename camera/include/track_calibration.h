/*
 * The camera calibration built in, and followed at startup.
 *
 * Saved calibrations live in calibration/arm/ at the repository root, one file
 * each, saved there by scripts/camera-terminal.py after every calibration run
 * (c, p or o). Each holds a "#define TRACK_CALIBRATION { ... }" line (the camera
 * models) and, once the hand orientation is calibrated, a
 * "#define TRACK_ORIENT_CALIBRATION { ... }" line.
 *
 * camera/Makefile picks the file (TRACK_CALIBRATION_FILE): the most recent (the
 * files are named by the time they were saved). Without any, tracking starts
 * uncalibrated and uses the hand frame settings in hand_track.h (TRACK_DIST_*,
 * TRACK_SCALE_*, ...). Recalibrate after moving or turning a camera.
 */

#ifdef TRACK_CALIBRATION_FILE
#include TRACK_CALIBRATION_FILE
#endif
