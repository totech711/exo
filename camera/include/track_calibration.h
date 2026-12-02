/*
 * Saved camera calibration, loaded at startup.
 *
 * After calibrating (press c in the camera board's terminal), the board prints
 * a line starting with #define TRACK_CALIBRATION. Paste it at the end of this
 * file, replacing any older one, and rebuild. Recalibrate after moving or
 * turning a camera. Without the line, tracking uses the hand frame settings in
 * hand_track.h (TRACK_DIST_*, TRACK_SCALE_*, ...) until calibrated.
 */
