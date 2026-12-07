/*
 * Saved camera calibration, loaded at startup.
 *
 * After a completed calibration (press c in the camera board's terminal), the
 * board prints a line starting with #define TRACK_CALIBRATION.
 * scripts/camera-terminal.py writes it at the end of this file, replacing any
 * older one; with screen, paste it here yourself. The next build (F5) starts
 * calibrated with it. Delete the line to start uncalibrated. Recalibrate after
 * moving or turning a camera. Without the line, tracking uses the hand frame
 * settings in hand_track.h (TRACK_DIST_*, TRACK_SCALE_*, ...) until calibrated.
 */

/* Saved by scripts/camera-terminal.py on 2026-12-05 02:45 */
#define TRACK_CALIBRATION { { -557.964417, -130.289078, -76.4880676, 97286.8906, -89.5507584, -70.0820694, -170.74559, 34604.2461, -0.74642843, -0.557356179, -0.363591373, 233.201523 }, { 84.4102554, -111.765396, -35.7804337, 3544.40479, 151.436417, -7.29868793, -155.732498, 1521.47607, 0.966211498, 0.00438920781, -0.257713079, -17.7921238 } }
