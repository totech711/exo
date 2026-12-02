#ifndef TRACK_RANGE_H
#define TRACK_RANGE_H

#include <stdbool.h>

/*
 * Hand tracking range, shared by both boards: wrist-axis targets in the IK
 * frame, whole mm. The camera board clamps to it; the arm ignores targets
 * outside it.
 *
 * Every whole-mm target in this box uses one IK pose (base facing the target,
 * elbow bent down, hand forward), so tracking never flips the arm. It is the
 * largest such box found (by volume, symmetric in y, z >= 0, z limits searched
 * in 2 mm steps) that does not need faster joint motion per mm than the earlier
 * x 100..150, y +-80, z 0..80 box.
 * x 90 already fails: the elbow reaches its limit. Depends on arm_config.h and
 * arm_calibration.c; tests/test_hand_track.c checks every target.
 *
 * Joints move together, so between two targets the wrist can leave the box
 * slightly (about z -2..95 mm in simulation). The hand hangs lower than the
 * wrist axis: check the table clearance.
 */
#define TRACK_X_MIN_MM 91
#define TRACK_X_MAX_MM 143
#define TRACK_Y_MIN_MM (-86)
#define TRACK_Y_MAX_MM 86
#define TRACK_Z_MIN_MM 0
#define TRACK_Z_MAX_MM 86

/* Arm home: the middle of the range, (117, 0, 43). */
#define TRACK_HOME_X_MM ((TRACK_X_MIN_MM + TRACK_X_MAX_MM) / 2)
#define TRACK_HOME_Y_MM ((TRACK_Y_MIN_MM + TRACK_Y_MAX_MM) / 2)
#define TRACK_HOME_Z_MM ((TRACK_Z_MIN_MM + TRACK_Z_MAX_MM) / 2)

static inline bool track_in_range(int x_mm, int y_mm, int z_mm)
{
    return x_mm >= TRACK_X_MIN_MM && x_mm <= TRACK_X_MAX_MM &&
           y_mm >= TRACK_Y_MIN_MM && y_mm <= TRACK_Y_MAX_MM &&
           z_mm >= TRACK_Z_MIN_MM && z_mm <= TRACK_Z_MAX_MM;
}

#endif
