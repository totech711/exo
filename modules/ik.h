#ifndef IK_H
#define IK_H

#include <stdbool.h>
#include <stdint.h>

void ik_run(void);

/* Enables torque on servos 2..6 and forgets the last commanded pose.
   Returns false if a torque command could not be sent. */
bool ik_init(void);

/* Moves the wrist axis to (x, y, z) mm with the hand level, at the configured
   speed limit, and returns after the move time. Prints the result, or the
   rejection reason without moving. Returns whether it moved. */
bool ik_move_to_xyz(float x, float y, float z);

/* The same, with the robotic hand palm down (servo 3 tilted
   ARM_HAND_PALM_DOWN_PITCH_DEG from level), then turned roll_deg (servo 2) and
   tilted pitch_deg (servo 3, + = fingers up), each limited to its servo's range. */
bool ik_move_to_pose(float x, float y, float z, float roll_deg, float pitch_deg);

typedef enum {
    IK_STEP_NO_POSE,    /* starting pose unknown: use ik_move_to_xyz() first */
    IK_STEP_REJECTED,   /* unreachable without changing hand orientation, or not sent */
    IK_STEP_ARRIVED,    /* already commanded there: nothing sent */
    IK_STEP_MOVING      /* one step started */
} ik_step_t;

/* Starts one short step of servos 2..6 toward (x, y, z) mm and returns without
   waiting. Call it again after period_ms, with the same or a different target.
   Each servo covers the same fraction of its remaining travel, so they stay
   together, and none needs more than the speed limit over period_ms. They get
   move_ms to do it: a little more than period_ms lets steps blend together, and
   does not raise the speed. Each step starts from where the last one should
   end; real servo positions are not measured. */
ik_step_t ik_step_to_xyz(float x, float y, float z, uint16_t period_ms, uint16_t move_ms);

/* The same, with the robotic hand palm down (servo 3 tilted
   ARM_HAND_PALM_DOWN_PITCH_DEG from level), then turned roll_deg (servo 2) and
   tilted pitch_deg (servo 3, + = fingers up), each limited to its servo's range
   (kin_solve_hand). Servos 2 and 3 keep to the speed limit too. */
ik_step_t ik_step_to_pose(float x, float y, float z, float roll_deg, float pitch_deg,
                          uint16_t period_ms, uint16_t move_ms);

/* Where the wrist axis is now (mm), from the last commanded positions of the
   base, shoulder and elbow. Stepping to it with ik_step_to_pose() moves only
   the hand (servos 2 and 3). False before the first move. */
bool ik_position(float *x, float *y, float *z);

/* Prints the last commanded positions of servos 2..6. */
void ik_print_position(void);

#endif
