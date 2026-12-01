#ifndef PIXY_TO_ARM_H
#define PIXY_TO_ARM_H

#include <stdint.h>

// (displacement in mm / displacement in pixels)
#define A_x    1.5f
#define A_y    1.5f
#define A_z1   1.5f
#define A_z2   1.5f

// Arm's known start position in global (arm) coordinates, mm
// Origin: base rotation center (x, y), shoulder height (z); +z is up
// TODO: set to the arm's actual start pose
#define ARM_X0   0.0f
#define ARM_Y0   0.0f
#define ARM_Z0   0.0f


// Two of these per pixy cam (pos_old and pos_current)
// a and b represent the location in pixels
typedef struct {
    uint16_t a, b;
} pixy_pos;

// represents the distance in change in mm
// This is what we are sending the arm over XBee
typedef struct {
    float x_targ;
    float y_targ;
    float z_targ;
} target;

// Global target struct
extern target arm_target;


// Modify target from the pixy positions
// How long should the delay between pixy samples be? (Test later)
void pixy_to_targ(pixy_pos *xz_old, pixy_pos *yz_old, pixy_pos *xz_cur, pixy_pos *yz_cur);



#endif