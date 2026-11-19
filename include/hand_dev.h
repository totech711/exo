#ifndef HAND_DEV_H
#define HAND_DEV_H

#include <stdint.h>
#include "xmc_ccu4.h"

// THUMB is 0, PINKY is 4
enum { THUMB, INDEX, MIDDLE, RING, PINKY, FINGER_COUNT };

// Translate flex angles (0 = straight, 90 = fully bent) to command pulse lengths (ms)
void angles_to_pulses(const uint8_t *finger_angles, float *pulses);

// Ramp the servos from start_pulses to target_pulses over HAND_DURATION_MS.
// start_pulses is updated to target_pulses when done.
void run_hand(XMC_CCU4_SLICE_t *const *timers, float *start_pulses, const float *target_pulses);

#endif
