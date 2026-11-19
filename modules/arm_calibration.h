#ifndef ARM_CALIBRATION_H
#define ARM_CALIBRATION_H

#include <stdbool.h>
#include <stdint.h>

/* Measured, piecewise-linear mappings. ID1 alone uses the nominal 0..240 deg
   mapping because it has not been measured. No extrapolation is permitted. */
bool arm_servo_units_limits(uint8_t id, uint16_t *minimum, uint16_t *maximum);
bool arm_servo_angle(uint8_t id, uint16_t units, float *degrees);
bool arm_servo_position(uint8_t id, float degrees, uint16_t *units);

/* Angular distance budget = raw distance * largest |deg/unit| on that path.
   Dividing this by speed bounds the modeled speed even when a servo linearly
   interpolates raw units across multiple calibration segments. */
bool arm_servo_speed_distance(uint8_t id, uint16_t from, uint16_t to, float *degrees);

#endif
