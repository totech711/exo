#ifndef FLEX_FIT_H
#define FLEX_FIT_H

#include <stdbool.h>

/*
 * Divider-shaped curve from one flex sensor's ADC reading to finger closure
 * (0 = open, 1 = closed):
 *
 *   u = (reading - mid) / half,   closure = (a + b u) / (1 + d u)
 *
 * mid and half put the calibrated readings at u = -1..1. A flex sensor's
 * resistance changes about evenly with bend, and the voltage divider that turns
 * it into a voltage curves the reading in exactly this form, with its pole (u =
 * -1/d) where the reading would reach 0 or 4095. Unlike a quadratic, it never
 * turns back on itself: between its pole and infinity it only rises or only
 * falls, and the pole is kept outside the readings it is used for.
 */

/* The fit is rejected if the pole is within this u: inside, or just outside,
   the calibrated readings. */
#define FLEX_POLE_U 1.05f
/* Readings past the calibrated range count as at most this far (u) past its
   middle, and at most halfway from its edge to the pole. */
#define FLEX_USE_U  1.25f

typedef struct {
    bool valid;
    float a, b, d, mid, half;
} flex_model_t;

/* Least squares fit to count pairs of a reading and the closure it should give.
   Returns false (and leaves the model not valid) if the readings do not change,
   there are fewer than 3, the fit is singular, or the pole is within FLEX_POLE_U. */
bool flex_fit(const float reading[], const float closure[], unsigned count, flex_model_t *model);

/* The curve's value for a reading, not limited to 0..1. Readings beyond the
   calibrated range are limited as described at FLEX_USE_U. */
float flex_curve(const flex_model_t *model, float reading);

/* Closure for a reading: the curve, limited to 0..1. */
float flex_closure(const flex_model_t *model, float reading);

#endif
