#ifndef GLOVE_ADC_H
#define GLOVE_ADC_H

#include <stdbool.h>
#include <stdint.h>
#include "glove_track.h"

/* The five flex sensors on VADC group 0, channels 0..4 (P14.0..P14.4), result
   registers 0..4, 12-bit (0..4095). */

void glove_adc_init(void);

/* Converts all five once. Returns false if any did not finish (raw[] then only
   partly written). */
bool glove_adc_read(uint32_t raw[GLOVE_FINGERS]);

#endif
