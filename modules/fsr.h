#ifndef FSR_H
#define FSR_H

/*
 * Fingertip force sensors (FSRs) on the arm board: contact detection by ADC
 * boundary interrupts, shown on the user LEDs. From the exo_fsr branch
 * (af9cfb8). The ADC setup is in design.modus: VADC group 0 channels 0..2 on
 * P14.0..P14.2, scanned continuously. A finger is in contact above
 * FSR_CONTACT_COUNTS (of 4095) and released at FSR_RELEASE_COUNTS or below, so
 * a reading near one threshold can't flicker (context/fsr.md). fsr_init() sets
 * the contact threshold, replacing design.modus's group boundary (400).
 */

#include <stdint.h>

#ifndef FSR_CONTACT_COUNTS
#define FSR_CONTACT_COUNTS 250      // contact above this (ADC counts of 4095)
#endif
#ifndef FSR_RELEASE_COUNTS
#define FSR_RELEASE_COUNTS 150      // release at or below this
#endif

#define FSR_NUM     3                           // FSRs on G0 CH0-CH2 (P14.0-P14.2)
#define FSR_ALL     ((1U << FSR_NUM) - 1U)      // bit mask of all FSR channels

// Hand contact state
typedef enum {
    FSR_NO_CONTACT = 0,     // no FSR over the boundary
    FSR_CONTACT_MADE,       // at least one FSR over the boundary
    FSR_OBJECT_HELD         // all FSR_NUM FSRs over the boundary
} fsr_state_t;


extern volatile fsr_state_t fsr_state;
extern volatile uint8_t     fsr_contact_count;
extern volatile uint8_t     fsr_contact_mask;

void fsr_init(void);

void fsr_object_held(void);



#endif
