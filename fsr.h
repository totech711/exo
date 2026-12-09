#ifndef FSR_H
#define FSR_H

#include "xmc_vadc.h"
#include <stdint.h>

#define FSR_NUM     3                           // FSRs on G0 CH0-CH4
#define FSR_ALL     ((1U << FSR_NUM) - 1U)      // bit mask of all FSR channels

// Hand contact state
typedef enum {
    FSR_NO_CONTACT = 0,     // no FSR over the boundary
    FSR_CONTACT_MADE,       // at least one FSR over the boundary
    FSR_OBJECT_HELD         // all 5 FSRs over the boundary
} fsr_state_t;


extern volatile fsr_state_t fsr_state;
extern volatile uint8_t     fsr_contact_count;
extern volatile uint8_t     fsr_contact_mask;

void fsr_init(void);

void fsr_object_held(void);



#endif
