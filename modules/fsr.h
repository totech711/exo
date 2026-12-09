#ifndef FSR_H
#define FSR_H

/*
 * Fingertip force sensors (FSRs) on the arm board, shown on the user LEDs: LED1
 * while at least one FSR is in contact, LED2 too while all of them are. From
 * the exo_fsr branch (af9cfb8); see context/fsr.md.
 *
 * At startup, and whenever user button 1 is pressed, the board takes each
 * FSR's resting reading for FSR_TARE_MS with nothing touching; both LEDs are on
 * meanwhile. From then on an FSR is in contact once its reading has stayed
 * more than FSR_CONTACT_MARGIN above its resting reading for FSR_HOLD_MS, and
 * released once it has stayed at most FSR_RELEASE_MARGIN above it for
 * FSR_HOLD_MS. So a preloaded sensor doesn't count as touching, and a spike or
 * a reading wavering near a threshold changes nothing. A 1 ms timer interrupt
 * (CCU40 slice 0) does the checking; the ADC (design.modus) scans VADC group 0
 * channels 0..2 (P14.0..P14.2) continuously.
 */

#include <stdbool.h>
#include <stdint.h>

#ifndef FSR_CONTACT_MARGIN
#define FSR_CONTACT_MARGIN 500      // contact more than this above rest (ADC counts of 4095)
#endif
#ifndef FSR_RELEASE_MARGIN
#define FSR_RELEASE_MARGIN 200      // released at most this above rest
#endif
#ifndef FSR_HOLD_MS
#define FSR_HOLD_MS 30              // a reading must stay past a threshold this long
#endif
#ifndef FSR_TARE_MS
#define FSR_TARE_MS 500             // resting readings are averaged over this long
#endif

#define FSR_NUM     3                           // FSRs on G0 CH0-CH2 (P14.0-P14.2)
#define FSR_ALL     ((1U << FSR_NUM) - 1U)      // bit mask of all FSR channels

// Hand contact state
typedef enum {
    FSR_NO_CONTACT = 0,     // no FSR in contact
    FSR_CONTACT_MADE,       // at least one FSR in contact
    FSR_OBJECT_HELD         // every FSR in use in contact
} fsr_state_t;

extern volatile fsr_state_t fsr_state;
extern volatile uint8_t     fsr_contact_count;  // FSRs in contact
extern volatile uint8_t     fsr_contact_mask;   // bit n: FSR n+1 in contact
extern volatile uint8_t     fsr_used_mask;      // bit n: FSR n+1 in use (room above its rest)
extern volatile uint16_t    fsr_rest[FSR_NUM];  // resting readings from the last tare
extern volatile uint16_t    fsr_reading[FSR_NUM];   // latest readings, every millisecond
extern volatile uint16_t    fsr_tares;          // resting readings finished (startup counts)
extern volatile bool        fsr_taring;         // resting readings being taken now

// Takes the resting readings (FSR_TARE_MS, before returning), prints them on
// the debug UART, then keeps checking every millisecond by interrupt.
void fsr_init(void);

void fsr_object_held(void);

#endif
