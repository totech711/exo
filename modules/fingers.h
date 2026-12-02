#ifndef FINGERS_H
#define FINGERS_H

#include <stdbool.h>
#include <stdint.h>
#include "../library/finger_packet.h"

/*
 * Hand board, DEMO=fingers: the five finger servos follow the glove board's
 * finger packets over XBee (glove board flexsensor/, DEMO=glove).
 *
 * Closure 0 is open and 1 is closed, the same pulse limits as the hand's other
 * modes: thumb 1100 -> 2400 us, the other fingers 2100 -> 600 us. Each finger
 * moves toward its newest target at most FINGERS_SPEED_PCT_S percent of its
 * travel per second. A finger whose valid bit is clear keeps its last target
 * (it holds once there; the status line shows it as --), and all fingers hold
 * when no packet has arrived for FINGERS_LINK_HOLD_MS.
 */

#define FINGERS_COUNT FINGER_PKT_FINGERS

#ifndef FINGERS_SPEED_PCT_S
#define FINGERS_SPEED_PCT_S 200
#endif
#if FINGERS_SPEED_PCT_S < 10 || FINGERS_SPEED_PCT_S > 2000
#error "FINGERS_SPEED_PCT_S must be 10..2000"
#endif
#ifndef FINGERS_LINK_HOLD_MS
#define FINGERS_LINK_HOLD_MS 250
#endif
#if FINGERS_LINK_HOLD_MS < 50 || FINGERS_LINK_HOLD_MS > 5000
#error "FINGERS_LINK_HOLD_MS must be 50..5000"
#endif
#define FINGERS_STEP_MS 20U     /* the servos are updated this often */

typedef struct {
    float closure[FINGERS_COUNT];   /* commanded now, 0..1 */
    float target[FINGERS_COUNT];
    bool has_target[FINGERS_COUNT];
    uint8_t commanded;              /* valid bits of the newest packet */
    bool any_packet;
    uint32_t last_packet_ms;
} fingers_state_t;

/* All fingers open, no targets. */
void fingers_init(fingers_state_t *state);

/* Takes the targets of the fingers whose valid bit is set. */
void fingers_receive(fingers_state_t *state, const finger_packet_t *packet, uint32_t now_ms);

/* Moves each finger toward its target for elapsed_ms. Returns false (nothing
   moves) while holding because packets stopped. */
bool fingers_step(fingers_state_t *state, uint32_t now_ms, uint32_t elapsed_ms);

/* Servo pulse for a closure. */
uint16_t fingers_pulse_us(unsigned finger, float closure);

void fingers_run(void);

#endif
