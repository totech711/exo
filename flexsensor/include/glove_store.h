#ifndef GLOVE_STORE_H
#define GLOVE_STORE_H

/*
 * The glove's calibrations kept in its own flash, so they survive unplugging
 * and flashing. Whenever the glove starts using a calibration during a run (made
 * with c, 1-5, a or u, or z for the IMU, or loaded from the glove terminal), it
 * is written here, together with the name of the calibration built into the
 * firmware at that time. At startup the glove uses the stored one while the
 * firmware still has that same built-in calibration, even after flashing it
 * again; a firmware built with another one (a newer file in calibration/glove/
 * or calibration/imu/) starts from its own.
 *
 * The flash holds a log of 256-byte records (one page each) in one sector: a new
 * record goes in the next empty page, and when the sector is full it is erased
 * and the latest record of each kind written back. Board-independent: the board
 * gives the sector (glove_flash.h).
 */

#include <stdbool.h>
#include <stdint.h>

#define GLOVE_STORE_PAGE   256U     /* bytes per record (a flash page) */
#define GLOVE_STORE_VALUES 30U      /* most numbers in a record */
#define GLOVE_STORE_NAME   64U      /* the built-in name kept, with its end (longer is cut) */
#define GLOVE_STORE_FROM   48U      /* where it came from, with its end (longer is cut) */

typedef enum { GLOVE_STORE_FINGERS = 1, GLOVE_STORE_IMU = 2 } glove_store_kind_t;

/* A flash sector that reads as zero bytes once erased, as the XMC4's does. */
typedef struct {
    const volatile uint8_t *base;   /* the sector as read; word aligned */
    uint32_t size;                  /* bytes, a multiple of GLOVE_STORE_PAGE */
    bool (*erase)(void);            /* the whole sector */
    bool (*program)(uint32_t offset, const uint32_t words[GLOVE_STORE_PAGE / 4U]);   /* one erased page */
} glove_flash_t;

/* Reads what the sector holds. NULL: nothing is kept (get finds nothing, put fails). */
void glove_store_init(const glove_flash_t *flash);

/* The calibration of that kind stored while the firmware's built-in one was
   built_in (its name), and where it came from. False if there is none, or it
   was stored with another built-in calibration or another count. */
bool glove_store_get(glove_store_kind_t kind, const char *built_in, float values[], unsigned count,
                     char *from, unsigned from_size);

/* Keeps it (nothing is written if it is already the stored one). False if it
   could not be written. */
bool glove_store_put(glove_store_kind_t kind, const char *built_in, const float values[], unsigned count,
                     const char *from);

/* The sector is full: the next put erases it first, which takes seconds. */
bool glove_store_full(void);

#endif
