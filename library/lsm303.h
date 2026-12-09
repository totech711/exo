#ifndef LSM303_H
#define LSM303_H

/*
 * LSM303 accelerometer on the glove, over I2C: finds which LSM303 it is,
 * sets it to 100 readings per second at +-2 g, and reads the three axes.
 * The magnetometer is not used (the servo motors would disturb it).
 *
 * Handled: LSM303DLHC and LSM303AGR (accelerometer at 0x19), LSM303D (0x1D or
 * 0x1E) and LSM303C (0x1D). Only the direction of the reading is used
 * (library/hand_tilt.h), so each chip's scale does not matter.
 *
 * The bus is the caller's: no hardware here, so it runs on any board (the arm
 * board now, the glove board later) and in the host tests.
 */

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    /* Writes one register. False if the chip did not acknowledge. */
    bool (*write)(void *context, uint8_t address, uint8_t reg, uint8_t value);
    /* Reads count registers from reg on (reg already has any auto-increment bit). */
    bool (*read)(void *context, uint8_t address, uint8_t reg, uint8_t *data, unsigned count);
    void *context;
} lsm303_bus_t;

typedef enum {
    LSM303_NONE,
    LSM303_DLHC,    /* 0x19, no WHO_AM_I */
    LSM303_AGR,     /* 0x19, WHO_AM_I 0x33 */
    LSM303_D,       /* 0x1D or 0x1E, WHO_AM_I 0x49 */
    LSM303_C        /* 0x1D, WHO_AM_I 0x41 */
} lsm303_chip_t;

typedef struct {
    lsm303_bus_t bus;
    lsm303_chip_t chip;
    uint8_t address;        /* 7-bit */
    uint8_t data_reg;       /* first output register, with the auto-increment bit if needed */
} lsm303_t;

/* Finds the chip and starts it. False (chip LSM303_NONE) if none answers or it
   does not keep its settings. */
bool lsm303_init(lsm303_t *dev, const lsm303_bus_t *bus);

/* The latest reading, raw counts (x, y, z as printed on the chip). */
bool lsm303_read(lsm303_t *dev, int16_t xyz[3]);

/* "LSM303AGR" and so on; "none" for LSM303_NONE. */
const char *lsm303_name(lsm303_chip_t chip);

#endif
