#ifndef I2C_MASTER_H
#define I2C_MASTER_H

/*
 * I2C master in software (the CPU toggles SDA and SCL), for the glove's LSM303
 * (library/lsm303.h). Default pins: SDA P0.5, SCL P0.11.
 *
 * Software, not a USIC channel: on the XMC4700 those two pins connect only to
 * USIC1 channel 0, which is the arm board's servo bus. Software I2C works on
 * any two pins, so the glove board can use it as is. Another board sets
 * I2C_MASTER_SDA_PORT/PIN and I2C_MASTER_SCL_PORT/PIN in its Makefile.
 *
 * Every wait has a time limit, so a missing or miswired chip makes a call return
 * false instead of hanging the board. A chip left holding SDA low (by a reset in
 * the middle of a read) is clocked free before the next transfer.
 *
 * The pins are open drain, so SDA and SCL need pull-ups to 3.3 V (the LSM303
 * breakouts have them; the XMC cannot pull up an output).
 */

#include <stdbool.h>
#include <stdint.h>

/* Sets up the pins. Call after cybsp_init(). */
void i2c_master_init(uint32_t hz);

/* One register write and a read of count registers from reg on, to the 7-bit
   address. False if the chip did not acknowledge or a line stayed low. In the
   shape lsm303_bus_t wants; context is unused. */
bool i2c_master_write(void *context, uint8_t address, uint8_t reg, uint8_t value);
bool i2c_master_read(void *context, uint8_t address, uint8_t reg, uint8_t *data, unsigned count);

#if defined(I2C_MASTER_TEST)
/* The host test (tests/test_i2c_master.c) is the bus: line 0 SDA, 1 SCL. */
void i2c_master_test_drive(unsigned line, bool low);
bool i2c_master_test_level(unsigned line);
void i2c_master_test_wait(void);
#endif

#endif
