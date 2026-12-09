#include "lsm303.h"

#include <stddef.h>

#define WHO_AM_I    0x0FU
#define CTRL1       0x20U   /* CTRL_REG1_A (DLHC, AGR, C), CTRL1 (D) */
#define CTRL2       0x21U   /* D: full scale */
#define CTRL4       0x23U   /* CTRL_REG4_A (DLHC, AGR, C) */
#define OUT_X_L     0x28U
#define AUTO_INC    0x80U   /* DLHC, AGR, D: read several registers in a row */

#define AGR_ID      0x33U
#define D_ID        0x49U
#define C_ID        0x41U

static bool read_id(const lsm303_bus_t *bus, uint8_t address, uint8_t *id)
{
    return bus->read(bus->context, address, WHO_AM_I, id, 1U);
}

/* Writes reg and reads it back. */
static bool set(const lsm303_t *dev, uint8_t reg, uint8_t value)
{
    uint8_t back = 0;
    return dev->bus.write(dev->bus.context, dev->address, reg, value) &&
           dev->bus.read(dev->bus.context, dev->address, reg, &back, 1U) && back == value;
}

bool lsm303_init(lsm303_t *dev, const lsm303_bus_t *bus)
{
    dev->bus = *bus;
    dev->chip = LSM303_NONE;
    dev->address = 0;
    dev->data_reg = OUT_X_L | AUTO_INC;

    uint8_t id = 0;
    if (read_id(bus, 0x19U, &id)) {
        /* DLHC or AGR: 100 Hz, x y z on (0x57); block update, high resolution,
           +-2 g (0x88). The DLHC has no WHO_AM_I, so anything but 0x33 is one. */
        dev->address = 0x19U;
        dev->chip = id == AGR_ID ? LSM303_AGR : LSM303_DLHC;
        if (set(dev, CTRL1, 0x57U) && set(dev, CTRL4, 0x88U)) { return true; }
    } else {
        static const uint8_t addresses[2] = { 0x1DU, 0x1EU };
        for (unsigned i = 0; i < 2U; i++) {
            if (!read_id(bus, addresses[i], &id)) { continue; }
            dev->address = addresses[i];
            if (id == D_ID) {
                /* D: 100 Hz, block update, x y z on (0x6F); +-2 g (0x00). */
                dev->chip = LSM303_D;
                if (set(dev, CTRL1, 0x6FU) && set(dev, CTRL2, 0x00U)) { return true; }
                break;
            }
            if (id == C_ID) {
                /* C: 100 Hz, block update, x y z on (0x3F); +-2 g with address
                   auto-increment (0x04). It has no auto-increment bit. */
                dev->chip = LSM303_C;
                dev->data_reg = OUT_X_L;
                if (set(dev, CTRL1, 0x3FU) && set(dev, CTRL4, 0x04U)) { return true; }
                break;
            }
        }
    }
    dev->chip = LSM303_NONE;
    return false;
}

bool lsm303_read(lsm303_t *dev, int16_t xyz[3])
{
    if (dev->chip == LSM303_NONE) { return false; }
    uint8_t data[6];
    if (!dev->bus.read(dev->bus.context, dev->address, dev->data_reg, data, 6U)) { return false; }
    for (unsigned i = 0; i < 3U; i++) {
        xyz[i] = (int16_t)(uint16_t)((uint16_t)data[2U * i] | ((uint16_t)data[2U * i + 1U] << 8));
    }
    return true;
}

const char *lsm303_name(lsm303_chip_t chip)
{
    switch (chip) {
    case LSM303_DLHC: return "LSM303DLHC";
    case LSM303_AGR:  return "LSM303AGR";
    case LSM303_D:    return "LSM303D";
    case LSM303_C:    return "LSM303C";
    default:          return "none";
    }
}
