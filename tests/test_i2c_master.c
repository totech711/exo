/* The software I2C master (library/i2c_master.c) against a simulated LSM303
   at the pin level: the chip watches SDA and SCL change and answers the way the
   real one does (acknowledges, register pointer, auto-increment, repeated
   START), so the LSM303 driver runs over it unchanged. Also: no chip, a line
   stuck low, and a chip left holding SDA low. */

#include "library/i2c_master.h"
#include "library/lsm303.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

/* ---- The bus: wired AND of what the master and the chip pull low ---- */

static bool master_low[2];
static bool chip_sda_low;
static bool scl_stuck;          /* SCL shorted low */
static unsigned sda_stuck;      /* SDA held low until this many more SCL rises (UINT_MAX: always) */
static unsigned long waits;

static bool level_of(unsigned line)
{
    if (line == 1U) { return !master_low[1] && !scl_stuck; }
    return !master_low[0] && !chip_sda_low && sda_stuck == 0U;
}

/* ---- The chip: an LSM303AGR at 0x19 ---- */

typedef enum { IDLE, RECEIVE, SEND } chip_state_t;
static struct {
    uint8_t address;
    uint8_t reg[128];
    chip_state_t state;
    unsigned bit;           /* bits of this byte done; 8 = the acknowledge clock */
    uint8_t byte;
    int receiving;          /* 0 address, 1 register, 2 data */
    bool addressed, master_ack;
    uint8_t pointer;
    bool increment;
    unsigned starts, stops;
} chip;

static uint8_t chip_register(uint8_t r) { return r == 0x0FU ? 0x33U : chip.reg[r & 0x7FU]; }

static void load_next(void)
{
    chip.byte = chip_register(chip.pointer);
    if (chip.increment) { chip.pointer = (uint8_t)((chip.pointer + 1U) & 0x7FU); }
    chip.bit = 0;
    chip_sda_low = (chip.byte & 0x80U) == 0U;
}

static void chip_sees(bool sda_was, bool scl_was)
{
    const bool sda = level_of(0), scl = level_of(1);
    if (scl && scl_was && sda_was && !sda) {            /* START */
        chip.state = RECEIVE;
        chip.receiving = 0;
        chip.bit = 0;
        chip.byte = 0;
        chip_sda_low = false;
        chip.starts++;
        return;
    }
    if (scl && scl_was && !sda_was && sda) {            /* STOP */
        chip.state = IDLE;
        chip_sda_low = false;
        chip.stops++;
        return;
    }
    if (!scl_was && scl) {                              /* SCL rises: read SDA */
        if (sda_stuck > 0U && sda_stuck != ~0U) { sda_stuck--; }
        if (chip.state == RECEIVE && chip.bit < 8U) {
            chip.byte = (uint8_t)((chip.byte << 1) | (sda ? 1U : 0U));
            chip.bit++;
        } else if (chip.state == SEND && chip.bit == 8U) {
            chip.master_ack = !sda;
        }
        return;
    }
    if (!(scl_was && !scl)) { return; }                 /* only SCL falling is left */
    if (chip.state == RECEIVE) {
        if (chip.bit == 8U) {                           /* a byte in: acknowledge it? */
            bool ack = true;
            if (chip.receiving == 0) {
                chip.addressed = (chip.byte >> 1) == chip.address;
                ack = chip.addressed;
            } else if (chip.receiving == 1) {
                chip.pointer = chip.byte & 0x7FU;
                chip.increment = (chip.byte & 0x80U) != 0U;
            } else {
                chip.reg[chip.pointer] = chip.byte;
                if (chip.increment) { chip.pointer = (uint8_t)((chip.pointer + 1U) & 0x7FU); }
            }
            chip_sda_low = ack;
            chip.bit = 9;
        } else if (chip.bit == 9U) {                    /* acknowledge clock over */
            chip_sda_low = false;
            if (!chip.addressed) { chip.state = IDLE; return; }
            if (chip.receiving == 0 && (chip.byte & 1U)) {
                chip.state = SEND;
                load_next();
                return;
            }
            chip.receiving = chip.receiving < 2 ? chip.receiving + 1 : 2;
            chip.bit = 0;
            chip.byte = 0;
        }
    } else if (chip.state == SEND) {
        if (chip.bit < 7U) {
            chip.bit++;
            chip_sda_low = ((chip.byte << chip.bit) & 0x80U) == 0U;
        } else if (chip.bit == 7U) {
            chip.bit = 8;
            chip_sda_low = false;                       /* the master acknowledges */
        } else if (chip.master_ack) {
            load_next();
        } else {
            chip.state = IDLE;
        }
    }
}

void i2c_master_test_drive(unsigned line, bool low)
{
    const bool sda = level_of(0), scl = level_of(1);
    master_low[line] = low;
    chip_sees(sda, scl);
}

bool i2c_master_test_level(unsigned line) { return level_of(line); }
void i2c_master_test_wait(void) { waits++; }

static void reset_bus(uint8_t address)
{
    memset(&chip, 0, sizeof(chip));
    memset(master_low, 0, sizeof(master_low));
    chip.address = address;
    chip_sda_low = false;
    scl_stuck = false;
    sda_stuck = 0;
    waits = 0;
    const int16_t xyz[3] = { 1234, -5678, 16000 };
    for (unsigned i = 0; i < 3U; i++) {
        chip.reg[0x28U + 2U * i] = (uint8_t)((uint16_t)xyz[i] & 0xFFU);
        chip.reg[0x29U + 2U * i] = (uint8_t)((uint16_t)xyz[i] >> 8);
    }
}

static bool idle(void) { return level_of(0) && level_of(1) && chip.state == IDLE; }

int main(void)
{
    const lsm303_bus_t bus = { i2c_master_write, i2c_master_read, 0 };
    lsm303_t dev;
    int16_t xyz[3];
    i2c_master_init(100000U);

    /* The LSM303 driver over the pins: found, set up, read. */
    reset_bus(0x19U);
    assert(lsm303_init(&dev, &bus) && dev.chip == LSM303_AGR);
    assert(chip.reg[0x20] == 0x57U && chip.reg[0x23] == 0x88U);
    chip.starts = chip.stops = 0;
    assert(lsm303_read(&dev, xyz) && xyz[0] == 1234 && xyz[1] == -5678 && xyz[2] == 16000);
    assert(idle() && chip.starts == 2U && chip.stops == 1U);   /* a read uses a repeated START */
    /* One 6-byte read: 9 bytes of 9 bits, 2 half bits each, plus START, repeated
       START and STOP: under 1 ms at 100 kHz. */
    waits = 0;
    assert(lsm303_read(&dev, xyz));
    printf("  LSM303AGR found, set up and read over the pins; a reading takes %lu half bits (%.2f ms at 100 kHz)\n",
           waits, waits * 0.005);
    assert(waits < 200U);

    /* Another address: nothing answers, quickly. */
    uint8_t byte = 0;
    waits = 0;
    assert(!i2c_master_read(0, 0x1DU, 0x0FU, &byte, 1U) && idle() && waits < 40U);
    const unsigned long no_chip = waits;
    assert(!i2c_master_write(0, 0x1EU, 0x20U, 0x00U) && idle());
    reset_bus(0x2AU);
    assert(!lsm303_init(&dev, &bus) && dev.chip == LSM303_NONE);

    /* SCL shorted low: fails within a few hundred us, never hangs. */
    reset_bus(0x19U);
    scl_stuck = true;
    assert(!i2c_master_read(0, 0x19U, 0x0FU, &byte, 1U));
    printf("  no chip: refused after %lu half bits; SCL stuck low: refused after %lu half bits\n", no_chip, waits);
    assert(waits <= 3U * 20U + 10U);
    scl_stuck = false;

    /* SDA held low by a chip cut off mid-read: clocked free, then it works. */
    reset_bus(0x19U);
    sda_stuck = 5;
    assert(i2c_master_read(0, 0x19U, 0x0FU, &byte, 1U) && byte == 0x33U && idle());
    reset_bus(0x19U);
    sda_stuck = ~0U;    /* never lets go */
    assert(!i2c_master_read(0, 0x19U, 0x0FU, &byte, 1U));
    sda_stuck = 0;
    puts("  SDA held low: freed with up to 9 clocks; held for good: refused");

    puts("PASS: software I2C on the pins (LSM303 found, set up and read; no chip; SCL stuck; SDA held and freed)");
    return 0;
}
