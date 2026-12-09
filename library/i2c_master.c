#include "i2c_master.h"

#define SDA 0U
#define SCL 1U

/* Half bits to wait for SCL to rise once released: the LSM303 never holds it
   low, so this only catches a wiring fault (100 us at 100 kHz). */
#define RISE_WAITS 20U

#if defined(I2C_MASTER_TEST)

#define drive(line, low) i2c_master_test_drive((line), (low))
#define level(line)      i2c_master_test_level(line)
#define wait_half()      i2c_master_test_wait()

void i2c_master_init(uint32_t hz) { (void)hz; }

#else

#include "xmc_gpio.h"

#ifndef I2C_MASTER_SDA_PORT
#define I2C_MASTER_SDA_PORT XMC_GPIO_PORT0
#define I2C_MASTER_SDA_PIN  5U
#endif
#ifndef I2C_MASTER_SCL_PORT
#define I2C_MASTER_SCL_PORT XMC_GPIO_PORT0
#define I2C_MASTER_SCL_PIN  11U
#endif

static XMC_GPIO_PORT_t *const ports[2] = { I2C_MASTER_SDA_PORT, I2C_MASTER_SCL_PORT };
static const uint8_t pins[2] = { I2C_MASTER_SDA_PIN, I2C_MASTER_SCL_PIN };
static uint32_t half_cycles;

/* Open drain: low pulls the line down, otherwise the pull-up takes it high. */
static void drive(unsigned line, bool low)
{
    if (low) { XMC_GPIO_SetOutputLow(ports[line], pins[line]); }
    else { XMC_GPIO_SetOutputHigh(ports[line], pins[line]); }
}

static bool level(unsigned line) { return XMC_GPIO_GetInput(ports[line], pins[line]) != 0U; }

/* Half a bit, timed on the CPU's cycle counter. */
static void wait_half(void)
{
    const uint32_t start = DWT->CYCCNT;
    while (DWT->CYCCNT - start < half_cycles) {}
}

void i2c_master_init(uint32_t hz)
{
    half_cycles = SystemCoreClock / (2U * hz);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const XMC_GPIO_CONFIG_t pin = {
        .mode = XMC_GPIO_MODE_OUTPUT_OPEN_DRAIN,
        .output_level = XMC_GPIO_OUTPUT_LEVEL_HIGH,
        .output_strength = XMC_GPIO_OUTPUT_STRENGTH_STRONG_SOFT_EDGE,
    };
    XMC_GPIO_Init(I2C_MASTER_SDA_PORT, I2C_MASTER_SDA_PIN, &pin);
    XMC_GPIO_Init(I2C_MASTER_SCL_PORT, I2C_MASTER_SCL_PIN, &pin);
}

#endif

/* Lets SCL go high, and waits for it to get there. */
static bool scl_up(void)
{
    drive(SCL, false);
    for (unsigned i = 0; i < RISE_WAITS && !level(SCL); i++) { wait_half(); }
    return level(SCL);
}

/* One clock with SDA let go (high) or pulled low; *read (if given) gets SDA
   while SCL is high. SCL starts and ends low. */
static bool clock_bit(bool high, bool *read)
{
    drive(SDA, !high);
    wait_half();
    if (!scl_up()) { return false; }
    wait_half();
    if (read) { *read = level(SDA); }
    drive(SCL, true);
    return true;
}

/* START, or a repeated START: SDA falls while SCL is high. A chip still
   holding SDA low (the board reset during a read) gets up to 9 clocks to let go. */
static bool start(void)
{
    drive(SDA, false);
    wait_half();
    if (!scl_up()) { return false; }
    for (unsigned i = 0; i < 9U && !level(SDA); i++) {
        drive(SCL, true);
        wait_half();
        if (!scl_up()) { return false; }
        wait_half();
    }
    if (!level(SDA)) { return false; }
    wait_half();
    drive(SDA, true);
    wait_half();
    drive(SCL, true);
    return true;
}

/* STOP: SDA rises while SCL is high; both lines are then let go. */
static void stop(void)
{
    drive(SDA, true);
    wait_half();
    (void)scl_up();
    wait_half();
    drive(SDA, false);
    wait_half();
}

/* True if the chip acknowledged. */
static bool write_byte(uint8_t byte)
{
    for (unsigned i = 0; i < 8U; i++) {
        if (!clock_bit(((byte << i) & 0x80U) != 0U, 0)) { return false; }
    }
    bool nack = true;
    return clock_bit(true, &nack) && !nack;
}

/* ack: more bytes wanted after this one. */
static bool read_byte(uint8_t *byte, bool ack)
{
    unsigned value = 0;
    for (unsigned i = 0; i < 8U; i++) {
        bool bit = false;
        if (!clock_bit(true, &bit)) { return false; }
        value = (value << 1) | (bit ? 1U : 0U);
    }
    *byte = (uint8_t)value;
    return clock_bit(!ack, 0);
}

bool i2c_master_write(void *context, uint8_t address, uint8_t reg, uint8_t value)
{
    (void)context;
    const bool ok = start() && write_byte((uint8_t)(address << 1)) && write_byte(reg) && write_byte(value);
    stop();
    return ok;
}

bool i2c_master_read(void *context, uint8_t address, uint8_t reg, uint8_t *data, unsigned count)
{
    (void)context;
    bool ok = start() && write_byte((uint8_t)(address << 1)) && write_byte(reg) && start() &&
              write_byte((uint8_t)((address << 1) | 1U));
    for (unsigned i = 0; ok && i < count; i++) { ok = read_byte(&data[i], i + 1U < count); }
    stop();
    return ok;
}
