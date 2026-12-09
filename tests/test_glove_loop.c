#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "xmc_uart.h"

/* Runs the real glove board main loop (DEMO=glove) with simulated flex sensors,
   clock, keys and XBee. A simulated user copies the hand's pose during
   calibration, then holds chosen poses. */

static int test_printf(const char *format, ...) __attribute__((format(printf, 1, 2)));

#define printf test_printf
#define _write glove_write
#include "flexsensor/source/glove.c"
#undef printf

XMC_USIC_CH_t test_uart;
XMC_USIC_CH_t test_terminal_uart;

/* The glove's flash sector for kept calibrations (glove_store.h): 8 pages here.
   run() starts with it erased (a board never used); restart() keeps it, as
   unplugging the glove or flashing the same firmware does. */
static uint32_t sector[8U * GLOVE_STORE_PAGE / 4U];
static bool sector_erase(void) { memset(sector, 0, sizeof(sector)); return true; }
static bool sector_program(uint32_t offset, const uint32_t words[GLOVE_STORE_PAGE / 4U])
{
    assert(offset % GLOVE_STORE_PAGE == 0U && offset < sizeof(sector));
    for (unsigned i = 0; i < GLOVE_STORE_PAGE / 4U; i++) {
        assert(sector[offset / 4U + i] == 0U);          /* only erased pages are written */
        sector[offset / 4U + i] = words[i];
    }
    return true;
}
const char *glove_flash_open(glove_flash_t *flash)
{
    flash->base = (const volatile uint8_t *)sector;
    flash->size = sizeof(sector);
    flash->erase = sector_erase;
    flash->program = sector_program;
    return 0;
}

#define MAX_PACKETS 1200U

static uint64_t now_us, end_us;
static jmp_buf finished;
static char output[65536];
static size_t output_length;
static struct { uint32_t t; finger_packet_t p; } packets[MAX_PACKETS];
static unsigned packet_count;
static finger_parser_t parser;

/* What happens, chosen by each test. */
static const char *keys;
static uint32_t key_ms[800];
static unsigned keys_used;
static bool terminal_irq_enabled;
/* Sensor faults: finger f reads value from from_ms until to_ms. 3000 is a
   sensor stuck at one value; 5 a flex lead off (the resistor pulls to 0). */
static struct { uint32_t from_ms, to_ms, value; } fault[GLOVE_FINGERS];
static void set_fault(unsigned f, uint32_t from_ms, uint32_t to_ms, uint32_t value)
{
    fault[f].from_ms = from_ms;
    fault[f].to_ms = to_ms;
    fault[f].value = value;
}
static uint32_t user_moves_ms;          /* until then the user copies the hand... */
static double user_spot[2];             /* ...then holds these closures, 3 s each */

/* The same simulated sensors and hand as tests/test_glove.c. */
typedef struct { double r0, k, curve, rf, hysteresis; } sensor_t;
static const sensor_t sensors[GLOVE_FINGERS] = {
    { 30e3, 1.5, 1.10, 47e3, 0.04 }, { 25e3, 1.8, 1.15, 47e3, 0.04 }, { 27e3, 2.2, 1.05, 33e3, 0.03 },
    { 24e3, 1.6, 1.20, 10e3, 0.05 }, { 26e3, 1.9, 1.10, 47e3, 0.04 },
};
static float sense(const sensor_t *s, double degrees)
{
    double t = degrees / 90.0;
    double r = s->r0 * (1.0 + s->k * copysign(pow(fabs(t), s->curve), t));
    return (float)(4095.0 * s->rf / (s->rf + r));
}
static double hand_degrees(double closure) { return 90.0 * (closure + 0.15 * sin(M_PI * closure)); }

static uint32_t ms_now(void) { return (uint32_t)(now_us / 1000U); }

static int test_printf(const char *format, ...)
{
    char line[512];
    va_list args;
    va_start(args, format);
    int n = vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    assert(n >= 0 && (size_t)n < sizeof(line) && output_length + (size_t)n < sizeof(output));
    memcpy(&output[output_length], line, (size_t)n + 1U);
    output_length += (size_t)n;
    return n;
}

bool glove_clock_init(void) { return true; }
/* A key is received once its time comes. */
static bool key_due(void) { return keys != NULL && keys[keys_used] != '\0' && ms_now() >= key_ms[keys_used]; }

uint32_t glove_clock_ms(void)
{
    now_us += 100U;
    if (now_us >= end_us) { longjmp(finished, 1); }
    if (terminal_irq_enabled && key_due()) {
        /* The terminal UART holds a byte: its receive interrupt runs. */
        test_terminal_uart.RBUFSR = USIC_CH_RBUFSR_RDV0_Msk;
        test_terminal_receive_handler();
        assert(test_terminal_uart.RBUFSR == 0U);
    }
    return ms_now();
}

void xbee_tx_init(void) {}
bool xbee_send(const uint8_t *data, size_t len)
{
    assert(len == FINGER_PKT_SIZE && packet_count < MAX_PACKETS);
    finger_packet_t p;
    for (size_t i = 0; i < len; i++) { assert(finger_parser_feed(&parser, data[i], &p) == (i + 1U == len)); }
    packets[packet_count].t = ms_now();
    packets[packet_count++].p = p;
    return true;
}

/* The user's finger closure now: copying the newest pose sent to the hand. */
static double user_closure(unsigned f)
{
    if (ms_now() >= user_moves_ms) { return user_spot[ms_now() >= user_moves_ms + 3000U]; }
    for (unsigned i = packet_count; i-- > 0U;) {
        if (packets[i].p.valid & (1U << f)) { return packets[i].p.closure[f] / (double)FINGER_CLOSED; }
    }
    return 0.0;
}

void glove_adc_init(void) {}
bool glove_adc_read(uint32_t raw[GLOVE_FINGERS])
{
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        double noise = 3.0 * sin(0.37 * (double)now_us + f);
        raw[f] = ms_now() >= fault[f].from_ms && ms_now() < fault[f].to_ms ? fault[f].value
               : (uint32_t)lround(sense(&sensors[f], hand_degrees(user_closure(f))) + noise);
    }
    return true;
}

void XMC_UART_CH_ClearStatusFlag(XMC_USIC_CH_t *uart, uint32_t flags) { (void)uart; (void)flags; }
uint16_t XMC_UART_CH_GetReceivedData(XMC_USIC_CH_t *uart)
{
    assert(uart == &test_terminal_uart && key_due());
    const char key = keys[keys_used++];
    test_terminal_uart.RBUFSR = key_due() ? USIC_CH_RBUFSR_RDV0_Msk : 0U;    /* every due key at once */
    return (uint16_t)key;
}
void NVIC_SetPriority(int irq, unsigned priority) { (void)irq; (void)priority; }
void NVIC_EnableIRQ(int irq)
{
    assert(irq == CYBSP_DEBUG_UART_RECEIVE_EVENT_IRQN);
    terminal_irq_enabled = true;
}
void NVIC_DisableIRQ(int irq) { (void)irq; assert(0); }
void XMC_UART_CH_Transmit(XMC_USIC_CH_t *uart, uint16_t data) { (void)uart; (void)data; assert(0); }

#if defined(GLOVE_IMU)
/* The IMU (library/hand_imu.c, tested in tests/test_hand_imu.c): no reading for
   the first 600 ms, then roll 12.34 and pitch -45.6, with the roll unknown
   (fingers too steep) from 1500 ms on. */
static char imu_keys[16];
static unsigned imu_key_count;
void i2c_master_init(uint32_t hz) { assert(hz == 100000U); }
bool i2c_master_write(void *context, uint8_t address, uint8_t reg, uint8_t value)
{
    (void)context; (void)address; (void)reg; (void)value;
    return false;
}
bool i2c_master_read(void *context, uint8_t address, uint8_t reg, uint8_t *data, unsigned count)
{
    (void)context; (void)address; (void)reg; (void)data; (void)count;
    return false;
}
void hand_imu_init(const hand_imu_config_t *config, uint32_t now_ms)
{
    assert(config->bus.write == i2c_master_write && config->bus.read == i2c_master_read && now_ms < 10U);
#ifdef IMU_CALIBRATION_FILE
    if (strcmp(config->mount_from, "stored on the glove (loaded from the glove terminal)") == 0) {
        /* kept since the terminal sent { 1, 0, 0, 0, 1, 0, 0, 0, 1 } */
        assert(config->mount != 0 && config->mount[0] == 1.0f && config->mount[1] == 0.0f);
    } else {
        /* calibration/imu/test.h, built in: { 0, 1, 0, -1, 0, 0, 0, 0, 1 } */
        assert(config->mount != 0 && config->mount[1] == 1.0f && config->mount[3] == -1.0f);
        assert(strcmp(config->mount_from, "calibration/imu/test.h") == 0);
    }
#else
    assert(config->mount == 0 && strcmp(config->mount_from, "none") == 0);
#endif
    assert(strstr(config->save_text, "The glove terminal saves it as a new file in calibration/imu/"));
    config->print("IMU: found %s at 0x%02X\n", "LSM303AGR", 0x19U);
}
/* A line is a mounting here if it has these numbers (tested in test_hand_imu.c). */
static unsigned mounts_set;
bool hand_imu_parse_mount(const char *line, float mount[9])
{
    if (strncmp(line, HAND_IMU_LINE, strlen(HAND_IMU_LINE)) != 0 || !strstr(line, "{ 1, 0, 0, 0, 1, 0, 0, 0, 1 }")) {
        return false;
    }
    for (unsigned i = 0; i < 9U; i++) { mount[i] = (i % 4U == 0U) ? 1.0f : 0.0f; }
    return true;
}
void hand_imu_set_mount(const float mount[9], const char *from)
{
    assert(mount[0] == 1.0f && mount[1] == 0.0f && strstr(from, "glove terminal"));
    mounts_set++;
}
void hand_imu_poll(uint32_t now_ms) { (void)now_ms; }
void hand_imu_on_calibrated(void (*calibrated)(const float mount[9])) { assert(calibrated != 0); }
bool hand_imu_calibrating(void) { return false; }
bool hand_imu_key(char key)
{
    if (key != 'z' && key != 't' && key != 'i') { return false; }
    assert(imu_key_count < sizeof(imu_keys) - 1U);
    imu_keys[imu_key_count++] = key;
    return true;
}
bool hand_imu_angles(tilt_angles_t *angles)
{
    if (ms_now() < 600U) { return false; }
    angles->roll_deg = 12.34f;
    angles->pitch_deg = -45.6f;
    angles->roll_ok = ms_now() < 1500U;
    return true;
}
#endif

/* Starts the glove (its kept calibrations as they are) and runs it until then. */
static void restart(uint32_t until_ms)
{
    now_us = 0;
    end_us = (uint64_t)until_ms * 1000U;
    packet_count = keys_used = 0;
    terminal_irq_enabled = false;
    rx_head = rx_tail = 0;
    output_length = 0;
    output[0] = '\0';
    finger_parser_reset(&parser);
    if (setjmp(finished) == 0) { glove_run(); }
    keys = NULL;
}

/* The same, on a glove that has kept no calibration. */
static void run(uint32_t until_ms)
{
    memset(sector, 0, sizeof(sector));
    restart(until_ms);
}

/* All packets in [from, to) have these valid bits and closures within tol of
   closure[f] (per mille) for the valid fingers. */
static bool each_near(uint32_t from, uint32_t to, uint8_t valid, const double closure[GLOVE_FINGERS], unsigned tol)
{
    unsigned n = 0;
    for (unsigned i = 0; i < packet_count; i++) {
        if (packets[i].t < from || packets[i].t >= to) { continue; }
        if (packets[i].p.valid != valid) { return false; }
        for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
            if ((valid & (1U << f)) && abs((int)packets[i].p.closure[f] - (int)lround(closure[f] * FINGER_CLOSED)) > (int)tol) {
                return false;
            }
        }
        n++;
    }
    return n > 0U;
}

/* The same closure for every finger. */
static bool all_near(uint32_t from, uint32_t to, uint8_t valid, double closure, unsigned tol)
{
    const double each[GLOVE_FINGERS] = { closure, closure, closure, closure, closure };
    return each_near(from, to, valid, each, tol);
}

/* c, then Enter for each pose every 1.5 s, then Enter to follow. Returns when following starts. */
static uint32_t calibrate_and_follow(void)
{
    static char list[FLEX_CAL_POINTS + 3U];
    list[0] = 'c';
    memset(&list[1], '\r', FLEX_CAL_POINTS + 1U);
    list[FLEX_CAL_POINTS + 2U] = '\0';
    keys = list;
    for (unsigned i = 0; i < FLEX_CAL_POINTS + 2U; i++) { key_ms[i] = 1000U + 1500U * i; }
    return key_ms[FLEX_CAL_POINTS + 1U];
}

/* The same key at time ms for each character of text. */
static void type_at(uint32_t ms, const char *text)
{
    keys = text;
    for (size_t i = 0; text[i] != '\0'; i++) {
        assert(i < sizeof(key_ms) / sizeof(key_ms[0]));
        key_ms[i] = ms;
    }
}

int main(void)
{
#if defined(GLOVE_IMU) && defined(FLEX_CALIBRATION_FILE)
    /* Both calibrations built in. The glove terminal sends the newest saved IMU
       calibration in the first second: it is used, and the fingers still follow
       1 s after startup. A broken IMU line is refused. */
    type_at(300, "#define IMU_MOUNT { 1, 0, 0, 0, 1, 0, 0, 0, 1 }\r#define IMU_MOUNT { 1, 0 }\r");
    run(2000);
    assert(strstr(output, "Built-in calibration: calibration/glove/test.h\n"
                          "Built-in IMU calibration: calibration/imu/test.h\n"));
    assert(mounts_set == 1U && strstr(output, "\nIMU calibration loaded.\nKept on the glove"));
    assert(strstr(output, "Not loaded: that is not a complete IMU calibration line. The IMU mounting stays."));
    assert(strstr(output, "\nFollowing: the hand copies your fingers. s = stop\n"));
    for (unsigned i = 0; i < packet_count; i++) {
        assert((packets[i].p.valid & FINGER_ALL_VALID) == (packets[i].t < 1000U ? 0U : 0x15U));
    }

    /* Restarted: the IMU calibration loaded is kept; the fingers' built-in one is used. */
    restart(1500);
    assert(strstr(output, "Built-in calibration: calibration/glove/test.h\n"
                          "IMU calibration stored on the glove: loaded from the glove terminal (built in: "
                          "calibration/imu/test.h)\n"));
    printf("PASS: glove loop with both calibrations built in takes an IMU calibration from the terminal, "
           "keeps it on the glove, and still follows after 1 s\n");
    return 0;
#elif defined(GLOVE_IMU)
    /* The IMU's roll and pitch ride in every packet once it has a reading;
       z, t and i go to the IMU, other keys to the glove as before. */
    type_at(200, "zitc");
    run(2500);
    assert(strstr(output, "Built-in calibration: none\nBuilt-in IMU calibration: none\n"));
    assert(strstr(output, "IMU on SDA P0.5 and SCL P0.11") && strstr(output, "IMU: found LSM303AGR at 0x19"));
    assert(strcmp(imu_keys, "zit") == 0 && strstr(output, "Calibration: the hand closes all five fingers"));
    unsigned before = 0, both = 0, pitch_only = 0;
    for (unsigned i = 0; i < packet_count; i++) {
        const finger_packet_t *p = &packets[i].p;
        const uint8_t angles = p->valid & (FINGER_PKT_ROLL | FINGER_PKT_PITCH);
        if (packets[i].t < 600U) {
            assert(angles == 0U && p->roll_ddeg == 0 && p->pitch_ddeg == 0);
            before++;
        } else if (packets[i].t < 1500U) {
            assert(angles == (FINGER_PKT_ROLL | FINGER_PKT_PITCH) && p->roll_ddeg == 123 && p->pitch_ddeg == -456);
            both++;
        } else {
            assert(angles == FINGER_PKT_PITCH && p->roll_ddeg == 0 && p->pitch_ddeg == -456);
            pitch_only++;
        }
    }
    assert(before >= 11U && both >= 17U && pitch_only >= 19U);
    assert(strstr(output, "| no IMU") && strstr(output, "| roll 12 pitch -46") && strstr(output, "| roll -- pitch -46"));
    printf("PASS: glove loop with the IMU sends roll and pitch in the finger packets, shows them, and passes "
           "z, t and i to the IMU\n");
    return 0;
#endif
#ifdef FLEX_CALIBRATION_FILE
    /* Built with a calibration file: it says which, and follows it 1 s later
       without Enter (time for the glove terminal to send a newer one). */
    run(2000);
    assert(strstr(output, "Built-in calibration: calibration/glove/test.h\n"
                          "Calibration calibration/glove/test.h (thumb middle pinky): following in 1 s, unless "
                          "the glove terminal sends a newer saved calibration first. s = stop, Enter = follow now"));
    assert(strstr(output, "\nFollowing: the hand copies your fingers. s = stop\n"));
    assert(packet_count >= 38U);
    for (unsigned i = 0; i < packet_count; i++) {
        assert(packets[i].p.valid == (packets[i].t < 1000U ? 0U : 0x15U));
    }
    assert(strstr(output, "-> hand closed % T") && strstr(output, " I-- "));

    /* A calibration sent in that second (the newest saved one) is used instead,
       and followed at once. */
    static char newer[LINE_SIZE];
    snprintf(newer, sizeof(newer), "#define FLEX_CALIBRATION { { 0, 0, 0, 0, 0, 0 }, { 1, 0.3, -0.3, 0.4, 2000, "
             "460 }, { 0, 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0, 0 } }\r");
    type_at(300, newer);
    run(2000);
    assert(strstr(output, "Calibration loaded. Calibrated fingers: index."));
    assert(!strstr(output, "\nFollowing: the hand copies your fingers. s = stop\n"));
    for (unsigned i = 0; i < packet_count; i++) {
        if (packets[i].t >= 400U) { assert(packets[i].p.valid == 0x02U); }
    }
    assert(strstr(output, "Kept on the glove: used after unplugging or flashing too"));

    /* Restarted: the loaded one is still used, though another is built in. */
    restart(2000);
    assert(strstr(output, "Calibration stored on the glove: loaded from the glove terminal (built in: "
                          "calibration/glove/test.h)\n") && !strstr(output, "Built-in calibration:"));
    assert(strstr(output, "Calibration stored on the glove (index): following in 1 s. s = stop"));
    for (unsigned i = 0; i < packet_count; i++) {
        assert(packets[i].p.valid == (packets[i].t < 1000U ? 0U : 0x02U));
    }

    /* s in that second: it stays stopped. Enter: it follows at once. */
    type_at(300, "s");
    run(2000);
    for (unsigned i = 0; i < packet_count; i++) { assert(packets[i].p.valid == 0U); }
    type_at(300, "\r");
    run(2000);
    for (unsigned i = 0; i < packet_count; i++) {
        if (packets[i].t >= 400U) { assert(packets[i].p.valid == 0x15U); }
    }
    printf("PASS: glove loop built with a calibration file follows it 1 s after startup, unless a newer one "
           "is sent, s or Enter is pressed\n");
    return 0;
#endif

    /* Packets every 50 ms; nothing valid before calibrating. */
    run(3000);
    assert(packet_count >= 58U && packet_count <= 60U);
    for (unsigned i = 1; i < packet_count; i++) {
        assert(packets[i].t - packets[i - 1U].t == 50U && packets[i].p.seq == (uint8_t)(packets[i - 1U].p.seq + 1U));
        assert(packets[i].p.valid == 0U);
    }
    assert(strstr(output, "Built-in calibration: none\n"));
    assert(strstr(output, "Not calibrated: calibration/glove/ had no calibration when this was built. c = calibrate, "
                          "1-5 = calibrate one finger (1 thumb .. 5 pinky), s = stop") &&
           strstr(output, "press c to calibrate"));

    /* Enter before calibrating says so. */
    keys = "\r";
    key_ms[0] = 500;
    run(1000);
    assert(strstr(output, "Not calibrated yet: press c to calibrate."));

    /* Calibrate, then follow. */
    const uint32_t follow_ms = calibrate_and_follow();
    user_moves_ms = follow_ms;
    user_spot[0] = 0.3;
    user_spot[1] = 0.8;
    run(follow_ms + 6000U);
    for (unsigned i = 0; i < FLEX_CAL_POINTS; i++) {
        /* To the first pose after c (key 0), to the next after the Enter (key i) that saves pose i - 1. */
        assert(all_near(key_ms[i] + 700U, key_ms[i + 1U], FINGER_ALL_VALID, glove_cal_closure(i), 0));
    }
    assert(all_near(key_ms[FLEX_CAL_POINTS] + 700U, follow_ms, 0, 0.0, FINGER_CLOSED));   /* holds until Enter */
    assert(all_near(follow_ms + 600U, follow_ms + 3000U, FINGER_ALL_VALID, 0.3, 60));
    assert(all_near(follow_ms + 3600U, follow_ms + 6000U, FINGER_ALL_VALID, 0.8, 60));
    assert(strstr(output, "Calibration: the hand closes all five fingers in 7 steps, then opens them the same way (14 poses)."));
    assert(strstr(output, "Pose 1 of 14: hand 0% closed (closing). When it stops, bend your fingers to match"));
    assert(strstr(output, "Pose 7 of 14: hand 100% closed (closing).") && strstr(output, "Pose 14 of 14: hand 0% closed (opening)."));
    assert(strstr(output, "Saved. The sensors varied by ") && strstr(output, "Calibrated:\n  thumb  typical error "));
    assert(strstr(output, "-> calibrating, hand at pose 2 of 14 (17% closed)"));
    assert(strstr(output, "Following: the hand copies your fingers.") && strstr(output, "-> hand closed % T"));
    assert(!strstr(output, "Redo it") && !strstr(output, "failed") && !strstr(output, "not calibrated"));
    assert(strstr(output, "Kept on the glove: used after unplugging or flashing too, until a newer file is built in."));

    /* The printed line gives back the same curves. */
    const char *line = strstr(output, "#define FLEX_CALIBRATION {");
    assert(line != NULL);
    const char *at = line + strlen("#define FLEX_CALIBRATION");
    float saved[GLOVE_FINGERS][6];
    for (unsigned i = 0; i < 6U * GLOVE_FINGERS; i++) {
        while (*at == ' ' || *at == '{' || *at == ',' || *at == '}') { at++; }
        char *end;
        saved[i / 6U][i % 6U] = strtof(at, &end);
        assert(end != at);
        at = end;
    }
    while (*at == ' ' || *at == '}') { at++; }
    assert(*at == '\n');
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        flex_model_t m = { saved[f][0] != 0.0f, saved[f][1], saved[f][2], saved[f][3], saved[f][4], saved[f][5] };
        assert(m.valid);
        for (unsigned i = 0; i <= 10U; i++) {
            double c = i / 10.0;
            assert(fabsf(flex_closure(&m, sense(&sensors[f], hand_degrees(c))) - (float)c) < 0.06f);
        }
    }

    /* That line, sent back as the terminal does to load a saved calibration, is
       used at once: the hand follows without Enter. Its letters are not keys. */
    static char load_keys[LINE_SIZE + 2U];
    const size_t line_length = (size_t)(strchr(line, '\n') - line);
    assert(line_length < LINE_SIZE);
    memcpy(load_keys, line, line_length);
    memcpy(&load_keys[line_length], "\r", 2U);
    type_at(500, load_keys);
    user_moves_ms = 0;
    run(6000);
    assert(all_near(0, 500, 0, 0.0, FINGER_CLOSED));
    assert(strstr(output, "Calibration loaded. Calibrated fingers: thumb index middle ring pinky.\n"
                          "Following: the hand copies your fingers. s = stop, c = calibrate again.\n"));
    assert(all_near(1100, 3000, FINGER_ALL_VALID, 0.3, 60));
    assert(all_near(3600, 6000, FINGER_ALL_VALID, 0.8, 60));
    assert(!strstr(output, "Calibration: the hand") && !strstr(output, "Stopped") && !strstr(output, "dropped"));
    assert(strstr(output, "Kept on the glove: used after unplugging or flashing too"));

    /* Restarted (unplugged, or flashed with the same built-in calibration): the
       loaded one is used again and followed 1 s later; there is no "Built-in"
       line, so the glove terminal sends nothing. */
    restart(3000);
    assert(strstr(output, "Calibration stored on the glove: loaded from the glove terminal (built in: none)\n") &&
           !strstr(output, "Built-in calibration:"));
    assert(strstr(output, "Calibration stored on the glove (thumb index middle ring pinky): following in 1 s. "
                          "s = stop, Enter = follow now"));
    assert(all_near(0, 1000, 0, 0.0, FINGER_CLOSED) && all_near(1100, 3000, FINGER_ALL_VALID, 0.3, 60));

    /* u (drop it) is kept too. */
    type_at(1500, "u");
    restart(2000);
    assert(strstr(output, "Calibration dropped. Press c to calibrate.\nKept on the glove"));
    restart(1500);
    assert(strstr(output, "Not calibrated: the calibration stored on the glove (dropped with u) has no calibrated "
                          "finger.") && all_near(0, 1500, 0, 0.0, FINGER_CLOSED));

    /* Anything else starting with # loads nothing; its letters are not keys either. */
    type_at(500, "#calibrate\r");
    run(1500);
    assert(strstr(output, "Not loaded: that is not a complete calibration line. The calibration in use stays."));
    assert(!strstr(output, "Calibration: the hand") && all_near(0, 1500, 0, 0.0, FINGER_CLOSED));
    user_moves_ms = follow_ms;
    calibrate_and_follow();             /* back to the key times the next tests use */

    /* The index sensor's lead connects only before pose 12: the status line names it
       while it reads 0, and its readings are shown because they fit no curve. */
    set_fault(1, 0, key_ms[11] + 700U, 5);     /* until after pose 11 is saved */
    calibrate_and_follow();
    run(follow_ms + 3000U);
    set_fault(1, 0, 0, 0);
    assert(strstr(output, "[index read 0: loose wire?]"));
    assert(strstr(output, "  index  not calibrated: its sensor read 0 or 4095 at poses 1 2 3 4 5 6 7 8 9 10 11 "
                          "(loose wire?)\n"));
    assert(strstr(output, "  pinky  typical error ") && strstr(output, "\nTo calibrate one finger again, fix its "
                          "sensor and press its number: 1 thumb, 2 index, 3 middle, 4 ring, 5 pinky.\n"));
    assert(strstr(output, "Saved, but the index sensor read 0 or 4095 (loose wire?), so this pose cannot be "
                          "used for it: it would keep its previous calibration. Fix it and press b to redo the pose."));
    assert(all_near(follow_ms + 600U, follow_ms + 3000U, FINGER_ALL_VALID & ~(1U << 1), 0.3, 60));
    assert(strstr(output, " I-- "));

    /* A finger moving while a pose is saved is named. */
    set_fault(2, 0, key_ms[3] + 250U, 1500);   /* until partway through saving pose 3 */
    calibrate_and_follow();
    run(key_ms[4]);
    set_fault(2, 0, 0, 0);
    assert(strstr(output, "Saved, but the middle sensor varied by "));
    assert(strstr(output, " counts: the finger moved or a wire is loose. Press b to redo it."));

    /* The ring finger's sensor unplugged: the others calibrate, the hand holds the ring finger. */
    set_fault(3, 0, UINT32_MAX, 3000);
    calibrate_and_follow();
    run(follow_ms + 3000U);
    assert(strstr(output, "  ring   not calibrated: its reading changed only 0 counts, staying near 3000 "
                          "(sensor missing or loose?)"));
    assert(!strstr(output, "loose wire?]"));
    assert(strstr(output, " { 0, 0, 0, 0, 0, 0 }, { 1, "));
    assert(all_near(follow_ms + 600U, follow_ms + 3000U, FINGER_ALL_VALID & ~(1U << 3), 0.3, 60));
    assert(strstr(output, " R-- "));
    set_fault(3, 0, 0, 0);

    /* Calibrating again with the thumb stuck and the index lead off: both keep
       their curves from the first calibration. The index is not sent while its
       lead is off, then follows again. */
    static char twice[2U * FLEX_CAL_POINTS + 4U];
    twice[0] = twice[FLEX_CAL_POINTS + 1U] = 'c';
    memset(&twice[1], '\r', FLEX_CAL_POINTS);
    memset(&twice[FLEX_CAL_POINTS + 2U], '\r', FLEX_CAL_POINTS + 1U);
    twice[2U * FLEX_CAL_POINTS + 3U] = '\0';
    keys = twice;
    for (unsigned i = 0; i < 2U * FLEX_CAL_POINTS + 3U; i++) { key_ms[i] = 1000U + 1500U * i; }
    const uint32_t second = key_ms[FLEX_CAL_POINTS + 1U], again_ms = key_ms[2U * FLEX_CAL_POINTS + 2U];
    set_fault(0, second, UINT32_MAX, 3000);
    set_fault(1, second, again_ms + 3000U, 5);
    user_moves_ms = again_ms;
    run(again_ms + 6000U);
    set_fault(0, 0, 0, 0);
    set_fault(1, 0, 0, 0);
    user_moves_ms = follow_ms;
    assert(strstr(output, "  thumb  kept its previous calibration: its reading changed only 0 counts, "
                          "staying near 3000 (sensor missing or loose?)"));
    assert(strstr(output, "  index  kept its previous calibration: its sensor read 0 or 4095 at every pose "
                          "(loose wire?)"));
    /* The stuck thumb reads past its open end: open. */
    const double lead_off[GLOVE_FINGERS] = { 0.0, 0.0, 0.3, 0.3, 0.3 };
    const double lead_on[GLOVE_FINGERS] = { 0.0, 0.8, 0.8, 0.8, 0.8 };
    assert(each_near(again_ms + 600U, again_ms + 3000U, FINGER_ALL_VALID & ~(1U << 1), lead_off, 60));
    assert(each_near(again_ms + 3600U, again_ms + 6000U, FINGER_ALL_VALID, lead_on, 60));
    assert(strstr(output, "[index read 0: loose wire?]  -> hand closed % T0 I-- M"));

    /* Calibrating the middle finger alone: only it moves, the hand holds the
       others, and only its curve changes. */
    twice[FLEX_CAL_POINTS + 1U] = '3';
    keys = twice;
    for (unsigned i = 0; i < 2U * FLEX_CAL_POINTS + 3U; i++) { key_ms[i] = 1000U + 1500U * i; }
    user_moves_ms = again_ms;
    run(again_ms + 6000U);
    user_moves_ms = follow_ms;
    /* Valid bits: the middle finger only, until the last pose is saved. */
    assert(each_near(second + 700U, key_ms[2U * FLEX_CAL_POINTS + 1U], 1U << 2, lead_on, 1000));
    assert(all_near(again_ms + 3600U, again_ms + 6000U, FINGER_ALL_VALID, 0.8, 60));
    assert(strstr(output, "Calibrating the middle finger only: the hand closes it in 7 steps"));
    assert(strstr(output, "bend your middle finger to match, hold still"));
    assert(strstr(output, "-> calibrating the middle, hand at pose 2 of 14"));
    const char *alone = strstr(output, "Calibrating the middle finger only");
    assert(alone && strstr(alone, "Calibrated:\n  middle typical error ") && !strstr(alone, "  thumb  typical"));

    /* All unplugged: calibration fails. */
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) { set_fault(f, 0, UINT32_MAX, 3000); }
    calibrate_and_follow();
    run(key_ms[FLEX_CAL_POINTS] + 1000U);
    assert(strstr(output, "Calibration failed: no finger could be calibrated.") &&
           strstr(output, "Check the sensor wiring (P14.0..P14.4)"));

    printf("PASS: glove loop sends every 50 ms, calibrates with c and Enter, follows, prints a working "
           "calibration line, handles unplugged sensors, keeps their curves and holds a lead that is off\n");
    return 0;
}
