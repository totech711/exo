#if defined(APP_GLOVE)

#include "cybsp.h"
#include "cy_utils.h"
#include "cycfg_peripherals.h"
#include "xmc_uart.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "finger_packet.h"
#include "glove_adc.h"
#include "glove_clock.h"
#include "glove_flash.h"
#include "glove_store.h"
#include "glove_track.h"
#include "xbee.h"
#if defined(GLOVE_IMU)
#include <stdarg.h>
#include "hand_imu.h"
#include "i2c_master.h"
/* The IMU mounting built in: the calibration/imu/ file flexsensor/Makefile
   picks. It holds a #define IMU_MOUNT line. */
#if defined(IMU_CALIBRATION_FILE)
#include IMU_CALIBRATION_FILE
static const char imu_start[] = "calibration/" IMU_CALIBRATION_FILE;
#else
static const char imu_start[] = "none";
#endif
#endif

#define GLOVE_PERIOD_MS   50U   /* a finger packet every 50 ms */
#define STATUS_PERIOD_MS 500U   /* a terminal line twice a second */
#define ADC_PERIOD_MS      2U   /* sensors read about 25 times per packet and averaged */
#define LINE_SIZE        600U   /* longest calibration line accepted from the terminal */
/* IMU I2C clock. 100 kHz is safe on long glove wires; 400 kHz works on short ones. */
#ifndef GLOVE_IMU_I2C_HZ
#define GLOVE_IMU_I2C_HZ 100000U
#endif

/* Where the calibration in use at startup came from. */
#if defined(FLEX_CALIBRATION_FILE)
static const char start_calibration[] = "calibration/" FLEX_CALIBRATION_FILE;
#elif defined(FLEX_CALIBRATION)
static const char start_calibration[] = "the built-in calibration";
#else
static const char start_calibration[] = "none";
#endif

/* Startup with a built-in calibration: following starts this long after the
   banner, so that scripts/glove-terminal.py can first send a newer saved
   calibration (it reads the "Built-in calibration:" line). Any key but the
   IMU's before then cancels it: a loaded calibration follows by itself, s stays
   stopped, Enter follows now. */
#ifndef GLOVE_START_WAIT_MS
#define GLOVE_START_WAIT_MS 1000U
#endif
static bool follow_pending;

/* Keeps a calibration now in use in the glove's flash (glove_store.h): it is
   used again after unplugging, and after flashing a firmware with the same
   built-in calibration (built_in). */
static void keep(glove_store_kind_t kind, const char *built_in, const float *values, unsigned count,
                 const char *from)
{
    if (glove_store_full()) printf("Clearing the glove's calibration memory (a few seconds)...\n");
    if (glove_store_put(kind, built_in, values, count, from))
        printf("Kept on the glove: used after unplugging or flashing too, until a newer file is built in.\n");
    else
        printf("Could not keep it in the glove's flash: it is used until the glove restarts.\n");
}

#if defined(GLOVE_IMU)
static void keep_imu(const float mount[9])
{
    keep(GLOVE_STORE_IMU, imu_start, mount, 9U, "calibrated on the glove");
}
#endif

static void keep_fingers(const glove_state_t *s, const char *from)
{
    float v[GLOVE_FINGERS * 6U];
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        const flex_model_t *m = &s->model[f];
        const float each[6] = { m->valid ? 1.0f : 0.0f, m->a, m->b, m->d, m->mid, m->half };
        memcpy(&v[6U * f], each, sizeof(each));
    }
    keep(GLOVE_STORE_FINGERS, start_calibration, v, GLOVE_FINGERS * 6U, from);
}

/* The finger calibration stored on the glove, if any: into state. */
static bool load_stored_fingers(glove_state_t *state, char *from, unsigned from_size)
{
    float v[GLOVE_FINGERS * 6U];
    if (!glove_store_get(GLOVE_STORE_FINGERS, start_calibration, v, GLOVE_FINGERS * 6U, from, from_size))
        return false;
    flex_model_t model[GLOVE_FINGERS];
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        const float *m = &v[6U * f];
        model[f] = (flex_model_t){ m[0] != 0.0f && m[5] > 0.0f, m[1], m[2], m[3], m[4], m[5] };
    }
    glove_set_calibration(state, model);
    return true;
}

static const char *const finger_name[GLOVE_FINGERS] = { "thumb", "index", "middle", "ring", "pinky" };
static const char *const finger_words[GLOVE_FINGERS] = {
    "thumb", "index finger", "middle finger", "ring finger", "pinky"
};

/* The one finger being calibrated, or GLOVE_FINGERS if it is more than one. */
static unsigned single_finger(const glove_state_t *s)
{
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        if (s->cal_fingers == (1U << f)) return f;
    }
    return GLOVE_FINGERS;
}

/* The first finger in bits. */
static unsigned first_finger(uint8_t bits)
{
    unsigned f = 0;
    while (f + 1U < GLOVE_FINGERS && !(bits & (1U << f))) f++;
    return f;
}

/* Keys typed in the terminal arrive by interrupt into rx_data, so none are lost
   while the board prints, and a whole calibration line sent by
   scripts/glove-terminal.py fits. */
#define RX_SIZE 1024U                   /* a power of 2 */
static volatile uint8_t rx_data[RX_SIZE];
static volatile uint32_t rx_head;       /* written by the interrupt */
static volatile uint32_t rx_tail;       /* written by the main loop */

// Runs when the terminal UART receives data. It holds up to two bytes, so read
// until it is empty. Bytes that do not fit are dropped.
void CYBSP_DEBUG_UART_RECEIVE_EVENT_HANDLER(void)
{
    XMC_UART_CH_ClearStatusFlag(CYBSP_DEBUG_UART_HW, XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION |
                                                     XMC_UART_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION);
    while ((CYBSP_DEBUG_UART_HW->RBUFSR & (USIC_CH_RBUFSR_RDV0_Msk | USIC_CH_RBUFSR_RDV1_Msk)) != 0U) {
        const uint8_t byte = (uint8_t)XMC_UART_CH_GetReceivedData(CYBSP_DEBUG_UART_HW);
        const uint32_t next = (rx_head + 1U) & (RX_SIZE - 1U);
        if (next != rx_tail) {
            rx_data[rx_head] = byte;
            rx_head = next;
        }
    }
}

static bool next_key(char *key)
{
    if (rx_tail == rx_head) return false;
    *key = (char)rx_data[rx_tail];
    rx_tail = (rx_tail + 1U) & (RX_SIZE - 1U);
    return true;
}

// printf() goes to the debug UART
int _write(int file, char *ptr, int len)
{
    (void)file;
    for (int i = 0; i < len; i++) {
        if (ptr[i] == '\n') XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, '\r');
        XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, (uint16_t)ptr[i]);
    }
    return len;
}

#if defined(GLOVE_IMU)
/* The IMU's messages (library/hand_imu.c), through printf. */
static void imu_print(const char *format, ...)
{
    char text[200];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    printf("%s", text);
}

/* The hand's roll and pitch for the arm board, in the packet the hand board
   also gets (library/finger_packet.h). Roll is left out with the fingers too
   steep to tell it; both are left out with no IMU reading. */
static void add_orientation(finger_packet_t *packet)
{
    tilt_angles_t hand;
    if (!hand_imu_angles(&hand)) return;
    packet->pitch_ddeg = (int16_t)lroundf(10.0f * hand.pitch_deg);
    packet->valid |= FINGER_PKT_PITCH;
    if (hand.roll_ok) {
        packet->roll_ddeg = (int16_t)lroundf(10.0f * hand.roll_deg);
        packet->valid |= FINGER_PKT_ROLL;
    }
}
#endif

static void print_pose(const glove_state_t *s)
{
    const unsigned one = single_finger(s);
    printf("Pose %u of %u: hand %.0f%% closed (%s). When it stops, bend your %s to match, "
           "hold still and press Enter.\n", s->point + 1U, FLEX_CAL_POINTS,
           (double)(100.0f * glove_cal_closure(s->point)), glove_cal_direction(s->point),
           one < GLOVE_FINGERS ? finger_words[one] : "fingers");
}

// The calibration line (glove_track.h): enough digits to give back the same floats
static void print_calibration(const glove_state_t *s)
{
    printf("#define FLEX_CALIBRATION {");
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        const flex_model_t *m = &s->model[f];
        if (m->valid)
            printf(" { 1, %.9g, %.9g, %.9g, %.9g, %.9g }", (double)m->a, (double)m->b, (double)m->d,
                   (double)m->mid, (double)m->half);
        else
            printf(" { 0, 0, 0, 0, 0, 0 }");
        printf(f + 1U < GLOVE_FINGERS ? "," : " }\n");
    }
}

/* Finger f's reading at each pose, closing then opening. */
static void print_readings(const glove_state_t *s, unsigned f)
{
    for (unsigned half = 0; half < 2U; half++) {
        printf(half == 0U ? "         closing" : "         opening");
        for (unsigned p = 0; p < (unsigned)FLEX_CAL_LEVELS; p++)
            printf(" %4.0f", (double)s->reading[half * (unsigned)FLEX_CAL_LEVELS + p][f]);
        printf("\n");
    }
}

static void print_fit(const glove_state_t *s)
{
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        if (s->fit[f] == GLOVE_FIT_SKIPPED) continue;
        printf("  %-6s ", finger_name[f]);
        if (s->fit[f] == GLOVE_FIT_OK)
            printf("typical error %.0f%%, at most %.0f%% of its travel (reading %.0f open, %.0f closed)\n",
                   (double)(100.0f * s->rms[f]), (double)(100.0f * s->worst[f]),
                   (double)(s->fitted[f].mid - copysignf(s->fitted[f].half, s->span[f])),
                   (double)(s->fitted[f].mid + copysignf(s->fitted[f].half, s->span[f])));
        else {
            printf(s->kept[f] ? "kept its previous calibration: " : "not calibrated: ");
            if (s->fit[f] == GLOVE_FIT_NO_SENSOR)
                printf("its reading changed only %.0f counts, staying near %.0f (sensor missing or loose?)\n",
                       (double)fabsf(s->span[f]), (double)s->reading[0][f]);
            else if (s->fit[f] == GLOVE_FIT_WIRE_OFF) {
                unsigned off = 0;
                for (unsigned p = 0; p < FLEX_CAL_POINTS; p++) off += (s->wire_off[p] >> f) & 1U;
                printf("its sensor read 0 or 4095 at ");
                if (off == FLEX_CAL_POINTS) printf("every pose");
                else {
                    printf(off == 1U ? "pose" : "poses");
                    for (unsigned p = 0; p < FLEX_CAL_POINTS; p++)
                        if (s->wire_off[p] & (1U << f)) printf(" %u", p + 1U);
                }
                printf(" (loose wire?)\n");
            } else {
                printf("its readings do not fit a curve. They were:\n");
                print_readings(s, f);
            }
        }
    }
}

/* After a calibration where some fingers got no new curve. */
static void print_retry_hint(const glove_state_t *s)
{
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        if (s->fit[f] != GLOVE_FIT_OK && s->fit[f] != GLOVE_FIT_SKIPPED) {
            printf("To calibrate one finger again, fix its sensor and press its number: "
                   "1 thumb, 2 index, 3 middle, 4 ring, 5 pinky.\n");
            return;
        }
    }
}

static void print_done(const glove_state_t *s)
{
    printf("Calibrated:\n");
    print_fit(s);
    print_retry_hint(s);
    float rms = 0.0f;
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) rms = fmaxf(rms, s->model[f].valid ? s->rms[f] : 0.0f);
    if (rms > 0.10f)
        printf("Typical errors above 10%% are large: calibrate again, matching the hand more carefully.\n");
    printf("scripts/glove-terminal.py saves this line as a new file in calibration/glove/ "
           "(with screen, save it there yourself):\n");
    print_calibration(s);
    printf("Press Enter to follow (the hand copies your fingers), c to calibrate again, 1-5 for one finger.\n");
}

static void print_status(const glove_state_t *s, const float reading[GLOVE_FINGERS], unsigned adc_errors,
                         uint8_t at_zero, uint8_t at_full)
{
    printf("sensors");
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) printf(" %4.0f", (double)reading[f]);
    if (adc_errors > 0U) printf(" [%u failed ADC reads]", adc_errors);
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        if ((at_zero | at_full) & (1U << f))
            printf(" [%s read %s: loose wire?]", finger_name[f], (at_zero & (1U << f)) ? "0" : "4095");
    }
#if defined(GLOVE_IMU)
    tilt_angles_t hand;
    if (!hand_imu_angles(&hand)) printf(" | no IMU");
    else if (hand.roll_ok) printf(" | roll %.0f pitch %.0f", (double)hand.roll_deg, (double)hand.pitch_deg);
    else printf(" | roll -- pitch %.0f", (double)hand.pitch_deg);
#endif

    if (s->mode == GLOVE_CALIBRATING) {
        const unsigned one = single_finger(s);
        printf("  -> calibrating%s%s, hand at pose %u of %u (%.0f%% closed)", one < GLOVE_FINGERS ? " the " : "",
               one < GLOVE_FINGERS ? finger_name[one] : "", s->point + 1U, FLEX_CAL_POINTS,
               (double)(100.0f * glove_cal_closure(s->point)));
        if (s->capturing) printf(", saving %u of %u", s->samples, (unsigned)FLEX_CAL_SAMPLES);
        printf("\n");
    } else if (s->sent_valid != 0U) {
        printf("  -> hand closed %%");
        for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
            if (s->sent_valid & (1U << f)) printf(" %c%.0f", finger_name[f][0] - 32, (double)(100.0f * s->closure[f]));
            else printf(" %c--", finger_name[f][0] - 32);
        }
        printf("\n");
    } else if (s->mode == GLOVE_WAITING) {
        printf(glove_calibrated(s) ? "  -> hand holds, press Enter to follow\n"
                                   : "  -> hand holds, press c to calibrate\n");
    } else {
        printf("  -> hand holds, the sensors cannot be read\n");
    }
}

/* The fingers in use, as "thumb index middle", or "none". */
static void print_fingers(uint8_t bits)
{
    if (bits == 0U) printf("none");
    for (unsigned f = 0, first = 1; f < GLOVE_FINGERS; f++) {
        if (!(bits & (1U << f))) continue;
        printf(first ? "%s" : " %s", finger_name[f]);
        first = 0;
    }
}

/* A line typed or sent starting with '#': a calibration to load (l in
   scripts/glove-terminal.py). Once loaded, the hand follows it. */
static void handle_line(glove_state_t *state, const char *line, bool too_long)
{
#if defined(GLOVE_IMU)
    /* An IMU calibration (the glove terminal sends the newest saved one at
       startup): the fingers are not affected, nor the wait to follow. */
    if (strncmp(line, HAND_IMU_LINE, strlen(HAND_IMU_LINE)) == 0) {
        float mount[9];
        if (too_long || !hand_imu_parse_mount(line, mount)) {
            printf("\nNot loaded: that is not a complete IMU calibration line. The IMU mounting stays.\n");
            return;
        }
        hand_imu_set_mount(mount, "a calibration sent by the glove terminal");
        printf("\nIMU calibration loaded.\n");
        keep(GLOVE_STORE_IMU, imu_start, mount, 9U, "loaded from the glove terminal");
        return;
    }
#endif
    follow_pending = false;
    flex_model_t model[GLOVE_FINGERS];
    if (too_long || !glove_parse_calibration(line, model)) {
        printf("\nNot loaded: that is not a complete calibration line. The calibration in use stays.\n");
        return;
    }
    glove_set_calibration(state, model);
    printf("\nCalibration loaded. Calibrated fingers: ");
    print_fingers(glove_calibrated(state));
    printf(".\n");
    if (glove_follow(state))
        printf("Following: the hand copies your fingers. s = stop, c = calibrate again.\n");
    else
        printf("It has no calibrated finger: press c to calibrate.\n");
    keep_fingers(state, "loaded from the glove terminal");
}

static void handle_keys(glove_state_t *state)
{
    static char line[LINE_SIZE];
    static size_t line_length;
    static bool in_line, too_long;      /* collecting a line that started with '#' */
    char key;

    while (next_key(&key)) {
        if (in_line) {
            if (key == '\r' || key == '\n') {
                line[line_length] = '\0';
                in_line = false;
                handle_line(state, line, too_long);
            } else if (line_length + 1U < LINE_SIZE) {
                line[line_length++] = key;
            } else {
                too_long = true;
            }
            continue;
        }
#if defined(GLOVE_IMU)
        if (hand_imu_key(key)) continue;    /* z, i; Enter, b, s while calibrating the IMU */
#endif
        if (key != '#') follow_pending = false;    /* a line: handle_line decides */
        if (key == '#') {
            in_line = true;
            too_long = false;
            line[0] = key;
            line_length = 1;
        } else if (key == '\r' || key == '\n') {
            if (state->mode == GLOVE_CALIBRATING) {
                if (!state->capturing) printf("\nHold still while %u readings are averaged...\n",
                                              (unsigned)FLEX_CAL_SAMPLES);
                glove_capture_point(state);
            } else if (state->mode != GLOVE_FOLLOWING && glove_follow(state)) {
                printf("\nFollowing: the hand copies your fingers.\n");
            } else if (state->mode != GLOVE_FOLLOWING) {
                printf("\nNot calibrated yet: press c to calibrate.\n");
            }
        } else if (key == 'c' || key == 'C') {
            glove_start_calibration(state, FINGER_ALL_VALID);
            printf("\nCalibration: the hand closes all five fingers in %u steps, then opens them the "
                   "same way (%u poses). At each pose, bend your fingers to match the hand's and press "
                   "Enter.\n", (unsigned)FLEX_CAL_LEVELS, FLEX_CAL_POINTS);
            printf("Enter = save the pose, b = back one pose, s = stop (keeps the previous calibration)\n");
            print_pose(state);
        } else if (key >= '1' && key <= '5') {
            const unsigned f = (unsigned)(key - '1');
            glove_start_calibration(state, (uint8_t)(1U << f));
            printf("\nCalibrating the %s only: the hand closes it in %u steps, then opens it the same way "
                   "(%u poses), and holds the other fingers. Their calibration stays as it is. At each "
                   "pose, bend your %s to match the hand's and press Enter.\n", finger_words[f],
                   (unsigned)FLEX_CAL_LEVELS, FLEX_CAL_POINTS, finger_words[f]);
            printf("Enter = save the pose, b = back one pose, s = stop (keeps the previous calibration)\n");
            print_pose(state);
        } else if (key == 'b' || key == 'B') {
            if (glove_previous_point(state)) {
                printf("\nBack one pose.\n");
                print_pose(state);
            }
        } else if (key == 'a' || key == 'A') {
            if (glove_accept_calibration(state)) {
                printf("\nUsing the calibration with that pose as it is.\n");
                print_done(state);
                keep_fingers(state, "calibrated on the glove");
            }
        } else if (key == 'u' || key == 'U') {
            if (glove_calibrated(state) != 0U) {
                glove_forget_calibration(state);
                printf("\nCalibration dropped. Press c to calibrate.\n");
                keep_fingers(state, "dropped with u");
            }
        } else if (key == 's' || key == 'S') {
            if (state->mode == GLOVE_CALIBRATING)
                printf(glove_calibrated(state) ? "\nCalibration stopped. The previous calibration is still in use.\n"
                                               : "\nCalibration stopped. Still not calibrated.\n");
            else
                printf("\nStopped. The hand holds.\n");
            glove_stop(state);
        }
    }
}

static void print_event(glove_event_t event, const glove_state_t *s)
{
    if (event == GLOVE_EVENT_POINT_SAVED) {
        const uint8_t off = s->wire_off[s->point - 1U];
        if (off != 0U)
            printf("Saved, but the %s sensor read 0 or 4095 (loose wire?), so this pose cannot be used for "
                   "it: it would keep its previous calibration. Fix it and press b to redo the pose.\n",
                   finger_name[first_finger(off)]);
        else if (s->spread > FLEX_SPREAD_WARN)
            printf("Saved, but the %s sensor varied by %.0f counts: the finger moved or a wire is loose. "
                   "Press b to redo it.\n", finger_name[s->spread_finger], (double)s->spread);
        else
            printf("Saved. The sensors varied by %.0f counts.\n", (double)s->spread);
        print_pose(s);
    } else if (event == GLOVE_EVENT_NOT_READ) {
        printf("Pose not saved: the sensors could not be read. Press Enter to retry.\n");
    } else if (event == GLOVE_EVENT_REDO) {
        if (s->fit[s->bad_finger] == GLOVE_FIT_OK)
            printf("At pose %u the %s is %.0f%% of its travel off its curve (typical %.0f%%), so it "
                   "probably did not match. Redo it, or press a to use the calibration as it is.\n",
                   s->point + 1U, finger_name[s->bad_finger], (double)(100.0f * s->error[s->point]),
                   (double)(100.0f * s->rms[s->bad_finger]));
        else
            printf("The %s's readings do not fit a curve, and pose %u looks wrong. Redo it%s\n",
                   finger_name[s->bad_finger], s->point + 1U,
                   s->has_fitted ? ", or press a to use the other fingers' calibration." : ".");
        print_pose(s);
    } else if (event == GLOVE_EVENT_DONE) {
        print_done(s);
        keep_fingers(s, "calibrated on the glove");
    } else if (event == GLOVE_EVENT_FAILED) {
        const unsigned one = single_finger(s);
        if (one < GLOVE_FINGERS) printf("Calibration failed: the %s could not be calibrated.\n", finger_words[one]);
        else printf("Calibration failed: no finger could be calibrated.\n");
        print_fit(s);
        if (glove_calibrated(s) != 0U) printf("The previous calibration is still in use.\n");
        printf("Check the sensor wiring (P14.0..P14.4), then press c, or the finger's number, to start again.\n");
    }
}

void glove_run(void)
{
    if (!glove_clock_init()) CY_ASSERT(0);
    xbee_tx_init();
    glove_adc_init();
    NVIC_SetPriority(CYBSP_DEBUG_UART_RECEIVE_EVENT_IRQN, 10U);
    NVIC_EnableIRQ(CYBSP_DEBUG_UART_RECEIVE_EVENT_IRQN);

    static glove_state_t state;     // static: too big for the stack
    glove_init(&state);             // the built-in calibration

    /* A calibration kept on the glove since this built-in one was flashed
       replaces it (glove_store.h). */
    static glove_flash_t flash;
    const char *no_store = glove_flash_open(&flash);
    glove_store_init(no_store == 0 ? &flash : 0);
    char fingers_kept[GLOVE_STORE_FROM];
    const bool fingers_stored = load_stored_fingers(&state, fingers_kept, sizeof(fingers_kept));

    printf("\nGlove: 5 flex sensors (P14.0..P14.4: thumb, index, middle, ring, pinky), finger packets "
           "over XBee every %u ms\n", GLOVE_PERIOD_MS);
#if defined(GLOVE_IMU)
    i2c_master_init(GLOVE_IMU_I2C_HZ);
    printf("IMU on SDA P0.5 and SCL P0.11: the hand's roll and pitch go to the arm board in the same packets\n");
#ifdef IMU_MOUNT
    static float imu_values[9] = IMU_MOUNT;
    const float *imu_mount = imu_values;
#else
    static float imu_values[9];
    const float *imu_mount = 0;
#endif
    static char imu_kept[GLOVE_STORE_FROM], imu_from[GLOVE_STORE_FROM + 24U];
    const char *imu_mount_from = imu_start;
    const bool imu_stored = glove_store_get(GLOVE_STORE_IMU, imu_start, imu_values, 9U, imu_kept, sizeof(imu_kept));
    if (imu_stored) {
        imu_mount = imu_values;
        snprintf(imu_from, sizeof(imu_from), "stored on the glove (%s)", imu_kept);
        imu_mount_from = imu_from;
    }
    const hand_imu_config_t imu = {
        { i2c_master_write, i2c_master_read, 0 }, imu_print, imu_mount, imu_mount_from,
        "The glove terminal saves it as a new file in calibration/imu/; the glove starts with the most recent:"
    };
    hand_imu_init(&imu, glove_clock_ms());
    hand_imu_on_calibrated(keep_imu);
#endif
    if (no_store != 0) printf("Calibrations are not kept on the glove: %s.\n", no_store);
    /* scripts/glove-terminal.py reads the "Built-in" lines, and sends the newest
       saved calibration if it is another. It sends nothing for a stored one: that
       is the newest the glove had (calibrated or loaded since this was flashed). */
    if (fingers_stored)
        printf("Calibration stored on the glove: %s (built in: %s)\n", fingers_kept, start_calibration);
    else
        printf("Built-in calibration: %s\n", start_calibration);
#if defined(GLOVE_IMU)
    if (imu_stored)     /* the same, for calibration/imu/ */
        printf("IMU calibration stored on the glove: %s (built in: %s)\n", imu_kept, imu_start);
    else
        printf("Built-in IMU calibration: %s\n", imu_start);
#endif
    uint32_t follow_at = glove_clock_ms() + GLOVE_START_WAIT_MS;
    if (glove_calibrated(&state) != 0U) {
        /* Calibrated at startup: follow after a moment, without Enter */
        follow_pending = true;
        printf("Calibration %s (", fingers_stored ? "stored on the glove" : start_calibration);
        print_fingers(glove_calibrated(&state));
        printf("): following in %u s%s. "
               "s = stop, Enter = follow now, c = calibrate again, 1-5 = calibrate one finger (1 thumb .. "
               "5 pinky), u = drop the calibration\n\n", (unsigned)((GLOVE_START_WAIT_MS + 999U) / 1000U),
               fingers_stored ? "" : ", unless the glove terminal sends a newer saved calibration first");
    } else {
        if (fingers_stored)
            printf("Not calibrated: the calibration stored on the glove (%s) has no calibrated finger.", fingers_kept);
        else
#if defined(FLEX_CALIBRATION) || defined(FLEX_CALIBRATION_FILE)
        printf("Not calibrated: %s has no calibrated finger.", start_calibration);
#else
        printf("Not calibrated: calibration/glove/ had no calibration when this was built.");
#endif
        printf(" c = calibrate, 1-5 = calibrate one finger (1 thumb .. 5 pinky), s = stop\n\n");
    }

    uint32_t sum[GLOVE_FINGERS] = { 0 };
    unsigned reads = 0, adc_errors = 0;
    uint8_t at_zero = 0, at_full = 0;      /* sensors that touched an ADC limit, per status line */
    uint8_t wire_off = 0;                   /* the same, per packet */
    float reading[GLOVE_FINGERS] = { 0 };
    uint8_t seq = 0;
    uint32_t next_read = glove_clock_ms();
    uint32_t next_packet = next_read + GLOVE_PERIOD_MS;
    uint32_t next_status = next_read + STATUS_PERIOD_MS;

    for (;;) {
        uint32_t now = glove_clock_ms();
#if defined(GLOVE_IMU)
        hand_imu_poll(now);     /* reads the IMU every 10 ms (under 1 ms each) */
#endif
        if (follow_pending && (int32_t)(now - follow_at) >= 0) {
            follow_pending = false;
            if (glove_follow(&state)) printf("\nFollowing: the hand copies your fingers. s = stop\n");
        }
        if ((int32_t)(now - next_read) >= 0) {
            next_read = now + ADC_PERIOD_MS;
            uint32_t raw[GLOVE_FINGERS];
            if (glove_adc_read(raw)) {
                for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
                    sum[f] += raw[f];
                    if (raw[f] <= FLEX_ADC_MARGIN) at_zero |= (uint8_t)(1U << f);
                    if (raw[f] >= 4095U - FLEX_ADC_MARGIN) at_full |= (uint8_t)(1U << f);
                    if (raw[f] <= FLEX_ADC_MARGIN || raw[f] >= 4095U - FLEX_ADC_MARGIN)
                        wire_off |= (uint8_t)(1U << f);
                }
                reads++;
            } else {
                adc_errors++;
            }
        }
        if ((int32_t)(now - next_packet) < 0) continue;
        next_packet += GLOVE_PERIOD_MS;
        if ((int32_t)(now - next_packet) >= 0) next_packet = now + GLOVE_PERIOD_MS;   // far behind

        handle_keys(&state);
        const bool fresh = reads > 0U;
        for (unsigned f = 0; f < GLOVE_FINGERS && fresh; f++) {
            reading[f] = (float)sum[f] / (float)reads;
            sum[f] = 0;
        }
        reads = 0;

        finger_packet_t packet = { .seq = seq++ };
        glove_event_t event = glove_update(&state, reading, fresh, wire_off, &packet);
        wire_off = 0;
#if defined(GLOVE_IMU)
        add_orientation(&packet);
#endif
        uint8_t bytes[FINGER_PKT_SIZE];
        size_t len = finger_packet_encode(&packet, bytes);
        while (!xbee_send(bytes, len)) {}
        print_event(event, &state);

        if ((int32_t)(now - next_status) >= 0) {
            next_status = now + STATUS_PERIOD_MS;
#if defined(GLOVE_IMU)
            if (!hand_imu_calibrating())    /* keeps its instructions in view */
#endif
            print_status(&state, reading, adc_errors, at_zero, at_full);
            adc_errors = 0;
            at_zero = at_full = 0;
        }
    }
}

#endif
