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

/* Runs the real camera board main loop with simulated cameras, clock, keys and
   XBee. Each camera takes 60 images a second; reads and printing take time. */

typedef int cy_rslt_t;
#define CY_RSLT_SUCCESS 0
static cy_rslt_t cybsp_init(void) { return CY_RSLT_SUCCESS; }
static int test_printf(const char *format, ...) __attribute__((format(printf, 1, 2)));

#define printf test_printf
#define _write camera_write
#define main camera_main
#include "camera/main.c"
#undef main
#undef printf

XMC_USIC_CH_t test_uart;
XMC_USIC_CH_t test_terminal_uart;

#define IMAGE_US 16667U
#define MAX_PACKETS 2000U

static uint64_t now_us, end_us;
static uint64_t next_image_us[PIXY_NUM_CAMS];
static unsigned images_taken[PIXY_NUM_CAMS], images_read[PIXY_NUM_CAMS];
static struct { uint32_t t; track_position_t p; } packets[MAX_PACKETS];
static unsigned packet_count;
static char output[65536];
static size_t output_length;
static jmp_buf finished;
static track_parser_t parser;

/* What happens, chosen by each test. */
static const char *keys;                /* pressed one at a time... */
static uint32_t key_ms[2048];           /* ...at these times */
static unsigned keys_used;
static bool terminal_irq_enabled;
static int8_t (*read_result)(uint8_t cam, uint32_t ms, unsigned read);   /* 0 = normal */
static bool (*band_visible)(uint8_t cam, uint32_t ms);
static void (*band_pixel)(uint8_t cam, uint32_t ms, uint16_t *x, uint16_t *y);   /* NULL = image center */
static uint32_t stall_at_ms, stall_ms;
static unsigned reads;

static uint32_t ms_now(void) { return (uint32_t)(now_us / 1000U); }

static void spend(uint64_t us)
{
    now_us += us;
    if (stall_ms != 0U && ms_now() >= stall_at_ms) {
        now_us += (uint64_t)stall_ms * 1000U;
        stall_ms = 0;
    }
    if (now_us >= end_us) { longjmp(finished, 1); }
}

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
    spend((uint64_t)n * 87U);       /* 115200 baud */
    return n;
}

bool cam_clock_init(void) { return true; }
/* A key is received once its time comes. */
static bool key_due(void) { return keys != NULL && keys[keys_used] != '\0' && ms_now() >= key_ms[keys_used]; }

uint32_t cam_clock_ms(void)
{
    if (terminal_irq_enabled && key_due()) {
        /* The terminal UART holds a byte: its receive interrupt runs. */
        test_terminal_uart.RBUFSR = USIC_CH_RBUFSR_RDV0_Msk;
        test_terminal_receive_handler();
        assert(test_terminal_uart.RBUFSR == 0U);
    }
    return ms_now() + 0xFFFFFF00U;      /* wraps during every test */
}
void XMC_Delay(uint32_t milliseconds) { spend((uint64_t)milliseconds * 1000U); }
void xbee_tx_init(void) {}
size_t pixy_packet_pack(uint8_t seq, const pixy_cam_frame_t cams[PIXY_NUM_CAMS], uint8_t *out, size_t cap)
{
    (void)seq; (void)cams; (void)out; (void)cap;
    assert(0);
    return 0;
}

bool xbee_send(const uint8_t *data, size_t len)
{
    assert(len == TRACK_PKT_POSITION_SIZE && packet_count < MAX_PACKETS);
    track_position_t p;
    for (size_t i = 0; i < len; i++) {
        bool complete = track_parser_feed(&parser, data[i], &p);
        assert(complete == (i + 1U == len));
    }
    packets[packet_count].t = ms_now();
    packets[packet_count++].p = p;
    return true;
}

/* Returns each image once, then busy until the next one, like a Pixy2. */
void pixy_frame_update(uint8_t cam, uint8_t sigmap, pixy_cam_frame_t *frame)
{
    assert(cam < PIXY_NUM_CAMS && sigmap == TRACK_REQUEST_SIGMAP);
    int8_t result = read_result == NULL ? 0 : read_result(cam, ms_now(), reads++);
    bool new_image = false;
    while (next_image_us[cam] <= now_us) {
        next_image_us[cam] += IMAGE_US;
        images_taken[cam]++;
        new_image = true;
    }
    if (result != 0) {
        spend(result == PIXY_ERR_BUSY ? 300U : 1200U);
        frame->status = result;
        if (result != PIXY_ERR_BUSY) { frame->count = 0; }
        return;
    }
    if (!new_image) {
        spend(300U);
        frame->status = PIXY_ERR_BUSY;
        return;
    }
    spend(1500U);
    images_read[cam]++;
    frame->status = 0;
    frame->count = 0;
    if (band_visible == NULL || band_visible(cam, ms_now())) {
        uint16_t x = 158, y = 104;
        if (band_pixel != NULL) { band_pixel(cam, ms_now(), &x, &y); }
        frame->count = 1;
        frame->blocks[0] = (pixy_block_t){ 1, x, y, 12, 12, 0, 0 };
#if TRACK_ORIENT
        /* The top knuckle ball, just beyond the band. */
        frame->blocks[frame->count++] = (pixy_block_t){ TRACK_KNUCKLE_TOP, x, (uint16_t)(y - 20U), 8, 8, 0, 0 };
#endif
    }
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

static void run(uint32_t until_ms)
{
    now_us = 0;
    end_us = (uint64_t)until_ms * 1000U;
    next_image_us[0] = 5000U;       /* the cameras are not in sync */
    next_image_us[1] = 13000U;
    memset(images_taken, 0, sizeof(images_taken));
    memset(images_read, 0, sizeof(images_read));
    packet_count = keys_used = reads = 0;
    terminal_irq_enabled = false;
    rx_head = rx_tail = 0;
    output_length = 0;
    output[0] = '\0';
    track_parser_reset(&parser);
    if (setjmp(finished) == 0) { camera_main(); }
    read_result = NULL;
    band_visible = NULL;
    band_pixel = NULL;
    keys = NULL;
    stall_ms = 0;
}

static bool valid(unsigned i) { return (packets[i].p.flags & TRACK_POS_VALID) != 0U; }

/* Number of valid and not valid packets sent in [from, to) ms. */
static void count(uint32_t from, uint32_t to, unsigned *good, unsigned *bad)
{
    *good = *bad = 0;
    for (unsigned i = 0; i < packet_count; i++) {
        if (packets[i].t < from || packets[i].t >= to) { continue; }
        if (valid(i)) { ++*good; } else { ++*bad; }
    }
}

static int8_t a_fails(uint8_t cam, uint32_t ms, unsigned read)
{
    (void)read;
    return cam == 0U && ms >= 4000U && ms < 6000U ? PIXY_ERR_CHECKSUM : 0;
}
static int8_t b_freezes(uint8_t cam, uint32_t ms, unsigned read)
{
    (void)read;
    return cam == 1U && ms >= 4000U && ms < 6000U ? PIXY_ERR_BUSY : 0;
}
static int8_t some_fail(uint8_t cam, uint32_t ms, unsigned read)
{
    (void)ms;
    return cam == 0U && read % 14U == 0U ? PIXY_ERR_NO_SYNC : 0;
}
static bool a_loses_band(uint8_t cam, uint32_t ms) { return cam != 0U || ms < 4000U || ms >= 6000U; }
static bool one_image_in_three(uint8_t cam, uint32_t ms) { (void)cam; return (ms / 17U) % 3U == 0U; }

static void press(const char *list, uint32_t first, uint32_t second)
{
    keys = list;
    key_ms[0] = first;
    key_ms[1] = second;
}

/* Typed text, such as a saved line sent by scripts/camera-terminal.py: all of it
   received at ms. */
static char typed[2048];
static unsigned typed_count;
static void type_reset(void)
{
    typed_count = 0;
    typed[0] = '\0';
    keys = typed;
}
static void type_at(const char *text, uint32_t ms)
{
    for (const char *c = text; *c != '\0'; c++) {
        assert(typed_count + 1U < sizeof(typed));
        key_ms[typed_count] = ms;
        typed[typed_count++] = *c;
    }
    typed[typed_count] = '\0';
}

static unsigned occurrences(const char *text)
{
    unsigned n = 0;
    for (const char *at = strstr(output, text); at != NULL; at = strstr(at + 1, text)) { n++; }
    return n;
}

/* The line starting with prefix in the output, without its newline. */
static void copy_line(const char *prefix, char *line, size_t size)
{
    const char *at = strstr(output, prefix);
    assert(at != NULL);
    size_t n = strcspn(at, "\r\n");
    assert(n < size);
    memcpy(line, at, n);
    line[n] = '\0';
}

static char saved_line[400];            /* the calibration line test_calibration printed */

/* Calibration: cameras turned (A by 90 degrees), tilted, not at 90 degrees to
   each other, with lens distortion. The user's hand area is 1.6 times the arm's. */
typedef struct { double c[3], r[3], d[3], f[3], k1; } cam_t;
static cam_t cams[PIXY_NUM_CAMS];

static double dot3(const double *a, const double *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

static cam_t look(double cx, double cy, double cz, double tx, double ty, double tz, double roll, double k1)
{
    cam_t k = { { cx, cy, cz }, { 0 }, { 0 }, { tx - cx, ty - cy, tz - cz }, k1 };
    double n = sqrt(dot3(k.f, k.f));
    for (int i = 0; i < 3; i++) { k.f[i] /= n; }
    double r[3] = { k.f[1], -k.f[0], 0.0 };
    n = sqrt(dot3(r, r));
    for (int i = 0; i < 3; i++) { r[i] /= n; }
    double d[3] = { k.f[1] * r[2] - k.f[2] * r[1], k.f[2] * r[0] - k.f[0] * r[2], k.f[0] * r[1] - k.f[1] * r[0] };
    double t = roll * M_PI / 180.0;
    for (int i = 0; i < 3; i++) {
        k.r[i] = cos(t) * r[i] + sin(t) * d[i];
        k.d[i] = -sin(t) * r[i] + cos(t) * d[i];
    }
    return k;
}

static void view(uint8_t cam, const float arm[3], float px[2])
{
    const cam_t *k = &cams[cam];
    const double hand[3] = { 1.6 * (arm[0] - TRACK_HOME_X_MM), 1.6 * (arm[1] - TRACK_HOME_Y_MM),
                             1.6 * (arm[2] - TRACK_HOME_Z_MM) };
    double q[3] = { hand[0] - k->c[0], hand[1] - k->c[1], hand[2] - k->c[2] };
    double z = dot3(q, k->f), xn = dot3(q, k->r) / z, yn = dot3(q, k->d) / z;
    double f = 1.0 + k->k1 * (xn * xn + yn * yn);
    px[0] = (float)(157.5 + 273.7 * xn * f);
    px[1] = (float)(103.5 + 285.7 * yn * f);
    assert(z > 0.0 && px[0] > 10.0f && px[0] < 305.0f && px[1] > 10.0f && px[1] < 197.0f);
}

static uint32_t user_moves_ms;          /* until then the user copies the arm... */
static uint32_t b_wrong_from_ms;        /* from then on camera B sees something 40 px lower */
static float user_spot[2][3];           /* ...then holds the band here, then here */

static void user_band(uint8_t cam, uint32_t ms, uint16_t *x, uint16_t *y)
{
    float arm[3] = { TRACK_HOME_X_MM, TRACK_HOME_Y_MM, TRACK_HOME_Z_MM }, px[2];
    if (ms >= user_moves_ms) {
        memcpy(arm, user_spot[ms >= user_moves_ms + 3000U], sizeof(arm));
    } else {
        for (unsigned i = packet_count; i-- > 0U;) {
            if (!valid(i)) { continue; }
            arm[0] = packets[i].p.x_mm;
            arm[1] = packets[i].p.y_mm;
            arm[2] = packets[i].p.z_mm;
            break;
        }
    }
    view(cam, arm, px);
    if (cam == 1U && ms >= b_wrong_from_ms) { px[1] += 40.0f; }
    *x = (uint16_t)lroundf(px[0]);
    *y = (uint16_t)lroundf(px[1]);
}

/* Whether all packets in [from, to) ms are valid and within mm of xyz. */
static bool all_near(uint32_t from, uint32_t to, const float xyz[3], float mm)
{
    unsigned n = 0;
    for (unsigned i = 0; i < packet_count; i++) {
        if (packets[i].t < from || packets[i].t >= to) { continue; }
        float dx = packets[i].p.x_mm - xyz[0], dy = packets[i].p.y_mm - xyz[1], dz = packets[i].p.z_mm - xyz[2];
        if (!valid(i) || sqrtf(dx * dx + dy * dy + dz * dz) > mm) { return false; }
        n++;
    }
    return n > 0U;
}

static void test_calibration(void)
{
    cams[0] = look(650, 60, 160, 0, 0, 0, 90, -0.1);
    cams[1] = look(120, -570, -90, 20, 0, 30, -35, -0.1);

    /* c, then Enter for each point every 1.5 s, then Enter to follow. */
    static char list[TRACK_CAL_POINTS + 3U];
    list[0] = 'c';
    memset(&list[1], '\r', TRACK_CAL_POINTS + 1U);
    keys = list;
    for (unsigned i = 0; i < TRACK_CAL_POINTS + 2U; i++) { key_ms[i] = 1000U + 1500U * i; }
    const uint32_t follow_ms = key_ms[TRACK_CAL_POINTS + 1U];
    const float spot1[3] = { 130.0f, -40.0f, 60.0f }, spot2[3] = { 100.0f, 60.0f, 15.0f };
    user_moves_ms = follow_ms;
    memcpy(user_spot[0], spot1, sizeof(spot1));
    memcpy(user_spot[1], spot2, sizeof(spot2));
    band_pixel = user_band;
    b_wrong_from_ms = UINT32_MAX;
    run(follow_ms + 6000U);

    /* The arm goes to each point in turn: to the first after c (key 0), and to
       the next after the Enter (key i) that saves point i - 1 in half a second. */
    unsigned good, bad;
    count(0, 1000, &good, &bad);
    assert(good == 0U);
    for (unsigned i = 0; i < TRACK_CAL_POINTS; i++) {
        float xyz[3];
        track_cal_target(i, xyz);
        assert(all_near(key_ms[i] + 700U, key_ms[i + 1U], xyz, 0.0f));
    }
    count(key_ms[TRACK_CAL_POINTS] + 700U, follow_ms, &good, &bad);
    assert(good == 0U && bad >= 10U);       /* calibrated: holds until Enter */
    assert(strstr(output, "Calibration: the arm visits 9 positions, 2 times (18 points)."));
    assert(strstr(output, "Point 1 of 18: arm home (middle) (117, 0, 43). When it stops"));
    assert(strstr(output, "Point 18 of 18: arm forward, left, down (137, 70, 10)."));
    assert(strstr(output, "Saved. The readings varied by 0 px.") && strstr(output, "Calibrated. The points are"));
    /* A status line while calibrating: every image since the last line showed the
       band (how many depends on timing, which printing shifts). */
    const char *status = strstr(output, "  -> calibrating, arm at point 2 of 18 (137, 70, 76)");
    assert(status != NULL);
    const char *status_line = status;
    while (status_line > output && status_line[-1] != '\n') { status_line--; }
    const char *cam_b = strstr(status_line, "B S1 (");
    unsigned shown, of;
    assert(cam_b != NULL && cam_b < status && sscanf(strchr(cam_b, ')') + 1, " %u/%u", &shown, &of) == 2);
    assert(shown == of && of >= 28U && of <= 34U);
    assert(strstr(output, "press Enter to follow") && strstr(output, "Following: the arm goes"));
    assert(!strstr(output, "Redo it") && !strstr(output, "failed") && !strstr(output, "CHECK"));

    /* It then follows the band, in arm mm. */
    assert(all_near(follow_ms + 600U, follow_ms + 3000U, spot1, 4.0f));
    assert(all_near(follow_ms + 3600U, follow_ms + 6000U, spot2, 4.0f));
    assert(strstr(output, "band at arm 130 -40 60 mm") || strstr(output, "band at arm 130 -40 59 mm") ||
           strstr(output, "band at arm 130 -39 60 mm") || strstr(output, "band at arm 129 -40 60 mm"));

    /* The printed line gives the same calibration. It is printed for
       scripts/camera-terminal.py to save, with the end line (no orientation
       line: this build has no orientation). */
    const char *line = strstr(output, "#define TRACK_CALIBRATION {");
    assert(line != NULL);
    copy_line("#define TRACK_CALIBRATION {", saved_line, sizeof(saved_line));
    assert(strstr(output, "scripts/camera-terminal.py saves this calibration as a new file in calibration/arm/ "
                          "(with screen, save the #define lines there yourself):\n#define TRACK_CALIBRATION {"));
    assert(strstr(line, "}\n#define TRACK_CALIBRATION_END\nEnter = follow (the arm goes to the position matching "
                        "the band), c = calibrate again (position and orientation), p = position only.\n"));
    assert(occurrences("#define TRACK_CALIBRATION_END") == 1U);
    track_calibration_t cal = { .valid = true };
    const char *at = line + strlen("#define TRACK_CALIBRATION");
    for (unsigned i = 0; i < 24U; i++) {
        while (*at == ' ' || *at == '{' || *at == ',' || *at == '}') { at++; }
        char *end;
        cal.cam[i / 12U][i % 12U] = strtof(at, &end);
        assert(end != at);
        at = end;
    }
    while (*at == ' ' || *at == '}') { at++; }
    assert(*at == '\n');
    float pixel[2][2], found[3], mismatch;
    view(0, spot1, pixel[0]);
    view(1, spot1, pixel[1]);
    assert(track_triangulate(&cal, pixel, found, &mismatch) && mismatch < 2.0f);
    assert(fabsf(found[0] - spot1[0]) < 3.0f && fabsf(found[1] - spot1[1]) < 3.0f && fabsf(found[2] - spot1[2]) < 3.0f);

    /* Camera B keeps seeing something else: a warning. */
    keys = list;
    b_wrong_from_ms = follow_ms + 1000U;
    band_pixel = user_band;
    run(follow_ms + 3000U);
    assert(strstr(output, "CHECK: cameras disagree by "));
}

#if TRACK_ORIENT
/* The result of an orientation run: what fitted, and for a part that did not,
   why and what stays in use. */
static void test_orient_messages(void)
{
    static track_state_t s;
    memset(&s, 0, sizeof(s));
    for (unsigned k = 0; k < TRACK_ORIENT_SIGS; k++) { s.orient.ball_deg[k] = TRACK_ORIENT_UNKNOWN; }

    /* Roll does not line up, with an earlier roll in use; pitch fits. */
    s.orient.roll_gain = 0.97f;
    s.orient.ball_deg[0] = -109.0f;
    s.orient.ball_deg[1] = 35.0f;
    s.orient.pitch_gain = 1.1f;
    s.orient.top_deg = 18.0f;
    s.orient.bottom_deg = TRACK_ORIENT_UNKNOWN;
    s.orient_fit.roll = (track_orient_part_t){ TRACK_ORIENT_FIT_SCATTER, 0.6f, 25.4f };
    s.orient_fit.pitch = (track_orient_part_t){ TRACK_ORIENT_FIT_OK, 1.1f, 4.2f };
    output_length = 0;
    output[0] = '\0';
    print_orient_done(&s);
    assert(strstr(output, "Orientation calibrated (pitch only).\n"
                          "  Roll (servo 2): did not fit: the poses do not line up: typical error 25 degrees, "
                          "and at most 20 fits. Turn your hand the arm's way at every pose (or the mirror way at "
                          "every pose), as far as the arm's, and check the ball colors. The previous roll "
                          "calibration is still in use, so the arm turns as before this run. Press o to try "
                          "again.\n"
                          "  Pitch (servo 3): typical error 4 degrees, from the top knuckle ball\n"));

    /* The hand hardly turned, no roll before; the knuckle balls never seen
       twice, no pitch before. */
    s.orient.roll_gain = s.orient.pitch_gain = 0.0f;
    s.orient_fit.roll = (track_orient_part_t){ TRACK_ORIENT_FIT_GAIN, -0.12f, 3.0f };
    s.orient_fit.pitch = (track_orient_part_t){ TRACK_ORIENT_FIT_UNSEEN, 0.0f, 0.0f };
    output_length = 0;
    output[0] = '\0';
    print_orient_part(&s, true);
    print_orient_part(&s, false);
    assert(strcmp(output, "  Roll (servo 2): did not fit: your hand turned about 0.1 times as far as the arm's "
                          "(0.3 to 3 times fits). Turn it about as far as the arm's. Roll stays not calibrated.\n"
                          "  Pitch (servo 3): did not fit: no knuckle ball was located at two of the poses that "
                          "tilt the hand, so nothing links them. Keep more of the knuckle balls in both cameras' "
                          "view. Pitch stays not calibrated.\n") == 0);

    /* Both fit. */
    s.orient.roll_gain = 1.02f;
    s.orient.pitch_gain = 0.95f;
    s.orient.bottom_deg = -20.0f;
    s.orient_fit.roll = (track_orient_part_t){ TRACK_ORIENT_FIT_OK, 1.02f, 3.0f };
    s.orient_fit.pitch = (track_orient_part_t){ TRACK_ORIENT_FIT_OK, 0.95f, 2.0f };
    output_length = 0;
    output[0] = '\0';
    print_orient_done(&s);
    assert(strstr(output, "Orientation calibrated.\n  Roll (servo 2): typical error 3 degrees, from wrist balls S1 S2"));
    assert(strstr(output, "  Pitch (servo 3): typical error 2 degrees, from the top bottom knuckle balls\n"));
    assert(!strstr(output, "did not fit"));
}

/* With knuckle balls: o before calibrating, c going on to the orientation poses,
   s during them, then following. */
static void test_orientation_keys(void)
{
    cams[0] = look(650, 60, 160, 0, 0, 0, 90, -0.1);
    cams[1] = look(120, -570, -90, 20, 0, 30, -35, -0.1);
    static char list[TRACK_CAL_POINTS + 6U];
    list[0] = 'o';
    list[1] = 'c';
    memset(&list[2], '\r', TRACK_CAL_POINTS);
    list[TRACK_CAL_POINTS + 2U] = 's';
    list[TRACK_CAL_POINTS + 3U] = '\r';
    list[TRACK_CAL_POINTS + 4U] = '\0';
    keys = list;
    key_ms[0] = 500U;
    for (unsigned i = 1; i <= TRACK_CAL_POINTS + 1U; i++) { key_ms[i] = 1000U + 1500U * (i - 1U); }
    const uint32_t stop_ms = key_ms[TRACK_CAL_POINTS + 1U] + 1000U, follow_ms = stop_ms + 1000U;
    key_ms[TRACK_CAL_POINTS + 2U] = stop_ms;
    key_ms[TRACK_CAL_POINTS + 3U] = follow_ms;
    user_moves_ms = follow_ms;
    const float spot[3] = { 130.0f, -40.0f, 60.0f };
    memcpy(user_spot[0], spot, sizeof(spot));
    memcpy(user_spot[1], spot, sizeof(spot));
    band_pixel = user_band;
    b_wrong_from_ms = UINT32_MAX;
    run(follow_ms + 2000U);

    assert(strstr(output, "Hand orientation: wrist balls (the band) for roll, servo 2; knuckle balls S5 (top) "
                          "S7 (bottom) for pitch, servo 3. Orientation not calibrated (o)."));
    assert(strstr(output, "Calibrate the cameras first (press c): the orientation needs them."));
    assert(strstr(output, "Then the arm shows 9 hand poses for the hand's orientation (o runs only those)."));
    assert(strstr(output, "#define TRACK_CALIBRATION {"));
    assert(strstr(output, "The camera calibration is in use now. Next, the hand's orientation (s skips it)."));
    assert(strstr(output, "Pose 1 of 9: the arm's hand palm down, level. When it stops"));
    assert(strstr(output, "-> orientation pose 1 of 9 (palm down, level), located:"));
    assert(strstr(output, " top 30/30"));
    assert(strstr(output, "Orientation calibration stopped. The camera calibration and the previous orientation "
                          "calibration (if any) are in use."));
    assert(strstr(output, "Following: the arm goes") && !strstr(output, "TRACK_ORIENT_CALIBRATION {"));

    /* Points and poses: the arm's hand level and palm down; following: no
       orientation until it is calibrated. */
    unsigned points = 0, poses = 0, following = 0;
    for (unsigned i = 0; i < packet_count; i++) {
        const track_position_t *q = &packets[i].p;
        const uint32_t t = packets[i].t;
        if (t >= key_ms[1] + 100U && t < key_ms[TRACK_CAL_POINTS + 1U]) {
            assert((q->flags & (TRACK_POS_VALID | TRACK_POS_ROLL | TRACK_POS_PITCH)) ==
                   (TRACK_POS_VALID | TRACK_POS_ROLL | TRACK_POS_PITCH) && q->roll_ddeg == 0 && q->pitch_ddeg == 0);
            points++;
        } else if (t >= key_ms[TRACK_CAL_POINTS + 1U] + 700U && t < stop_ms) {
            assert((q->flags & (TRACK_POS_ROLL | TRACK_POS_PITCH)) == (TRACK_POS_ROLL | TRACK_POS_PITCH));
            assert(q->x_mm == TRACK_HOME_X_MM && q->y_mm == TRACK_HOME_Y_MM && q->z_mm == TRACK_HOME_Z_MM);
            poses++;
        } else if (t >= follow_ms + 600U && valid(i)) {
            assert((q->flags & (TRACK_POS_ROLL | TRACK_POS_PITCH)) == 0U);
            following++;
        }
    }
    assert(points > 400U && poses > 5U && following > 20U);
}
#endif

/* c, or p for the position only, then Enter for each point every 1.5 s from 1 s;
   returns when the last point was saved. */
static uint32_t calibration_keys(char key)
{
    static char list[TRACK_CAL_POINTS + 2U];
    list[0] = key;
    memset(&list[1], '\r', TRACK_CAL_POINTS);
    list[TRACK_CAL_POINTS + 1U] = '\0';
    keys = list;
    for (unsigned i = 0; i <= TRACK_CAL_POINTS; i++) { key_ms[i] = 1000U + 1500U * i; }
    return key_ms[TRACK_CAL_POINTS];
}

static void user_holds(const float spot1[3], const float spot2[3], uint32_t from_ms)
{
    user_moves_ms = from_ms;
    memcpy(user_spot[0], spot1, 3U * sizeof(float));
    memcpy(user_spot[1], spot2, 3U * sizeof(float));
    band_pixel = user_band;
    b_wrong_from_ms = UINT32_MAX;
}

#if !TRACK_ORIENT
static bool b_loses_band(uint8_t cam, uint32_t ms) { return cam != 1U || ms < 4400U || ms >= 6000U; }

/* Loading a saved calibration line (l in scripts/camera-terminal.py) and p. */
static void test_loading(void)
{
    const float spot1[3] = { 130.0f, -40.0f, 60.0f }, spot2[3] = { 100.0f, 60.0f, 15.0f };
    unsigned good, bad;
    cams[0] = look(650, 60, 160, 0, 0, 0, 90, -0.1);
    cams[1] = look(120, -570, -90, 20, 0, 30, -35, -0.1);

    /* The line test_calibration printed: the arm follows without Enter, and
       there is nothing new to save. */
    type_reset();
    type_at(saved_line, 1000);
    type_at("\r", 1000);
    user_holds(spot1, spot2, 0);
    run(6000);
    assert(strstr(output, "Not calibrated: calibration/arm/ had no calibration when this was built."));
    count(0, 1000, &good, &bad);
    assert(good == 0U && bad >= 15U);
    assert(strstr(output, "Camera calibration loaded. Following: the arm goes to the position matching the band. "
                          "s = stop, c = calibrate again (position and orientation), p = position only.\n"));
    assert(all_near(1600, 3000, spot1, 4.0f));
    assert(all_near(3600, 6000, spot2, 4.0f));
    assert(!strstr(output, "TRACK_CALIBRATION_END") && !strstr(output, "Not loaded"));

    /* Camera B sees no color for 1.6 s: the arm goes on with camera A alone for
       TRACK_ONE_CAM_MS, then holds, and follows again once B sees the band. */
    type_reset();
    type_at(saved_line, 1000);
    type_at("\r", 1000);
    user_holds(spot1, spot2, 0);
    band_visible = b_loses_band;
    run(8000);
    assert(all_near(4400U + 60U, 4400U + TRACK_ONE_CAM_MS - 60U, spot2, 4.0f));
    count(4400U + TRACK_ONE_CAM_MS + 60U, 6000, &good, &bad);
    assert(good == 0U && bad >= 25U);
    assert(all_near(6100, 8000, spot2, 4.0f));
    assert(strstr(output, "mm from camera A alone (B lost it "));
    assert(strstr(output, "-> arm holds, camera B has not seen a listed color for over 300 ms\n"));
    assert(strstr(output, "A S1 (") && strstr(output, "B no color 0/30"));

    /* Lines that are not a calibration change nothing, and the letters in them
       are not keys: cut off, too long, or something else. */
    char cut[200];
    memcpy(cut, saved_line, 150U);
    strcpy(&cut[150], "\r");
    static char too_long[800];
    memset(too_long, '1', sizeof(too_long) - 2U);
    memcpy(too_long, saved_line, strlen(saved_line));
    strcpy(&too_long[sizeof(too_long) - 2U], "\r");
    type_reset();
    type_at("#junk c p\r", 1000);
    type_at(cut, 1500);
    type_at(too_long, 2000);
    type_at("#define TRACK_CALIBRATION_END\r", 2500);
    user_holds(spot1, spot2, 0);
    run(4000);
    assert(occurrences("Not loaded: that is not a complete calibration line. The calibration in use stays.") == 4U);
    assert(!strstr(output, "Calibration: the arm visits") && !strstr(output, "loaded."));
    count(0, 4000, &good, &bad);
    assert(good == 0U);

    /* Loading during a calibration (after 2 points) stops it, and the loaded
       one is followed. */
    type_reset();
    type_at("c", 1000);
    type_at("\r", 2500);
    type_at("\r", 4000);
    type_at(saved_line, 4500);
    type_at("\r", 4500);
    user_holds(spot1, spot2, 4500);
    run(9000);
    assert(strstr(output, "Saved. ") && strstr(output, "\nCalibration stopped.\nCamera calibration loaded."));
    assert(all_near(5100, 7500, spot1, 4.0f));
    assert(!strstr(output, "TRACK_CALIBRATION_END"));

    /* p: the points, then the calibration printed for saving, as after c. */
    const uint32_t last_ms = calibration_keys('p');
    user_holds(spot1, spot2, UINT32_MAX);
    run(last_ms + 2000U);
    for (unsigned i = 0; i < TRACK_CAL_POINTS; i++) {
        float xyz[3];
        track_cal_target(i, xyz);
        assert(all_near(key_ms[i] + 700U, key_ms[i + 1U], xyz, 0.0f));
    }
    count(last_ms + 700U, last_ms + 2000U, &good, &bad);
    assert(good == 0U && bad >= 10U);       /* holds until Enter */
    assert(strstr(output, "Calibration: the arm visits 9 positions, 2 times (18 points)."));
    assert(!strstr(output, "Position only") && !strstr(output, "hand poses"));     /* no orientation here */
    assert(strstr(output, "Calibrated. The points are"));
    assert(occurrences("#define TRACK_CALIBRATION {") == 1U && occurrences("#define TRACK_CALIBRATION_END") == 1U);
}
#endif

#if TRACK_ORIENT
/* With knuckle balls: p calibrates the position only; loading a camera line
   and an orientation line; o after loading. */
static void test_position_only(void)
{
    const float spot[3] = { 130.0f, -40.0f, 60.0f };
    cams[0] = look(650, 60, 160, 0, 0, 0, 90, -0.1);
    cams[1] = look(120, -570, -90, 20, 0, 30, -35, -0.1);
    const uint32_t last_ms = calibration_keys('p');
    user_holds(spot, spot, UINT32_MAX);
    run(last_ms + 3000U);
    assert(strstr(output, "Position only: the orientation calibration in use stays (o calibrates it)."));
    assert(!strstr(output, "hand poses") && !strstr(output, "Pose 1 of 9"));
    assert(strstr(output, "Calibrated. The points are"));
    /* No orientation calibrated yet: the camera line alone, then the end line. */
    assert(strstr(output, "}\n#define TRACK_CALIBRATION_END\nEnter = follow (the arm goes to the position matching "
                          "the band), c = calibrate again (position and orientation), p = position only, "
                          "o = orientation only.\n"));
    assert(!strstr(output, "TRACK_ORIENT_CALIBRATION {"));
    unsigned good, bad;
    count(last_ms + 700U, last_ms + 3000U, &good, &bad);
    assert(good == 0U && bad >= 30U);       /* holds until Enter, no poses */
    char camera_line[400];
    copy_line("#define TRACK_CALIBRATION {", camera_line, sizeof(camera_line));

    /* The orientation alone needs the cameras; after the camera line it loads.
       Then o runs the poses, and s stops them with nothing new to save. */
    static const char orient_line[] =
        "#define TRACK_ORIENT_CALIBRATION { 1.05, 12, 80.5, 150, 214, 1000, 290, 1000, 1.1, 9.5, -9.25, 20.5, "
        "52.25, 51 }\r";
    type_reset();
    type_at(orient_line, 500);
    type_at(camera_line, 1000);
    type_at("\r", 1000);
    type_at(orient_line, 1000);
    type_at("o", 3000);
    type_at("s", 4500);
    user_holds(spot, spot, 0);
    run(6000);
    assert(strstr(output, "Not loaded: the orientation needs a camera calibration first."));
    assert(strstr(output, "Camera calibration loaded. Following: the arm goes to the position matching the band. "
                          "s = stop, c = calibrate again (position and orientation), p = position only, "
                          "o = orientation only.\n\nOrientation loaded: roll (servo 2) calibrated, pitch (servo 3) "
                          "calibrated.\n"));
    assert(all_near(1600, 3000, spot, 4.0f));
    assert(strstr(output, "Orientation calibration: the camera calibration stays as it is."));
    assert(strstr(output, "Pose 1 of 9: the arm's hand palm down, level."));
    assert(strstr(output, "Orientation calibration stopped."));
    assert(!strstr(output, "TRACK_CALIBRATION_END"));
}
#endif

#ifdef TRACK_CALIBRATION
/* Built with a saved calibration (calibration/arm/test.h, as camera/Makefile
   would): the arm follows from the start, without Enter. TRACK_CALIBRATION is
   these cameras without lens distortion (tests/run_tests.py). */
static void test_startup(void)
{
    const float spot1[3] = { 130.0f, -40.0f, 60.0f }, spot2[3] = { 100.0f, 60.0f, 15.0f };
    cams[0] = look(650, 60, 160, 0, 0, 0, 90, 0.0);
    cams[1] = look(120, -570, -90, 20, 0, 30, -35, 0.0);
    user_holds(spot1, spot2, 0);
    run(6000);
    /* It says which calibration it was built with (scripts/camera-terminal.py
       reads that line), then follows after a moment, without Enter. */
    assert(strstr(output, "Built-in calibration: calibration/arm/test.h\n"));
    assert(strstr(output, "Calibration calibration/arm/test.h: following in 1 s (the arm then goes to the position "
                          "matching the band), unless the camera terminal sends a newer saved calibration first. "
                          "s = stop, Enter = follow now, c = calibrate again (position and orientation), "
                          "p = position only, u = drop the calibration"));
    unsigned good, bad;
    count(0, 950, &good, &bad);
    assert(good == 0U && bad >= 15U);
    assert(strstr(output, "\nFollowing: the arm goes to the position matching the band.\n"));
    assert(all_near(1600, 3000, spot1, 2.0f));
    assert(all_near(3600, 6000, spot2, 2.0f));
    assert(!strstr(output, "Not calibrated") && !strstr(output, "TRACK_CALIBRATION_END"));

    /* s during the wait stays stopped; Enter follows. */
    press("s\r", 500, 2000);
    user_holds(spot1, spot2, 0);
    run(3000);
    count(0, 2000, &good, &bad);
    assert(good == 0U && bad >= 35U);
    assert(all_near(2600, 3000, spot1, 2.0f));

    /* A saved calibration the terminal sends during the wait is followed at once. */
    static const float built[2][12] = TRACK_CALIBRATION;
    char line[600];
    size_t n = (size_t)snprintf(line, sizeof(line), "#define TRACK_CALIBRATION {");
    for (unsigned c = 0; c < 2U; c++) {
        n += (size_t)snprintf(line + n, sizeof(line) - n, "%s {", c ? "," : "");
        for (unsigned i = 0; i < 12U; i++)
            n += (size_t)snprintf(line + n, sizeof(line) - n, "%s %.9g", i ? "," : "", (double)built[c][i]);
        n += (size_t)snprintf(line + n, sizeof(line) - n, " }");
    }
    snprintf(line + n, sizeof(line) - n, " }\r");
    type_reset();
    type_at(line, 400);
    user_holds(spot1, spot2, 0);
    run(3000);
    assert(strstr(output, "Camera calibration loaded. Following"));
    assert(!strstr(output, "\nFollowing: the arm goes to the position matching the band.\n"));
    count(600, 950, &good, &bad);
    assert(good >= 6U);
    assert(all_near(1600, 3000, spot1, 2.0f));
}
#endif

int main(void)
{
    unsigned good, bad;

#ifdef TRACK_CALIBRATION
    test_startup();
    printf("PASS: camera loop built with a saved calibration says which, follows after a moment, stays stopped after s, and follows a calibration sent meanwhile at once\n");
    return 0;
#endif

    /* A packet every 50 ms with no drift, and almost every image used. */
    run(20000);
    assert(packet_count >= 398U && packet_count <= 400U);
    for (unsigned i = 1; i < packet_count; i++) {
        uint32_t gap = packets[i].t - packets[i - 1U].t;
        assert(gap >= 35U && gap <= 65U);
        assert(packets[i].p.seq == (uint8_t)(packets[i - 1U].p.seq + 1U));
    }
    int drift = (int)(packets[packet_count - 1U].t - packets[0].t) - (int)(packet_count - 1U) * 50;
    assert(drift >= -15 && drift <= 15);        /* over 20 s */
    for (unsigned c = 0; c < PIXY_NUM_CAMS; c++) {
        assert(images_taken[c] >= 1190U && images_read[c] * 100U >= images_taken[c] * 97U);
    }
    count(0, 20000, &good, &bad);
    assert(good == 0U);                 /* nothing is valid before Enter */
#if TRACK_ORIENT
    assert(strstr(output, "A S1 (158,104) top 30/30  B S1 (158,104) top 30/30  band"));
    assert(strstr(output, "press Enter to set the origin") && !strstr(output, "read error"));
    test_orient_messages();
    test_orientation_keys();
    test_position_only();
    printf("PASS: camera loop with knuckle balls: orientation keys and messages (why a part did not fit), c "
           "going on to the poses, s during them, p for the position only, loading the orientation\n");
    return 0;
#endif
    assert(strstr(output, "A S1 (158,104) 30/30  B S1 (158,104) 30/30  band"));
    assert(strstr(output, "press Enter to set the origin") && !strstr(output, "read error"));

    /* Enter sets the origin from 10 readings (half a second); s stops. */
    press("\rs", 1000, 3000);
    run(4000);
    count(1600, 3000, &good, &bad);
    assert(good >= 27U && bad == 0U);
    count(0, 1400, &good, &bad);
    assert(good == 0U);
    count(3100, 4000, &good, &bad);
    assert(good == 0U && bad >= 16U);
    assert(strstr(output, "Origin set.") && strstr(output, "Averaged 10 readings.") && strstr(output, "Stopped."));

    /* Camera A cannot be read for 2 s: it says so, packets stop being valid
       within about 0.2 s, and following resumes afterwards. */
    press("\r", 1000, 0);
    read_result = a_fails;
    run(8000);
    count(4000 + TRACK_STALE_MS + 60U, 6000, &good, &bad);
    assert(good == 0U && bad >= 34U);
    count(6150, 8000, &good, &bad);
    assert(good >= 35U && bad == 0U);
    assert(strstr(output, "A CANNOT READ CAMERA 0/0 [") && strstr(output, "read errors, last: checksum]  B S1"));
    assert(!strstr(output, "no color"));

    /* Camera B freezes, always busy: the same, with a different message. */
    press("\r", 1000, 0);
    read_result = b_freezes;
    run(8000);
    count(4000 + TRACK_STALE_MS + 60U, 6000, &good, &bad);
    assert(good == 0U && bad >= 34U);
    count(6150, 8000, &good, &bad);
    assert(good >= 35U && bad == 0U);
    assert(strstr(output, "B NO NEW IMAGES 0/0  ") && !strstr(output, "read error") && !strstr(output, "no color"));

    /* Camera A sees no color: not an error. */
    press("\r", 1000, 0);
    band_visible = a_loses_band;
    run(8000);
    count(4100, 6000, &good, &bad);
    assert(good == 0U && bad >= 36U);
    assert(strstr(output, "A no color 0/30  B S1") && !strstr(output, "read error"));
    assert(!strstr(output, "CANNOT READ") && !strstr(output, "NO NEW IMAGES"));

    /* Occasional read errors are counted but do not interrupt following. */
    press("\r", 1000, 0);
    read_result = some_fail;
    run(8000);
    count(2000, 8000, &good, &bad);
    assert(good >= 118U && bad == 0U);
    assert(strstr(output, "read errors, last: no sync]  B S1") && !strstr(output, "CANNOT READ"));

    /* Both cameras see the band in only one image in three: nearly every packet
       is still valid. */
    press("\r", 1000, 0);
    band_visible = one_image_in_three;
    run(8000);
    count(2500, 8000, &good, &bad);
    assert(good * 100U >= (good + bad) * 90U);

    /* After a long pause, packets carry on at the normal rate, without a burst. */
    stall_at_ms = 3000;
    stall_ms = 700;
    run(6000);
    for (unsigned i = 1; i < packet_count; i++) { assert(packets[i].t - packets[i - 1U].t >= 35U); }
    count(3700, 6000, &good, &bad);
    assert(good + bad >= 44U && good + bad <= 47U);

    test_calibration();
#if !TRACK_ORIENT
    test_loading();
#endif

    fprintf(stdout, "PASS: camera loop sends every %u ms, uses each image, separates read errors, "
                    "frozen cameras and missing colors, handles keys and pauses, calibrates, prints the "
                    "calibration for saving, and loads a saved one\n", TRACK_PERIOD_MS);
    return 0;
}
