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
static uint32_t key_ms[40];             /* ...at these times */
static unsigned keys_used;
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
uint32_t cam_clock_ms(void) { return ms_now() + 0xFFFFFF00U; }     /* wraps during every test */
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

uint32_t XMC_UART_CH_GetStatusFlag(XMC_USIC_CH_t *uart)
{
    assert(uart == &test_terminal_uart);
    return keys != NULL && keys[keys_used] != '\0' && ms_now() >= key_ms[keys_used] ?
           XMC_UART_CH_STATUS_FLAG_RECEIVE_INDICATION : 0U;
}
void XMC_UART_CH_ClearStatusFlag(XMC_USIC_CH_t *uart, uint32_t flags) { (void)uart; (void)flags; }
uint16_t XMC_UART_CH_GetReceivedData(XMC_USIC_CH_t *uart) { (void)uart; return (uint16_t)keys[keys_used++]; }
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
    assert(strstr(output, "B S1 (") && strstr(output, "30/30  -> calibrating, arm at point 2 of 18 (137, 70, 76)"));
    assert(strstr(output, "press Enter to follow") && strstr(output, "Following: the arm goes"));
    assert(!strstr(output, "Redo it") && !strstr(output, "failed") && !strstr(output, "CHECK"));

    /* It then follows the band, in arm mm. */
    assert(all_near(follow_ms + 600U, follow_ms + 3000U, spot1, 4.0f));
    assert(all_near(follow_ms + 3600U, follow_ms + 6000U, spot2, 4.0f));
    assert(strstr(output, "band at arm 130 -40 60 mm") || strstr(output, "band at arm 130 -40 59 mm") ||
           strstr(output, "band at arm 130 -39 60 mm") || strstr(output, "band at arm 129 -40 60 mm"));

    /* The printed line gives the same calibration. */
    const char *line = strstr(output, "#define TRACK_CALIBRATION {");
    assert(line != NULL);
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
    assert(strstr(output, "Then the arm shows 8 hand poses for the hand's orientation (o runs only those)."));
    assert(strstr(output, "#define TRACK_CALIBRATION {"));
    assert(strstr(output, "The camera calibration is in use now. Next, the hand's orientation (s skips it)."));
    assert(strstr(output, "Pose 1 of 8: the arm's hand palm down, level. When it stops"));
    assert(strstr(output, "-> orientation pose 1 of 8 (palm down, level), located:"));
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

int main(void)
{
    unsigned good, bad;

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
    test_orientation_keys();
    printf("PASS: camera loop with knuckle balls: orientation keys and messages, c going on to the poses, "
           "s during them\n");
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

    fprintf(stdout, "PASS: camera loop sends every %u ms, uses each image, separates read errors, "
                    "frozen cameras and missing colors, handles keys and pauses, and calibrates\n", TRACK_PERIOD_MS);
    return 0;
}
