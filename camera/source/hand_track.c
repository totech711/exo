#include "hand_track.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "track_calibration.h"

#define SIDE (TRACK_CAM_B_ON_RIGHT ? 1.0f : -1.0f)

static float limit(float value, float low, float high)
{
    return fminf(fmaxf(value, low), high);
}

/* True if the object reaches within TRACK_EDGE_PX of the image edge. */
static bool at_edge(const pixy_block_t *b)
{
#if TRACK_EDGE_PX > 0
    int left = (int)b->x - (int)b->w / 2, right = (int)b->x + ((int)b->w + 1) / 2;
    int top = (int)b->y - (int)b->h / 2, bottom = (int)b->y + ((int)b->h + 1) / 2;
    return left <= TRACK_EDGE_PX || top <= TRACK_EDGE_PX ||
           right >= TRACK_IMAGE_RIGHT_PX - TRACK_EDGE_PX || bottom >= TRACK_IMAGE_BOTTOM_PX - TRACK_EDGE_PX;
#else
    (void)b;
    return false;
#endif
}

/* Big enough and clear of the image edge. */
static bool clear(const pixy_block_t *b)
{
    return b->w >= TRACK_MIN_SIZE_PX && b->h >= TRACK_MIN_SIZE_PX && !at_edge(b);
}

/* A band color, big enough and clear of the edge. */
static bool usable(const pixy_block_t *b)
{
    return b->sig >= 1U && b->sig <= TRACK_NUM_SIGS && (TRACK_SIGMAP & PIXY_SIG(b->sig)) != 0U && clear(b);
}

static bool within(float dx, float dy, float distance)
{
    return dx * dx + dy * dy <= distance * distance;
}

/* Fills found[] with the largest object of each color in the best group (NULL
   where a color is missing) and returns the number of colors. */
static unsigned find_group(const pixy_block_t *blocks, uint8_t count, float band_px,
                           const pixy_block_t *found[TRACK_NUM_SIGS])
{
    unsigned best_colors = 0;
    uint32_t best_area = 0;

    for (uint8_t seed = 0; seed < count; seed++) {
        if (!usable(&blocks[seed])) { continue; }

        const pixy_block_t *group[TRACK_NUM_SIGS] = { 0 };
        uint32_t area[TRACK_NUM_SIGS] = { 0 }, total = 0;
        unsigned colors = 0;
        for (uint8_t i = 0; i < count; i++) {
            const pixy_block_t *b = &blocks[i];
            uint32_t size = (uint32_t)b->w * b->h;
            if (!usable(b) || size <= area[b->sig - 1U] ||
                !within((float)b->x - blocks[seed].x, (float)b->y - blocks[seed].y, band_px)) {
                continue;
            }
            group[b->sig - 1U] = b;
            area[b->sig - 1U] = size;
        }
        for (unsigned c = 0; c < TRACK_NUM_SIGS; c++) {
            colors += group[c] != 0;
            total += area[c];
        }
        if (colors < best_colors || (colors == best_colors && total <= best_area)) { continue; }
        best_colors = colors;
        best_area = total;
        for (unsigned c = 0; c < TRACK_NUM_SIGS; c++) { found[c] = group[c]; }
    }
    return best_colors;
}

/* Updates the center from the balls in found[]. gap_ms is the time since the
   previous image. */
static void update_band(track_band_t *band, float band_px,
                        const pixy_block_t *const found[TRACK_NUM_SIGS], unsigned colors,
                        uint32_t now_ms, float gap_ms)
{
    const float learn = gap_ms / (TRACK_BAND_LEARN_MS + gap_ms);
    const float recenter = gap_ms / (TRACK_BAND_RECENTER_MS + gap_ms);
    float mean_x = 0.0f, mean_y = 0.0f, x = 0.0f, y = 0.0f;
    unsigned known = 0;
    for (unsigned c = 0; c < TRACK_NUM_SIGS; c++) {
        if (found[c] == 0) { continue; }
        mean_x += (float)found[c]->x / (float)colors;
        mean_y += (float)found[c]->y / (float)colors;
        if (band->ball[c].known) {
            x += (float)found[c]->x - band->ball[c].x;
            y += (float)found[c]->y - band->ball[c].y;
            known++;
        }
    }

    /* Best: visible balls whose place on the band is known. If there are none,
       keep a recent center, assuming the hand has barely moved. */
    bool usable_center = true;
    if (known > 0U) {
        x /= (float)known;
        y /= (float)known;
    } else if (band->started && now_ms - band->found_ms <= TRACK_BAND_RECENT_MS) {
        x = band->x;
        y = band->y;
    } else {
        usable_center = false;
    }

    /* Otherwise, or if the result is too far from the balls, start again from
       their average. */
    if (!usable_center || !within(x - mean_x, y - mean_y, band_px)) {
        for (unsigned c = 0; c < TRACK_NUM_SIGS; c++) { band->ball[c].known = false; }
        x = mean_x;
        y = mean_y;
    }

    /* Remember where each visible ball is. */
    float middle_x = 0.0f, middle_y = 0.0f;
    known = 0;
    for (unsigned c = 0; c < TRACK_NUM_SIGS; c++) {
        if (found[c] != 0) {
            float dx = (float)found[c]->x - x, dy = (float)found[c]->y - y;
            float rate = band->ball[c].known ? learn : 1.0f;
            if (!band->ball[c].known) { band->ball[c].x = band->ball[c].y = 0.0f; }
            band->ball[c].x += rate * (dx - band->ball[c].x);
            band->ball[c].y += rate * (dy - band->ball[c].y);
            band->ball[c].known = true;
            band->ball[c].seen_ms = now_ms;
        }
        if (band->ball[c].known) {
            middle_x += band->ball[c].x;
            middle_y += band->ball[c].y;
            known++;
        }
    }

    /* Slowly move the center to the middle of all known balls. Each ball's
       position (center + offset) stays the same, so nothing jumps. */
    middle_x *= recenter / (float)known;
    middle_y *= recenter / (float)known;
    for (unsigned c = 0; c < TRACK_NUM_SIGS; c++) {
        band->ball[c].x -= middle_x;
        band->ball[c].y -= middle_y;
    }
    band->x = x + middle_x;
    band->y = y + middle_y;
    band->started = true;
    band->found_ms = now_ms;
}

bool track_add_image(track_band_t *band, float band_px, const pixy_block_t *blocks,
                     uint8_t count, uint32_t now_ms)
{
    uint32_t gap_ms = band->has_image ? now_ms - band->image_ms : 0U;
    if (gap_ms > TRACK_MAX_IMAGE_GAP_MS) { gap_ms = TRACK_MAX_IMAGE_GAP_MS; }
    band->has_image = true;
    band->image_ms = now_ms;
    band->images++;

    for (unsigned c = 0; c < TRACK_NUM_SIGS; c++) {
        if (now_ms - band->ball[c].seen_ms > TRACK_BAND_MEMORY_MS) { band->ball[c].known = false; }
    }

    const pixy_block_t *found[TRACK_NUM_SIGS] = { 0 };
    unsigned colors = find_group(blocks, count, band_px, found);
    if (colors == 0U) { return false; }

    update_band(band, band_px, found, colors, now_ms, (float)gap_ms);
    band->found_x[band->found % TRACK_READING_IMAGES] = band->x;
    band->found_y[band->found % TRACK_READING_IMAGES] = band->y;
    band->found++;
    for (unsigned c = 0; c < TRACK_NUM_SIGS; c++) {
        if (found[c] != 0) { band->found_colors |= (uint8_t)PIXY_SIG(c + 1U); }
    }

    /* Each ball: the band's, and the largest object of each knuckle color near
       the band. */
    for (unsigned c = 0; c < TRACK_NUM_SIGS; c++) {
        const pixy_block_t *ball = found[c];
        if ((TRACK_KNUCKLE_SIGMAP & PIXY_SIG(c + 1U)) != 0U) {
            uint32_t largest = 0;
            for (uint8_t i = 0; i < count; i++) {
                const pixy_block_t *b = &blocks[i];
                uint32_t size = (uint32_t)b->w * b->h;
                if (b->sig != c + 1U || !clear(b) || size <= largest ||
                    !within((float)b->x - band->x, (float)b->y - band->y, TRACK_KNUCKLE_REACH * band_px)) {
                    continue;
                }
                ball = b;
                largest = size;
            }
        }
        if (ball == 0) { continue; }
        band->sig_sum[c].x += (float)ball->x;
        band->sig_sum[c].y += (float)ball->y;
        band->sig_sum[c].count++;
    }
    return true;
}

/* Sorts the values, then averages them without the lowest and highest skip. */
static float middle_average(float *values, unsigned count, unsigned skip, float *spread)
{
    for (unsigned i = 1; i < count; i++) {
        float value = values[i];
        unsigned j = i;
        for (; j > 0U && values[j - 1U] > value; j--) { values[j] = values[j - 1U]; }
        values[j] = value;
    }
    *spread = values[count - 1U] - values[0];

    float sum = 0.0f;
    for (unsigned i = skip; i < count - skip; i++) { sum += values[i]; }
    return sum / (float)(count - 2U * skip);
}

track_cam_point_t track_read_band(track_band_t *band, uint32_t now_ms)
{
    track_cam_point_t *center = &band->center;
    if (band->found > 0U) {
        unsigned n = band->found < TRACK_READING_IMAGES ? band->found : TRACK_READING_IMAGES;
        const unsigned skip = (n - 1U) / 2U;    /* keeps the middle one, or two */
        float spread;
        center->x = middle_average(band->found_x, n, skip, &spread);
        center->y = middle_average(band->found_y, n, skip, &spread);
        center->seen = center->fresh = true;
        band->colors = band->found_colors;
    } else {
        center->fresh = false;
        if (band->images > 0U || !band->has_image || now_ms - band->image_ms > TRACK_STALE_MS) {
            center->seen = false;
            band->colors = 0;
        }
    }

    /* Each ball, the same way: seen while it is in the new images, or while there
       are none and the last ones are recent. */
    const bool stale = !band->has_image || now_ms - band->image_ms > TRACK_STALE_MS;
    for (unsigned c = 0; c < TRACK_NUM_SIGS; c++) {
        track_cam_point_t *ball = &band->sig_point[c];
        if (band->sig_sum[c].count > 0U) {
            ball->x = band->sig_sum[c].x / (float)band->sig_sum[c].count;
            ball->y = band->sig_sum[c].y / (float)band->sig_sum[c].count;
            ball->seen = ball->fresh = true;
        } else {
            ball->fresh = false;
            if (band->images > 0U || stale) { ball->seen = false; }
        }
        band->sig_sum[c].x = band->sig_sum[c].y = 0.0f;
        band->sig_sum[c].count = 0;
    }

    band->images = 0;
    band->found = 0;
    band->found_colors = 0;
    return *center;
}

track_hand_t track_locate(track_cam_point_t a, track_cam_point_t b)
{
    const float dist_a = TRACK_DIST_A_MM, dist_b = TRACK_DIST_B_MM;

    /* Direction to the band center (offset / depth). Image right is the user's left in
       camera A, and forward in camera B when B is on the user's right. Camera B
       on the left is the same layout mirrored in y. */
    float ya = SIDE * (a.x - TRACK_A_CENTER_X_PX) / TRACK_FOCAL_X_PX;
    float xb = SIDE * (b.x - TRACK_B_CENTER_X_PX) / TRACK_FOCAL_X_PX;
    float za = (TRACK_A_CENTER_Y_PX - a.y) / TRACK_FOCAL_Y_PX;
    float zb = (TRACK_B_CENTER_Y_PX - b.y) / TRACK_FOCAL_Y_PX;

    /* Lines of sight seen from above, with y pointing away from camera B:
         y = ya * (dist_a - x)  and  x = xb * (dist_b + y)
       The two depths are (dist_a - x) and (dist_b + y). */
    float scale = 1.0f / (1.0f + ya * xb);
    float x = xb * (dist_b + ya * dist_a) * scale;
    float y = ya * (dist_a - xb * dist_b) * scale;
    float z_a = za * (dist_a - x);
    float z_b = zb * (dist_b + y);

    track_hand_t hand = { x, SIDE * y, (z_a + z_b) / 2.0f, z_a - z_b };
    return hand;
}

/* Calibration points, as steps of TRACK_CAL_D*_MM from home: home, then the
   corners of the box, in an order that changes one direction at a time. */
static const int8_t spot[TRACK_CAL_SPOTS][3] = {
    { 0, 0, 0 },
    { 1, 1, 1 }, { 1, -1, 1 }, { -1, -1, 1 }, { -1, 1, 1 },
    { -1, 1, -1 }, { -1, -1, -1 }, { 1, -1, -1 }, { 1, 1, -1 },
};
static const char *const spot_name[TRACK_CAL_SPOTS] = {
    "home (middle)",
    "forward, left, up", "forward, right, up", "back, right, up", "back, left, up",
    "back, left, down", "back, right, down", "forward, right, down", "forward, left, down",
};

void track_cal_target(unsigned point, float xyz[3])
{
    const int8_t *step = spot[point % TRACK_CAL_SPOTS];
    xyz[0] = (float)(TRACK_HOME_X_MM + step[0] * TRACK_CAL_DX_MM);
    xyz[1] = (float)(TRACK_HOME_Y_MM + step[1] * TRACK_CAL_DY_MM);
    xyz[2] = (float)(TRACK_HOME_Z_MM + step[2] * TRACK_CAL_DZ_MM);
}

const char *track_cal_name(unsigned point)
{
    return spot_name[point % TRACK_CAL_SPOTS];
}

/* Numbers in a saved orientation line */
#define ORIENT_NUMBERS (4U + TRACK_ORIENT_SIGS + TRACK_ORIENT_DISTANCES)

/* No orientation calibration: nothing learned. */
static void clear_orientation(track_orient_cal_t *orient)
{
    memset(orient, 0, sizeof(*orient));
    for (unsigned c = 0; c < TRACK_ORIENT_SIGS; c++) { orient->ball_deg[c] = TRACK_ORIENT_UNKNOWN; }
    orient->top_deg = orient->bottom_deg = TRACK_ORIENT_UNKNOWN;
}

/* A saved orientation: roll gain, each signature's wrist angle, pitch gain, top
   and bottom knuckle angles, then the distances from the band center to the
   wrist balls and the top and bottom knuckle balls. */
static void orientation_from(const float value[ORIENT_NUMBERS], track_orient_cal_t *orient)
{
    orient->roll_gain = value[0];
    for (unsigned c = 0; c < TRACK_ORIENT_SIGS; c++) { orient->ball_deg[c] = value[1U + c]; }
    orient->pitch_gain = value[1U + TRACK_ORIENT_SIGS];
    orient->top_deg = value[2U + TRACK_ORIENT_SIGS];
    orient->bottom_deg = value[3U + TRACK_ORIENT_SIGS];
    for (unsigned k = 0; k < TRACK_ORIENT_DISTANCES; k++) {
        orient->distance_mm[k] = value[4U + TRACK_ORIENT_SIGS + k];
    }
}

void track_init(track_state_t *state)
{
    memset(state, 0, sizeof(*state));
    state->mode = TRACK_WAITING;
    state->one_cam = -1;
    state->x = TRACK_HOME_X_MM;
    state->y = TRACK_HOME_Y_MM;
    state->z = TRACK_HOME_Z_MM;
#ifdef TRACK_CALIBRATION
    static const float saved[2][12] = TRACK_CALIBRATION;
    memcpy(state->cal.cam, saved, sizeof(saved));
    state->cal.valid = true;
#endif
#ifdef TRACK_ORIENT_CALIBRATION
    static const float orient[ORIENT_NUMBERS] = TRACK_ORIENT_CALIBRATION;
    orientation_from(orient, &state->orient);
    float spread;   /* a calibration saved before the band order was set gets it too */
    track_orient_use_band_order(&state->orient, NULL, &spread);
#else
    clear_orientation(&state->orient);
#endif
}

static const char *skip_spaces(const char *p)
{
    while (*p == ' ' || *p == '\t') { p++; }
    return p;
}

/* After optional spaces, the character c: returns what follows it, or NULL. */
static const char *expect(const char *p, char c)
{
    if (p == NULL) { return NULL; }
    p = skip_spaces(p);
    return *p == c ? p + 1 : NULL;
}

/* count numbers separated by commas, then '}': returns what follows, or NULL. */
static const char *read_numbers(const char *p, unsigned count, float *value)
{
    for (unsigned i = 0; p != NULL && i < count; i++) {
        if (i > 0U) { p = expect(p, ','); }
        if (p == NULL) { break; }
        p = skip_spaces(p);
        char *end;
        value[i] = strtof(p, &end);
        p = end != p && isfinite(value[i]) ? end : NULL;
    }
    return expect(p, '}');
}

/* The text after "#define NAME " if the line starts with it, else NULL. */
static const char *after_define(const char *line, const char *name)
{
    static const char define[] = "#define ";
    const size_t length = strlen(name);
    if (strncmp(line, define, sizeof(define) - 1U) != 0) { return NULL; }
    line += sizeof(define) - 1U;
    return strncmp(line, name, length) == 0 && line[length] == ' ' ? line + length : NULL;
}

bool track_parse_calibration(const char *line, track_calibration_t *cal)
{
    float value[2][12];
    const char *p = expect(after_define(line, "TRACK_CALIBRATION"), '{');
    for (unsigned c = 0; c < 2U; c++) {
        if (c > 0U) { p = expect(p, ','); }
        p = expect(p, '{');
        if (p != NULL) { p = read_numbers(p, 12U, value[c]); }
    }
    p = expect(p, '}');
    if (p == NULL || *skip_spaces(p) != '\0') { return false; }
    memcpy(cal->cam, value, sizeof(value));
    cal->valid = true;
    return true;
}

bool track_parse_orientation(const char *line, track_orient_cal_t *orient)
{
    float value[ORIENT_NUMBERS];
    const char *p = expect(after_define(line, "TRACK_ORIENT_CALIBRATION"), '{');
    if (p != NULL) { p = read_numbers(p, ORIENT_NUMBERS, value); }
    if (p == NULL || *skip_spaces(p) != '\0') { return false; }
    orientation_from(value, orient);
    return true;
}

void track_load_calibration(track_state_t *state, const track_calibration_t *cal)
{
    track_stop(state);
    state->cal = *cal;
    state->cal.valid = true;
    clear_orientation(&state->orient);
    state->cal_unsaved = false;
}

bool track_load_orientation(track_state_t *state, const track_orient_cal_t *orient)
{
    if (!state->cal.valid) { return false; }
    if (state->mode == TRACK_CALIBRATING) { track_stop(state); }
    state->orient = *orient;
    float spread;
    track_orient_use_band_order(&state->orient, NULL, &spread);
    state->cal_unsaved = false;
    return true;
}

void track_set_balls(track_state_t *state, const track_cam_point_t a[TRACK_NUM_SIGS],
                     const track_cam_point_t b[TRACK_NUM_SIGS])
{
    memcpy(state->balls[0], a, sizeof(state->balls[0]));
    memcpy(state->balls[1], b, sizeof(state->balls[1]));
}

void track_set_origin(track_state_t *state)
{
    state->mode = TRACK_CAPTURING;
    state->samples = 0;
    state->polls = 0;
}

bool track_follow(track_state_t *state)
{
    if (!state->cal.valid) { return false; }
    state->mode = TRACK_FOLLOWING;
    state->target_set = false;
    state->roll_set = state->pitch_set = false;
    state->both_set = false;    /* one camera alone only after both have seen the band */
    return true;
}

void track_stop(track_state_t *state)
{
    state->mode = TRACK_WAITING;
    state->cal_capturing = false;
    state->cal_redo = false;
    state->cal_orient = false;
    state->cal_then_orient = false;
}

void track_forget_calibration(track_state_t *state)
{
    state->cal.valid = false;
    state->orient.roll_gain = state->orient.pitch_gain = 0.0f;
    state->cal_unsaved = false;
    track_stop(state);
}

/* The arm goes to the first calibration point; the poses follow if then_orient. */
static void begin_points(track_state_t *state, bool then_orient)
{
    state->mode = TRACK_CALIBRATING;
    state->cal_point = 0;
    state->cal_capturing = false;
    state->cal_redo = false;
    state->fitted.valid = false;
    state->cal_orient = false;
    state->cal_then_orient = then_orient;
}

void track_start_calibration(track_state_t *state)
{
    begin_points(state, TRACK_ORIENT);
}

void track_start_position(track_state_t *state)
{
    begin_points(state, false);
}

/* The arm goes home and shows the first orientation pose. */
static void begin_orientation(track_state_t *state)
{
    state->mode = TRACK_CALIBRATING;
    state->cal_orient = true;
    state->cal_then_orient = false;
    state->cal_capturing = false;
    state->cal_redo = false;
    state->orient_pose = 0;
    for (unsigned k = 0; k < TRACK_ORIENT_DISTANCES; k++) {
        state->distance_sum[k] = 0.0f;
        state->distance_count[k] = 0;
    }
}

bool track_start_orientation(track_state_t *state)
{
    if (!TRACK_ORIENT || !state->cal.valid) { return false; }
    begin_orientation(state);
    return true;
}

void track_capture_point(track_state_t *state)
{
    if (state->mode != TRACK_CALIBRATING) { return; }
    state->cal_capturing = true;
    state->samples = 0;
    state->polls = 0;
}

bool track_previous_point(track_state_t *state)
{
    if (state->mode != TRACK_CALIBRATING) { return false; }
    if (state->cal_orient) {
        if (state->orient_pose == 0U) { return false; }
        state->orient_pose--;
        state->cal_capturing = false;
        return true;
    }
    if (state->cal_redo || state->cal_point == 0U) { return false; }
    state->cal_point--;
    state->cal_capturing = false;
    return true;
}

bool track_accept_calibration(track_state_t *state)
{
    if (state->mode != TRACK_CALIBRATING || state->cal_orient || !state->cal_redo || !state->fitted.valid) {
        return false;
    }
    state->cal = state->fitted;
    state->cal_unsaved = true;
    if (state->cal_then_orient) { begin_orientation(state); }
    else { track_stop(state); }
    return true;
}

static track_event_t capture_origin(track_state_t *state, bool fresh)
{
    /* Skip readings where a camera misses the band or has no new image. */
    if (state->located && fresh) { state->readings[state->samples++] = state->hand; }

    if (state->samples < TRACK_ORIGIN_SAMPLES) {
        if (++state->polls < TRACK_ORIGIN_MAX_POLLS) { return TRACK_EVENT_NONE; }
        track_stop(state);
        return TRACK_EVENT_ORIGIN_NOT_SEEN;
    }

    const unsigned skip = TRACK_ORIGIN_SAMPLES / 4U;
    float x[TRACK_ORIGIN_SAMPLES], y[TRACK_ORIGIN_SAMPLES];
    float z[TRACK_ORIGIN_SAMPLES], z_gap[TRACK_ORIGIN_SAMPLES];
    for (unsigned i = 0; i < TRACK_ORIGIN_SAMPLES; i++) {
        x[i] = state->readings[i].x;
        y[i] = state->readings[i].y;
        z[i] = state->readings[i].z;
        z_gap[i] = state->readings[i].z_gap;
    }
    state->origin.x = middle_average(x, TRACK_ORIGIN_SAMPLES, skip, &state->spread.x);
    state->origin.y = middle_average(y, TRACK_ORIGIN_SAMPLES, skip, &state->spread.y);
    state->origin.z = middle_average(z, TRACK_ORIGIN_SAMPLES, skip, &state->spread.z);
    state->origin.z_gap = middle_average(z_gap, TRACK_ORIGIN_SAMPLES, skip, &state->spread.z_gap);

    state->x = TRACK_HOME_X_MM;
    state->y = TRACK_HOME_Y_MM;
    state->z = TRACK_HOME_Z_MM;
    state->target_set = true;
    state->mode = TRACK_FOLLOWING;
    return TRACK_EVENT_ORIGIN_SET;
}

/* Fits both cameras to all points. A point that does not fit is redone first. */
static track_event_t finish_calibration(track_state_t *state)
{
    float point[TRACK_CAL_POINTS][3];
    for (unsigned i = 0; i < TRACK_CAL_POINTS; i++) { track_cal_target(i, point[i]); }

    bool fitted = track_fit(point, state->cal_pixel[0], state->cal_pixel[1], TRACK_CAL_POINTS,
                            &state->fitted, state->cal_error_mm);
    float sum = 0.0f;
    state->cal_worst_mm = 0.0f;
    for (unsigned i = 0; fitted && i < TRACK_CAL_POINTS; i++) {
        sum += state->cal_error_mm[i] * state->cal_error_mm[i];
        state->cal_worst_mm = fmaxf(state->cal_worst_mm, state->cal_error_mm[i]);
    }
    state->cal_rms_mm = sqrtf(sum / (float)TRACK_CAL_POINTS);

    unsigned bad = track_find_bad_point(point, state->cal_pixel[0], state->cal_pixel[1],
                                        TRACK_CAL_POINTS, fitted, state->cal_error_mm, TRACK_CAL_BAD_MM);
    if (bad < TRACK_CAL_POINTS) {
        state->cal_point = bad;
        state->cal_redo = true;
        return TRACK_EVENT_CAL_REDO;
    }
    const bool then_orient = state->cal_then_orient;
    track_stop(state);
    if (!fitted) { return TRACK_EVENT_CAL_FAILED; }
    state->cal = state->fitted;
    state->cal_unsaved = true;
    if (then_orient) { begin_orientation(state); }
    return TRACK_EVENT_CAL_DONE;
}

/* Targets the current calibration point and, after Enter, averages where both
   cameras see the band, like the origin. */
static track_event_t calibrate(track_state_t *state, track_cam_point_t a, track_cam_point_t b)
{
    float target[3];
    track_cal_target(state->cal_point, target);
    state->x = target[0];
    state->y = target[1];
    state->z = target[2];
    if (!state->cal_capturing) { return TRACK_EVENT_NONE; }

    if (a.seen && b.seen && a.fresh && b.fresh) {
        float *reading = state->cal_reading[state->samples++];
        reading[0] = a.x;
        reading[1] = a.y;
        reading[2] = b.x;
        reading[3] = b.y;
    }
    if (state->samples < TRACK_ORIGIN_SAMPLES) {
        if (++state->polls < TRACK_ORIGIN_MAX_POLLS) { return TRACK_EVENT_NONE; }
        state->cal_capturing = false;
        return TRACK_EVENT_CAL_NOT_SEEN;
    }
    state->cal_capturing = false;

    const unsigned skip = TRACK_ORIGIN_SAMPLES / 4U;
    float average[4];
    state->cal_spread_px = 0.0f;
    for (unsigned k = 0; k < 4U; k++) {
        float values[TRACK_ORIGIN_SAMPLES], spread;
        for (unsigned i = 0; i < TRACK_ORIGIN_SAMPLES; i++) { values[i] = state->cal_reading[i][k]; }
        average[k] = middle_average(values, TRACK_ORIGIN_SAMPLES, skip, &spread);
        state->cal_spread_px = fmaxf(state->cal_spread_px, spread);
    }
    const unsigned p = state->cal_point;
    state->cal_pixel[0][p][0] = average[0];
    state->cal_pixel[0][p][1] = average[1];
    state->cal_pixel[1][p][0] = average[2];
    state->cal_pixel[1][p][1] = average[3];

    if (!state->cal_redo && ++state->cal_point < TRACK_CAL_POINTS) { return TRACK_EVENT_CAL_POINT_SAVED; }
    state->cal_redo = false;
    return finish_calibration(state);
}

/* A ball's distance from the band center: while calibrating the orientation, the
   average of the times both cameras saw it, if any; otherwise the calibrated one. */
static float ball_distance(const track_state_t *state, unsigned kind)
{
    if (state->mode == TRACK_CALIBRATING && state->cal_orient && state->distance_count[kind] > 0U) {
        return state->distance_sum[kind] / (float)state->distance_count[kind];
    }
    return state->orient.distance_mm[kind];
}

/* Calibrated, with the band located: locates each ball and measures the angles
   (state->raw). A ball both cameras see is located from both; one only one camera
   sees, at its distance from the band center. */
static void measure_orientation(track_state_t *state)
{
    static float ball[TRACK_NUM_SIGS][3];
    const float center[3] = { state->hand.x, state->hand.y, state->hand.z };
    const bool learning = state->mode == TRACK_CALIBRATING && state->cal_orient;
    uint8_t located = 0;
    for (unsigned c = 0; c < TRACK_NUM_SIGS; c++) {
        const uint32_t bit = PIXY_SIG(c + 1U);
        if ((TRACK_REQUEST_SIGMAP & bit) == 0U) { continue; }
        const unsigned kind = (TRACK_SIG_BIT(TRACK_KNUCKLE_TOP) & bit) ? TRACK_ORIENT_TOP :
                              (TRACK_SIG_BIT(TRACK_KNUCKLE_BOTTOM) & bit) ? TRACK_ORIENT_BOTTOM : TRACK_ORIENT_RING;
        const track_cam_point_t *a = &state->balls[0][c], *b = &state->balls[1][c];
        if (a->seen && b->seen) {
            const float pixel[2][2] = { { a->x, a->y }, { b->x, b->y } };
            float mismatch;
            if (!track_triangulate(&state->cal, pixel, ball[c], &mismatch) || mismatch > TRACK_BALL_MISMATCH_PX) {
                continue;
            }
            located |= (uint8_t)bit;
            if (learning) {
                float dx = ball[c][0] - center[0], dy = ball[c][1] - center[1], dz = ball[c][2] - center[2];
                state->distance_sum[kind] += sqrtf(dx * dx + dy * dy + dz * dz);
                state->distance_count[kind]++;
            }
        } else if (a->seen || b->seen) {
            const track_cam_point_t *one = a->seen ? a : b;
            const float pixel[2] = { one->x, one->y }, distance = ball_distance(state, kind);
            if (distance > 0.0f && track_on_sphere(state->cal.cam[a->seen ? 0 : 1], pixel, center, distance, ball[c])) {
                located |= (uint8_t)bit;
            }
        }
    }
    const float *top = (located & TRACK_SIG_BIT(TRACK_KNUCKLE_TOP)) ?
                       ball[TRACK_SIG_INDEX(TRACK_KNUCKLE_TOP)] : 0;
    const float *bottom = (located & TRACK_SIG_BIT(TRACK_KNUCKLE_BOTTOM)) ?
                          ball[TRACK_SIG_INDEX(TRACK_KNUCKLE_BOTTOM)] : 0;
    track_orient_measure(center, (const float (*)[3])ball, (uint8_t)(located & TRACK_SIGMAP), top, bottom,
                         &state->raw);
}

/* Combines the readings for one orientation pose: each ball measured in at
   least half of them. Returns false if the pose lacks what it is for: a wrist
   ball to turn the hand, a knuckle ball to tilt it, either for pose 0. */
static bool combine_pose(track_state_t *state, track_orient_raw_t *pose)
{
    const unsigned n = TRACK_ORIGIN_SAMPLES, need = (n + 1U) / 2U;
    pose->wrist = 0;
    pose->top = pose->bottom = false;
    for (unsigned c = 0; c < TRACK_ORIENT_SIGS; c++) {
        float sx = 0.0f, sy = 0.0f;
        unsigned count = 0;
        for (unsigned i = 0; i < n; i++) {
            const track_orient_raw_t *r = &state->orient_reading[i];
            if (!(r->wrist & (1U << c))) { continue; }
            sx += sinf(r->ball_deg[c] / 57.2957795f);
            sy += cosf(r->ball_deg[c] / 57.2957795f);
            count++;
        }
        pose->ball_deg[c] = 0.0f;
        if (count < need) { continue; }
        pose->ball_deg[c] = atan2f(sx, sy) * 57.2957795f;
        pose->wrist |= (uint8_t)(1U << c);
    }
    for (unsigned k = 0; k < 2U; k++) {
        float values[TRACK_ORIGIN_SAMPLES], spread;
        unsigned count = 0;
        for (unsigned i = 0; i < n; i++) {
            const track_orient_raw_t *r = &state->orient_reading[i];
            if (k == 0U ? r->top : r->bottom) { values[count++] = k == 0U ? r->top_deg : r->bottom_deg; }
        }
        float angle = count >= need ? middle_average(values, count, count / 4U, &spread) : 0.0f;
        if (k == 0U) { pose->top = count >= need; pose->top_deg = angle; }
        else { pose->bottom = count >= need; pose->bottom_deg = angle; }
    }

    float roll, pitch;
    track_orient_pose(state->orient_pose, &roll, &pitch);
    const bool wrist = pose->wrist != 0U, knuckle = pose->top || pose->bottom;
    if (roll != 0.0f) { return wrist; }
    if (pitch != 0.0f) { return knuckle; }
    return wrist || knuckle;
}

/* Fits the orientation. Each part that fits replaces the old one. */
static track_event_t finish_orientation(track_state_t *state)
{
    track_orient_cal_t fitted;
    bool any = track_orient_fit(state->orient_saved, &fitted, &state->orient_fit);
    float distance[TRACK_ORIENT_DISTANCES];
    for (unsigned k = 0; k < TRACK_ORIENT_DISTANCES; k++) { distance[k] = ball_distance(state, k); }
    track_stop(state);
    if (!any) { return TRACK_EVENT_ORIENT_FAILED; }
    state->cal_unsaved = true;
    memcpy(state->orient.distance_mm, distance, sizeof(distance));
    if (fitted.roll_gain != 0.0f) {
        state->orient.roll_gain = fitted.roll_gain;
        memcpy(state->orient.ball_deg, fitted.ball_deg, sizeof(fitted.ball_deg));
    }
    if (fitted.pitch_gain != 0.0f) {
        state->orient.pitch_gain = fitted.pitch_gain;
        state->orient.top_deg = fitted.top_deg;
        state->orient.bottom_deg = fitted.bottom_deg;
    }
    return TRACK_EVENT_ORIENT_DONE;
}

/* The arm shows the current pose at home; after Enter, the angles are averaged. */
static track_event_t calibrate_orientation(track_state_t *state, bool fresh)
{
    track_orient_pose(state->orient_pose, &state->roll, &state->pitch);
    state->x = TRACK_HOME_X_MM;
    state->y = TRACK_HOME_Y_MM;
    state->z = TRACK_HOME_Z_MM;
    if (!state->cal_capturing) { return TRACK_EVENT_NONE; }

    if (state->located && fresh) { state->orient_reading[state->samples++] = state->raw; }
    if (state->samples < TRACK_ORIGIN_SAMPLES) {
        if (++state->polls < TRACK_ORIGIN_MAX_POLLS) { return TRACK_EVENT_NONE; }
        state->cal_capturing = false;
        return TRACK_EVENT_ORIENT_NOT_SEEN;
    }
    state->cal_capturing = false;
    if (!combine_pose(state, &state->orient_saved[state->orient_pose])) { return TRACK_EVENT_ORIENT_NOT_SEEN; }
    if (++state->orient_pose < TRACK_ORIENT_POSES) { return TRACK_EVENT_ORIENT_POSE_SAVED; }
    return finish_orientation(state);
}

/* Following: roll and pitch from the angles measured, smoothed. Pitch uses the
   roll measured now, or the last one. */
static void follow_orientation(track_state_t *state)
{
    const float alpha = (float)(TRACK_EMA_ALPHA);
    float roll, pitch;
    if (track_orient_roll(&state->orient, &state->raw, &roll)) {
        roll = limit(roll, -180.0f, 180.0f);
        state->roll = state->roll_set ? state->roll + alpha * (roll - state->roll) : roll;
        state->roll_set = state->roll_now = true;
    }
    if (track_orient_pitch(&state->orient, &state->raw, state->roll_set ? state->roll : 0.0f, &pitch)) {
        pitch = limit(pitch, -90.0f, 90.0f);
        state->pitch = state->pitch_set ? state->pitch + alpha * (pitch - state->pitch) : pitch;
        state->pitch_set = state->pitch_now = true;
    }
}

/* Band position from both cameras. Returns false if calibrated and the pixels
   give no position in front of both cameras. */
static bool locate(track_state_t *state, track_cam_point_t a, track_cam_point_t b)
{
    if (!state->cal.valid) {
        state->hand = track_locate(a, b);
        return true;
    }
    const float pixel[2][2] = { { a.x, a.y }, { b.x, b.y } };
    float p[3];
    if (!track_triangulate(&state->cal, pixel, p, &state->mismatch_px)) { return false; }
    state->hand = (track_hand_t){ p[0], p[1], p[2], 0.0f };
    return true;
}

/* Calibrated, one camera seeing the band: the point on its line of sight nearest
   to the last position both cameras gave (track_on_sphere at distance 0), if
   that was at most TRACK_ONE_CAM_MS ago. */
static bool locate_one(track_state_t *state, track_cam_point_t a, track_cam_point_t b)
{
    if (TRACK_ONE_CAM_MS == 0U || !state->cal.valid || !state->both_set || a.seen == b.seen ||
        state->since_both * TRACK_PERIOD_MS > TRACK_ONE_CAM_MS) {
        return false;
    }
    const int cam = a.seen ? 0 : 1;
    const track_cam_point_t one = a.seen ? a : b;
    const float pixel[2] = { one.x, one.y };
    float p[3];
    if (!track_on_sphere(state->cal.cam[cam], pixel, state->both_xyz, 0.0f, p)) { return false; }
    state->hand = (track_hand_t){ p[0], p[1], p[2], 0.0f };
    state->one_cam = cam;
    return true;
}

/* Calibrated: the band's arm position. Not calibrated: movement from the origin,
   scaled. Then limited to the arm's range and smoothed. Limiting first keeps the
   smoothed target inside the range too. */
static void follow(track_state_t *state)
{
    const float alpha = (float)(TRACK_EMA_ALPHA);
    float x = state->hand.x, y = state->hand.y, z = state->hand.z;
    if (!state->cal.valid) {
        x = TRACK_HOME_X_MM + (float)(TRACK_SCALE_X) * (state->hand.x - state->origin.x);
        y = TRACK_HOME_Y_MM + (float)(TRACK_SCALE_Y) * (state->hand.y - state->origin.y);
        z = TRACK_HOME_Z_MM + (float)(TRACK_SCALE_Z) * (state->hand.z - state->origin.z);
    }
    x = limit(x, TRACK_X_MIN_MM, TRACK_X_MAX_MM);
    y = limit(y, TRACK_Y_MIN_MM, TRACK_Y_MAX_MM);
    z = limit(z, TRACK_Z_MIN_MM, TRACK_Z_MAX_MM);
    if (!state->target_set) {
        state->x = x;
        state->y = y;
        state->z = z;
        state->target_set = true;
        return;
    }
    state->x += alpha * (x - state->x);
    state->y += alpha * (y - state->y);
    state->z += alpha * (z - state->z);
}

track_event_t track_update(track_state_t *state, track_cam_point_t a, track_cam_point_t b,
                           track_position_t *position)
{
    track_event_t event = TRACK_EVENT_NONE;
    bool valid = false;

    state->located = a.seen && b.seen;
    state->disagree = false;
    state->z_gap_change = 0.0f;
    state->mismatch_px = 0.0f;
    state->roll_now = state->pitch_now = false;
    state->one_cam = -1;
    memset(&state->raw, 0, sizeof(state->raw));
    if (state->located) { state->located = locate(state, a, b); }
    if (TRACK_ORIENT && state->located && state->cal.valid) { measure_orientation(state); }

    /* Following: the last position both cameras gave, for when one loses the band. */
    bool one_cam = false;
    if (state->mode != TRACK_FOLLOWING) {
        state->both_set = false;
    } else if (state->located && state->cal.valid) {
        state->both_xyz[0] = state->hand.x;
        state->both_xyz[1] = state->hand.y;
        state->both_xyz[2] = state->hand.z;
        state->both_set = true;
        state->since_both = 0;
    } else if (state->both_set) {
        if (state->since_both <= TRACK_ONE_CAM_MS / TRACK_PERIOD_MS) { state->since_both++; }
        one_cam = locate_one(state, a, b);
    }

    bool orientation = false;   /* roll and pitch go in the packet */
    if (state->mode == TRACK_CAPTURING) {
        event = capture_origin(state, a.fresh && b.fresh);
        valid = event == TRACK_EVENT_ORIGIN_SET;
    } else if (state->mode == TRACK_CALIBRATING && state->cal_orient) {
        event = calibrate_orientation(state, a.fresh && b.fresh);
        valid = orientation = true;
    } else if (state->mode == TRACK_CALIBRATING) {
        /* The hand stays level and palm down while the positions are matched. */
        state->roll = state->pitch = 0.0f;
        orientation = TRACK_ORIENT;
        event = calibrate(state, a, b);
        valid = true;   /* the arm goes to the point whether the band is seen or not */
    } else if (state->mode == TRACK_FOLLOWING && (state->located || one_cam)) {
        if (!state->cal.valid) {
            const float max_change = (float)(TRACK_MAX_Z_GAP_MM);
            state->z_gap_change = fabsf(state->hand.z_gap - state->origin.z_gap);
            state->disagree = max_change > 0.0f && state->z_gap_change > max_change;
        }
        valid = !state->disagree;
        if (valid && (a.fresh || b.fresh)) {
            follow(state);
            if (TRACK_ORIENT && state->cal.valid && state->located) { follow_orientation(state); }
        }
        valid = valid && state->target_set;
    }

    const bool roll = valid && (orientation || state->roll_now);
    const bool pitch = valid && (orientation || state->pitch_now);
    position->flags = (uint8_t)((valid ? TRACK_POS_VALID : 0U) |
                                (a.seen ? TRACK_POS_CAM_A : 0U) |
                                (b.seen ? TRACK_POS_CAM_B : 0U) |
                                (roll ? TRACK_POS_ROLL : 0U) |
                                (pitch ? TRACK_POS_PITCH : 0U));
    position->x_mm = (int16_t)lroundf(state->x);
    position->y_mm = (int16_t)lroundf(state->y);
    position->z_mm = (int16_t)lroundf(state->z);
    position->roll_ddeg = roll ? (int16_t)lroundf(state->roll * 10.0f) : 0;
    position->pitch_ddeg = pitch ? (int16_t)lroundf(state->pitch * 10.0f) : 0;
    return event;
}
