#include "hand_track.h"
#include <math.h>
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

static bool usable(const pixy_block_t *b)
{
    return b->sig >= 1U && b->sig <= TRACK_NUM_SIGS && (TRACK_SIGMAP & PIXY_SIG(b->sig)) != 0U &&
           b->w >= TRACK_MIN_SIZE_PX && b->h >= TRACK_MIN_SIZE_PX && !at_edge(b);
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

void track_init(track_state_t *state)
{
    memset(state, 0, sizeof(*state));
    state->mode = TRACK_WAITING;
    state->x = TRACK_HOME_X_MM;
    state->y = TRACK_HOME_Y_MM;
    state->z = TRACK_HOME_Z_MM;
#ifdef TRACK_CALIBRATION
    static const float saved[2][12] = TRACK_CALIBRATION;
    memcpy(state->cal.cam, saved, sizeof(saved));
    state->cal.valid = true;
#endif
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
    return true;
}

void track_stop(track_state_t *state)
{
    state->mode = TRACK_WAITING;
    state->cal_capturing = false;
    state->cal_redo = false;
}

void track_forget_calibration(track_state_t *state)
{
    state->cal.valid = false;
    track_stop(state);
}

void track_start_calibration(track_state_t *state)
{
    state->mode = TRACK_CALIBRATING;
    state->cal_point = 0;
    state->cal_capturing = false;
    state->cal_redo = false;
    state->fitted.valid = false;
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
    if (state->mode != TRACK_CALIBRATING || state->cal_redo || state->cal_point == 0U) { return false; }
    state->cal_point--;
    state->cal_capturing = false;
    return true;
}

bool track_accept_calibration(track_state_t *state)
{
    if (state->mode != TRACK_CALIBRATING || !state->cal_redo || !state->fitted.valid) { return false; }
    state->cal = state->fitted;
    track_stop(state);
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
    track_stop(state);
    if (!fitted) { return TRACK_EVENT_CAL_FAILED; }
    state->cal = state->fitted;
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
    if (state->located) { state->located = locate(state, a, b); }

    if (state->mode == TRACK_CAPTURING) {
        event = capture_origin(state, a.fresh && b.fresh);
        valid = event == TRACK_EVENT_ORIGIN_SET;
    } else if (state->mode == TRACK_CALIBRATING) {
        event = calibrate(state, a, b);
        valid = true;   /* the arm goes to the point whether the band is seen or not */
    } else if (state->mode == TRACK_FOLLOWING && state->located) {
        if (!state->cal.valid) {
            const float max_change = (float)(TRACK_MAX_Z_GAP_MM);
            state->z_gap_change = fabsf(state->hand.z_gap - state->origin.z_gap);
            state->disagree = max_change > 0.0f && state->z_gap_change > max_change;
        }
        valid = !state->disagree;
        if (valid && (a.fresh || b.fresh)) { follow(state); }
        valid = valid && state->target_set;
    }

    position->flags = (uint8_t)((valid ? TRACK_POS_VALID : 0U) |
                                (a.seen ? TRACK_POS_CAM_A : 0U) |
                                (b.seen ? TRACK_POS_CAM_B : 0U));
    position->x_mm = (int16_t)lroundf(state->x);
    position->y_mm = (int16_t)lroundf(state->y);
    position->z_mm = (int16_t)lroundf(state->z);
    return event;
}
