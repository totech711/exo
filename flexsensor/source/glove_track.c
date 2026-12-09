#if defined(APP_GLOVE)

#include "glove_track.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifdef FLEX_CALIBRATION_FILE
/* The calibration to start with: "glove/<name>" from calibration/glove/, chosen in
   flexsensor/Makefile. It holds a #define FLEX_CALIBRATION line. */
#include FLEX_CALIBRATION_FILE
#endif

float glove_cal_closure(unsigned point)
{
    unsigned step = point < (unsigned)FLEX_CAL_LEVELS ? point : FLEX_CAL_POINTS - 1U - point;
    return (float)step / (float)(FLEX_CAL_LEVELS - 1);
}

const char *glove_cal_direction(unsigned point)
{
    return point < (unsigned)FLEX_CAL_LEVELS ? "closing" : "opening";
}

uint8_t glove_calibrated(const glove_state_t *state)
{
    uint8_t bits = 0;
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        if (state->model[f].valid) { bits |= (uint8_t)(1U << f); }
    }
    return bits;
}

/* One finger of a calibration line: valid (1 or 0), a, b, d, mid, half. A curve
   with no range is not used. */
static flex_model_t saved_model(const float v[6])
{
    return (flex_model_t){ v[0] != 0.0f && v[5] > 0.0f, v[1], v[2], v[3], v[4], v[5] };
}

void glove_init(glove_state_t *state)
{
    memset(state, 0, sizeof(*state));
    state->mode = GLOVE_WAITING;
#ifdef FLEX_CALIBRATION
    static const float saved[GLOVE_FINGERS][6] = FLEX_CALIBRATION;
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) { state->model[f] = saved_model(saved[f]); }
#endif
}

static const char *skip_spaces(const char *at)
{
    while (*at == ' ' || *at == '\t') { at++; }
    return at;
}

/* Expects c after any spaces; returns the text after it, or NULL. */
static const char *expect(const char *at, char c)
{
    at = skip_spaces(at);
    return *at == c ? at + 1 : NULL;
}

bool glove_parse_calibration(const char *line, flex_model_t model[GLOVE_FINGERS])
{
    const size_t start = strlen(GLOVE_CAL_LINE);
    if (strncmp(line, GLOVE_CAL_LINE, start) != 0) { return false; }
    float v[GLOVE_FINGERS][6];
    const char *at = expect(line + start, '{');
    for (unsigned f = 0; f < GLOVE_FINGERS && at != NULL; f++) {
        at = expect(at, '{');
        for (unsigned i = 0; i < 6U && at != NULL; i++) {
            char *end;
            v[f][i] = strtof(at, &end);
            at = end != at && isfinite(v[f][i]) ? expect(end, i < 5U ? ',' : '}') : NULL;
        }
        if (at != NULL && f + 1U < GLOVE_FINGERS) { at = expect(at, ','); }
        if (at != NULL && v[f][0] != 0.0f && v[f][0] != 1.0f) { at = NULL; }
    }
    if (at != NULL) { at = expect(at, '}'); }
    if (at == NULL || *skip_spaces(at) != '\0') { return false; }
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) { model[f] = saved_model(v[f]); }
    return true;
}

void glove_set_calibration(glove_state_t *state, const flex_model_t model[GLOVE_FINGERS])
{
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) { state->model[f] = model[f]; }
    glove_stop(state);
}

bool glove_follow(glove_state_t *state)
{
    if (glove_calibrated(state) == 0U) { return false; }
    state->mode = GLOVE_FOLLOWING;
    state->target_set = false;
    return true;
}

void glove_stop(glove_state_t *state)
{
    state->mode = GLOVE_WAITING;
    state->capturing = false;
    state->redo = false;
}

void glove_forget_calibration(glove_state_t *state)
{
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) { state->model[f].valid = false; }
    glove_stop(state);
}

void glove_start_calibration(glove_state_t *state, uint8_t fingers)
{
    fingers &= FINGER_ALL_VALID;
    state->cal_fingers = fingers != 0U ? fingers : FINGER_ALL_VALID;
    memset(state->wire_off, 0, sizeof(state->wire_off));
    state->mode = GLOVE_CALIBRATING;
    state->point = 0;
    state->capturing = false;
    state->redo = false;
    state->has_fitted = false;
}

void glove_capture_point(glove_state_t *state)
{
    if (state->mode != GLOVE_CALIBRATING) { return; }
    state->capturing = true;
    state->samples = 0;
    state->polls = 0;
}

bool glove_previous_point(glove_state_t *state)
{
    if (state->mode != GLOVE_CALIBRATING || state->redo || state->point == 0U) { return false; }
    state->point--;
    state->capturing = false;
    return true;
}

static void install_fit(glove_state_t *state)
{
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) { state->model[f] = state->fitted[f]; }
    glove_stop(state);
}

bool glove_accept_calibration(glove_state_t *state)
{
    if (state->mode != GLOVE_CALIBRATING || !state->redo || !state->has_fitted) { return false; }
    install_fit(state);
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

/* Fits finger f to all points except skip (FLEX_CAL_POINTS for none). Returns
   the RMS error over the points used, or a negative value if no curve fits well
   enough. */
static float fit_finger(const glove_state_t *state, unsigned f, unsigned skip, flex_model_t *model)
{
    float reading[FLEX_CAL_POINTS], closure[FLEX_CAL_POINTS];
    unsigned n = 0;
    for (unsigned p = 0; p < FLEX_CAL_POINTS; p++) {
        if (p == skip) { continue; }
        reading[n] = state->reading[p][f];
        closure[n++] = glove_cal_closure(p);
    }
    if (!flex_fit(reading, closure, n, model)) { return -1.0f; }
    float sum = 0.0f;
    for (unsigned i = 0; i < n; i++) {
        float e = flex_curve(model, reading[i]) - closure[i];
        sum += e * e;
    }
    float rms = sqrtf(sum / (float)n);
    if (rms > FLEX_CAL_MAX_RMS) {
        model->valid = false;
        return -1.0f;
    }
    return rms;
}

/* The sensor read nothing: finger f keeps the curve in use, if any. */
static void keep_previous(glove_state_t *state, unsigned f)
{
    if (!state->model[f].valid) { return; }
    state->fitted[f] = state->model[f];
    state->kept[f] = true;
}

/* Fits every finger with a working sensor. A point that does not fit is redone
   first. */
static glove_event_t finish_calibration(glove_state_t *state)
{
    const unsigned last = FLEX_CAL_POINTS - 1U, closed = (unsigned)FLEX_CAL_LEVELS - 1U;
    unsigned redo = FLEX_CAL_POINTS, redo_finger = 0;
    bool any = false;

    for (unsigned p = 0; p < FLEX_CAL_POINTS; p++) { state->error[p] = 0.0f; }
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        state->kept[f] = false;
        state->rms[f] = state->worst[f] = 0.0f;
        if (!(state->cal_fingers & (1U << f))) {
            state->fit[f] = GLOVE_FIT_SKIPPED;
            state->fitted[f] = state->model[f];
            continue;
        }
        float open = 0.5f * (state->reading[0][f] + state->reading[last][f]);
        float shut = 0.5f * (state->reading[closed][f] + state->reading[closed + 1U][f]);
        state->span[f] = shut - open;
        state->fitted[f].valid = false;
        bool wire_off = false;
        for (unsigned p = 0; p < FLEX_CAL_POINTS; p++) {
            if (state->wire_off[p] & (1U << f)) { wire_off = true; }
        }
        if (wire_off) {
            /* Some readings are not the sensor's: no new curve, however they fit. */
            state->fit[f] = GLOVE_FIT_WIRE_OFF;
            keep_previous(state, f);
            continue;
        }
        if (fabsf(state->span[f]) < (float)FLEX_MIN_SPAN) {
            state->fit[f] = GLOVE_FIT_NO_SENSOR;
            keep_previous(state, f);
            continue;
        }
        if (fit_finger(state, f, FLEX_CAL_POINTS, &state->fitted[f]) < 0.0f) {
            /* No curve fits well: find the point whose removal fits best. */
            state->fit[f] = GLOVE_FIT_FAILED;
            float best = -1.0f;
            for (unsigned p = 0; p < FLEX_CAL_POINTS; p++) {
                flex_model_t model;
                float sum = fit_finger(state, f, p, &model);
                if (sum >= 0.0f && (best < 0.0f || sum < best)) {
                    best = sum;
                    if (redo == FLEX_CAL_POINTS || redo_finger == f) {
                        redo = p;
                        redo_finger = f;
                    }
                }
            }
            continue;
        }
        state->fit[f] = GLOVE_FIT_OK;
        any = true;
        float sum = 0.0f;
        for (unsigned p = 0; p < FLEX_CAL_POINTS; p++) {
            float e = fabsf(flex_curve(&state->fitted[f], state->reading[p][f]) - glove_cal_closure(p));
            sum += e * e;
            state->worst[f] = fmaxf(state->worst[f], e);
            if (e > state->error[p]) { state->error[p] = e; }
        }
        state->rms[f] = sqrtf(sum / (float)FLEX_CAL_POINTS);
    }
    state->has_fitted = any;

    if (redo == FLEX_CAL_POINTS && any) {
        float sorted[FLEX_CAL_POINTS], spread;
        unsigned worst = 0;
        for (unsigned p = 0; p < FLEX_CAL_POINTS; p++) {
            sorted[p] = state->error[p];
            if (state->error[p] > state->error[worst]) { worst = p; }
        }
        float middle = middle_average(sorted, FLEX_CAL_POINTS, (FLEX_CAL_POINTS - 1U) / 2U, &spread);
        if (state->error[worst] > FLEX_CAL_BAD && state->error[worst] > 3.0f * middle) {
            redo = worst;
            for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
                if (state->fit[f] != GLOVE_FIT_OK) { continue; }
                float e = fabsf(flex_curve(&state->fitted[f], state->reading[worst][f]) - glove_cal_closure(worst));
                if (e >= state->error[worst]) { redo_finger = f; }
            }
        }
    }
    if (redo < FLEX_CAL_POINTS) {
        state->point = redo;
        state->bad_finger = redo_finger;
        state->redo = true;
        return GLOVE_EVENT_REDO;
    }
    if (!any) {
        /* Nothing changes: every previous curve stays. */
        for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
            state->kept[f] = (state->cal_fingers & (1U << f)) && state->model[f].valid;
        }
        glove_stop(state);
        return GLOVE_EVENT_FAILED;
    }
    install_fit(state);
    return GLOVE_EVENT_DONE;
}

static glove_event_t calibrate(glove_state_t *state, const float reading[GLOVE_FINGERS], bool fresh,
                               uint8_t wire_off)
{
    if (!state->capturing) { return GLOVE_EVENT_NONE; }

    if (fresh) {
        for (unsigned f = 0; f < GLOVE_FINGERS; f++) { state->samples_read[state->samples][f] = reading[f]; }
        state->samples_off[state->samples] = wire_off;
        state->samples++;
    }
    if (state->samples < FLEX_CAL_SAMPLES) {
        if (++state->polls < FLEX_CAL_MAX_POLLS) { return GLOVE_EVENT_NONE; }
        state->capturing = false;
        return GLOVE_EVENT_NOT_READ;
    }
    state->capturing = false;

    state->spread = 0.0f;
    state->spread_finger = 0;
    state->wire_off[state->point] = 0;
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        /* Leave out the samples during which the sensor's lead was off. */
        float values[FLEX_CAL_SAMPLES], spread;
        unsigned n = 0;
        for (unsigned i = 0; i < FLEX_CAL_SAMPLES; i++) {
            if (!(state->samples_off[i] & (1U << f))) { values[n++] = state->samples_read[i][f]; }
        }
        const bool unusable = 2U * n < FLEX_CAL_SAMPLES;
        if (unusable) {
            n = 0;
            for (unsigned i = 0; i < FLEX_CAL_SAMPLES; i++) { values[n++] = state->samples_read[i][f]; }
        }
        state->reading[state->point][f] = middle_average(values, n, n / 4U, &spread);
        if (!(state->cal_fingers & (1U << f))) { continue; }
        if (unusable) {
            state->wire_off[state->point] |= (uint8_t)(1U << f);
            continue;
        }
        if (spread > state->spread) {
            state->spread = spread;
            state->spread_finger = f;
        }
    }

    if (!state->redo && ++state->point < FLEX_CAL_POINTS) { return GLOVE_EVENT_POINT_SAVED; }
    state->redo = false;
    return finish_calibration(state);
}

/* Calibrated fingers follow their sensors: the curve, then smoothing. */
static void follow(glove_state_t *state, const float reading[GLOVE_FINGERS], bool fresh, uint8_t wire_off)
{
    if (!fresh) { return; }
    const float alpha = (float)(FLEX_EMA_ALPHA);
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        if (!state->model[f].valid || (wire_off & (1U << f))) { continue; }
        float closure = flex_closure(&state->model[f], reading[f]);
        state->closure[f] = state->target_set ? state->closure[f] + alpha * (closure - state->closure[f]) : closure;
    }
    state->target_set = true;
}

glove_event_t glove_update(glove_state_t *state, const float reading[GLOVE_FINGERS], bool fresh,
                           uint8_t wire_off, finger_packet_t *packet)
{
    glove_event_t event = GLOVE_EVENT_NONE;
    uint8_t valid = 0;

    if (state->mode == GLOVE_CALIBRATING) {
        /* The pose for this packet is the point the hand was at before any change.
           Only the fingers being calibrated move; the hand holds the others. */
        float closure = glove_cal_closure(state->point);
        for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
            if (state->cal_fingers & (1U << f)) { state->closure[f] = closure; }
        }
        valid = state->cal_fingers;
        event = calibrate(state, reading, fresh, wire_off);
    } else if (state->mode == GLOVE_FOLLOWING) {
        follow(state, reading, fresh, wire_off);
        /* A sensor with a wire off reads nonsense: the hand holds that finger. */
        if (state->target_set && fresh) { valid = glove_calibrated(state) & (uint8_t)~wire_off; }
    }

    state->sent_valid = valid;
    packet->valid = valid;
    for (unsigned f = 0; f < GLOVE_FINGERS; f++) {
        packet->closure[f] = (uint16_t)lroundf(state->closure[f] * (float)FINGER_CLOSED);
    }
    return event;
}

#endif
