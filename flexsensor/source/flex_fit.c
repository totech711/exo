#if defined(APP_GLOVE)

#include "flex_fit.h"
#include <math.h>

/* Solves the 3 x 3 system a * x = b (row by row), leaving x in b. */
static bool solve3(double a[9], double b[3])
{
    double largest = 0.0;
    for (unsigned i = 0; i < 9U; i++) { largest = fmax(largest, fabs(a[i])); }
    for (unsigned col = 0; col < 3U; col++) {
        unsigned pivot = col;
        for (unsigned r = col + 1U; r < 3U; r++) {
            if (fabs(a[r * 3U + col]) > fabs(a[pivot * 3U + col])) { pivot = r; }
        }
        if (!(fabs(a[pivot * 3U + col]) > 1e-9 * largest)) { return false; }
        for (unsigned c = 0; c < 3U; c++) {
            double t = a[col * 3U + c];
            a[col * 3U + c] = a[pivot * 3U + c];
            a[pivot * 3U + c] = t;
        }
        double t = b[col];
        b[col] = b[pivot];
        b[pivot] = t;
        for (unsigned r = col + 1U; r < 3U; r++) {
            double f = a[r * 3U + col] / a[col * 3U + col];
            for (unsigned c = col; c < 3U; c++) { a[r * 3U + c] -= f * a[col * 3U + c]; }
            b[r] -= f * b[col];
        }
    }
    for (unsigned col = 3U; col-- > 0U;) {
        double sum = b[col];
        for (unsigned c = col + 1U; c < 3U; c++) { sum -= a[col * 3U + c] * b[c]; }
        b[col] = sum / a[col * 3U + col];
    }
    return true;
}

bool flex_fit(const float reading[], const float closure[], unsigned count, flex_model_t *model)
{
    model->valid = false;
    if (count < 3U) { return false; }

    float low = reading[0], high = reading[0];
    for (unsigned i = 1; i < count; i++) {
        low = fminf(low, reading[i]);
        high = fmaxf(high, reading[i]);
    }
    const double mid = 0.5 * ((double)low + high), half = 0.5 * ((double)high - low);
    if (!(half >= 0.5)) { return false; }

    /* closure * (1 + d u) = a + b u, so closure = a + b u - d (u * closure):
       linear in a, b and d. */
    double ata[9] = { 0 }, atb[3] = { 0 };
    for (unsigned i = 0; i < count; i++) {
        double u = (reading[i] - mid) / half, c = closure[i];
        const double row[3] = { 1.0, u, -u * c };
        for (unsigned r = 0; r < 3U; r++) {
            atb[r] += row[r] * c;
            for (unsigned k = 0; k < 3U; k++) { ata[r * 3U + k] += row[r] * row[k]; }
        }
    }
    if (!solve3(ata, atb)) { return false; }
    if (!(fabs(atb[2]) * FLEX_POLE_U < 1.0)) { return false; }

    model->a = (float)atb[0];
    model->b = (float)atb[1];
    model->d = (float)atb[2];
    model->mid = (float)mid;
    model->half = (float)half;
    model->valid = true;
    return true;
}

float flex_curve(const flex_model_t *model, float reading)
{
    float low = -FLEX_USE_U, high = FLEX_USE_U;
    if (model->d != 0.0f) {
        /* Stop halfway between the calibrated readings and the pole. */
        float pole = -1.0f / model->d, edge = 0.5f * (1.0f + fabsf(pole));
        if (pole < 0.0f) { low = fmaxf(low, -edge); } else { high = fminf(high, edge); }
    }
    float u = (reading - model->mid) / model->half;
    u = fminf(fmaxf(u, low), high);
    return (model->a + model->b * u) / (1.0f + model->d * u);
}

float flex_closure(const flex_model_t *model, float reading)
{
    return fminf(fmaxf(flex_curve(model, reading), 0.0f), 1.0f);
}

#endif
