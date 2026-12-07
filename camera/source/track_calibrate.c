#include "track_calibrate.h"
#include <math.h>

/* Solves a * x = b for n unknowns (a is n x n, row by row), leaving x in b. Both
   are overwritten. Returns false if a is singular or nearly so. Uses double: the
   fit runs once, and the 3 x 3 solve is cheap even without a double FPU. */
static bool solve(double *a, double *b, unsigned n)
{
    double largest = 0.0;
    for (unsigned i = 0; i < n * n; i++) { largest = fmax(largest, fabs(a[i])); }

    for (unsigned col = 0; col < n; col++) {
        unsigned pivot = col;
        for (unsigned r = col + 1U; r < n; r++) {
            if (fabs(a[r * n + col]) > fabs(a[pivot * n + col])) { pivot = r; }
        }
        if (!(fabs(a[pivot * n + col]) > 1e-10 * largest)) { return false; }
        if (pivot != col) {
            for (unsigned c = 0; c < n; c++) {
                double t = a[col * n + c];
                a[col * n + c] = a[pivot * n + c];
                a[pivot * n + c] = t;
            }
            double t = b[col];
            b[col] = b[pivot];
            b[pivot] = t;
        }
        for (unsigned r = col + 1U; r < n; r++) {
            double f = a[r * n + col] / a[col * n + col];
            for (unsigned c = col; c < n; c++) { a[r * n + c] -= f * a[col * n + c]; }
            b[r] -= f * b[col];
        }
    }
    for (unsigned col = n; col-- > 0U;) {
        double sum = b[col];
        for (unsigned c = col + 1U; c < n; c++) { sum -= a[col * n + c] * b[c]; }
        b[col] = sum / a[col * n + col];
    }
    return true;
}

static double depth(const float m[12], const double p[3])
{
    return m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11];
}

bool track_fit_camera(const float point[][3], const float pixel[][2], unsigned count,
                      float matrix[12])
{
    if (count < TRACK_CAL_MIN_POINTS) { return false; }

    /* Center the points and pixels and scale them to about 1 first, so the
       equations are well conditioned (Hartley normalization). */
    double mean[3] = { 0 }, mean_px[2] = { 0 }, size = 0.0, size_px = 0.0;
    for (unsigned i = 0; i < count; i++) {
        for (unsigned k = 0; k < 3U; k++) { mean[k] += point[i][k] / (double)count; }
        for (unsigned k = 0; k < 2U; k++) { mean_px[k] += pixel[i][k] / (double)count; }
    }
    for (unsigned i = 0; i < count; i++) {
        double dx = point[i][0] - mean[0], dy = point[i][1] - mean[1], dz = point[i][2] - mean[2];
        double du = pixel[i][0] - mean_px[0], dv = pixel[i][1] - mean_px[1];
        size += sqrt(dx * dx + dy * dy + dz * dz) / (double)count;
        size_px += sqrt(du * du + dv * dv) / (double)count;
    }
    if (!(size > 0.0) || !(size_px > 0.0)) { return false; }
    const double s = sqrt(3.0) / size, s_px = sqrt(2.0) / size_px;

    /* With the last entry fixed at 1, each point gives two linear equations in
       the other 11. Least squares through the normal equations. The last entry
       is the centered points' distance from the camera, so it is never 0. */
    double ata[11 * 11] = { 0 }, atb[11] = { 0 };
    for (unsigned i = 0; i < count; i++) {
        double x = (point[i][0] - mean[0]) * s, y = (point[i][1] - mean[1]) * s;
        double z = (point[i][2] - mean[2]) * s;
        double u = (pixel[i][0] - mean_px[0]) * s_px, v = (pixel[i][1] - mean_px[1]) * s_px;
        const double row[2][11] = {
            { x, y, z, 1.0, 0.0, 0.0, 0.0, 0.0, -u * x, -u * y, -u * z },
            { 0.0, 0.0, 0.0, 0.0, x, y, z, 1.0, -v * x, -v * y, -v * z },
        };
        const double rhs[2] = { u, v };
        for (unsigned k = 0; k < 2U; k++) {
            for (unsigned r = 0; r < 11U; r++) {
                atb[r] += row[k][r] * rhs[k];
                for (unsigned c = 0; c < 11U; c++) { ata[r * 11U + c] += row[k][r] * row[k][c]; }
            }
        }
    }
    if (!solve(ata, atb, 11U)) { return false; }

    /* Undo the normalization: M = (pixel scaling)^-1 * N * (point scaling). */
    double n[12], m[12];
    for (unsigned i = 0; i < 11U; i++) { n[i] = atb[i]; }
    n[11] = 1.0;
    for (unsigned r = 0; r < 3U; r++) {
        const double *nr = &n[r * 4U];
        m[r * 4U + 0U] = nr[0] * s;
        m[r * 4U + 1U] = nr[1] * s;
        m[r * 4U + 2U] = nr[2] * s;
        m[r * 4U + 3U] = nr[3] - s * (nr[0] * mean[0] + nr[1] * mean[1] + nr[2] * mean[2]);
    }
    for (unsigned c = 0; c < 4U; c++) {
        m[c] = m[c] / s_px + mean_px[0] * m[8U + c];
        m[4U + c] = m[4U + c] / s_px + mean_px[1] * m[8U + c];
    }

    /* Scale so r3 . X is the distance in front of the camera. */
    double norm = sqrt(m[8] * m[8] + m[9] * m[9] + m[10] * m[10]);
    if (!(norm > 0.0)) { return false; }
    double ahead = m[8] * mean[0] + m[9] * mean[1] + m[10] * mean[2] + m[11];
    double k = (ahead < 0.0 ? -1.0 : 1.0) / norm;
    for (unsigned i = 0; i < 12U; i++) { matrix[i] = (float)(m[i] * k); }

    for (unsigned i = 0; i < count; i++) {
        const double p[3] = { point[i][0], point[i][1], point[i][2] };
        if (!(depth(matrix, p) > 0.0)) { return false; }
    }
    return true;
}

bool track_project(const float m[12], const float point[3], float pixel[2])
{
    float w = m[8] * point[0] + m[9] * point[1] + m[10] * point[2] + m[11];
    if (!(w > 0.0f)) { return false; }
    pixel[0] = (m[0] * point[0] + m[1] * point[1] + m[2] * point[2] + m[3]) / w;
    pixel[1] = (m[4] * point[0] + m[5] * point[1] + m[6] * point[2] + m[7]) / w;
    return true;
}

bool track_on_sphere(const float m[12], const float pixel[2], const float center[3], float distance,
                     float point[3])
{
    /* The line of sight is where both (x * r3 - r1) . X = 0 and (y * r3 - r2) . X = 0.
       Its point nearest to center is center + alpha a + beta b, with a and b the
       planes' normals; it runs along a x b. */
    double a[4], b[4];
    for (unsigned j = 0; j < 4U; j++) {
        a[j] = (double)pixel[0] * m[8U + j] - m[j];
        b[j] = (double)pixel[1] * m[8U + j] - m[4U + j];
    }
    const double c[3] = { center[0], center[1], center[2] };
    double ata[4] = { a[0] * a[0] + a[1] * a[1] + a[2] * a[2], 0.0, 0.0, b[0] * b[0] + b[1] * b[1] + b[2] * b[2] };
    ata[1] = ata[2] = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    double rhs[2] = { -(a[0] * c[0] + a[1] * c[1] + a[2] * c[2] + a[3]),
                      -(b[0] * c[0] + b[1] * c[1] + b[2] * c[2] + b[3]) };
    if (!solve(ata, rhs, 2U)) { return false; }
    double nearest[3], along[3] = { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
    double length = sqrt(along[0] * along[0] + along[1] * along[1] + along[2] * along[2]), off = 0.0;
    if (!(length > 0.0)) { return false; }
    for (unsigned i = 0; i < 3U; i++) {
        nearest[i] = c[i] + rhs[0] * a[i] + rhs[1] * b[i];
        along[i] /= length;
        off += (nearest[i] - c[i]) * (nearest[i] - c[i]);
    }

    /* Along the line by the rest of the distance, toward the camera. */
    double step = (double)distance * distance - off;
    step = step > 0.0 ? sqrt(step) : 0.0;
    double toward[3], away[3];
    for (unsigned i = 0; i < 3U; i++) {
        toward[i] = nearest[i] + step * along[i];
        away[i] = nearest[i] - step * along[i];
    }
    const double *best = depth(m, toward) < depth(m, away) ? toward : away;
    if (!(depth(m, best) > 0.0)) { return false; }
    for (unsigned i = 0; i < 3U; i++) { point[i] = (float)best[i]; }
    return true;
}

bool track_triangulate(const track_calibration_t *cal, const float pixel[2][2],
                       float point[3], float *mismatch_px)
{
    /* Each camera's pixel x gives (x * r3 - r1) . X = 0, and pixel y the same with
       r2. That is 4 equations for 3 unknowns, solved by least squares. Each
       equation's error is the pixel error times the distance from the camera, so
       a second pass divides by that distance: it then finds the place nearest in
       pixels. */
    double weight[2] = { 1.0, 1.0 }, x[3] = { 0 };
    for (unsigned pass = 0; pass < 2U; pass++) {
        double ata[9] = { 0 }, atb[3] = { 0 };
        for (unsigned c = 0; c < 2U; c++) {
            const float *m = cal->cam[c];
            for (unsigned k = 0; k < 2U; k++) {
                double row[4];
                for (unsigned j = 0; j < 4U; j++) {
                    row[j] = ((double)pixel[c][k] * m[8U + j] - m[4U * k + j]) * weight[c];
                }
                for (unsigned r = 0; r < 3U; r++) {
                    atb[r] -= row[r] * row[3];
                    for (unsigned j = 0; j < 3U; j++) { ata[r * 3U + j] += row[r] * row[j]; }
                }
            }
        }
        if (!solve(ata, atb, 3U)) { return false; }
        for (unsigned r = 0; r < 3U; r++) { x[r] = atb[r]; }
        for (unsigned c = 0; c < 2U; c++) {
            double ahead = depth(cal->cam[c], x);
            if (!(ahead > 0.0)) { return false; }
            weight[c] = 1.0 / ahead;
        }
    }

    for (unsigned r = 0; r < 3U; r++) { point[r] = (float)x[r]; }
    if (mismatch_px != 0) {
        float sum = 0.0f;
        for (unsigned c = 0; c < 2U; c++) {
            float seen[2];
            (void)track_project(cal->cam[c], point, seen);
            float du = seen[0] - pixel[c][0], dv = seen[1] - pixel[c][1];
            sum += du * du + dv * dv;
        }
        *mismatch_px = sqrtf(sum);
    }
    return true;
}

bool track_fit(const float point[][3], const float pixel_a[][2], const float pixel_b[][2],
               unsigned count, track_calibration_t *cal, float error_mm[])
{
    cal->valid = track_fit_camera(point, pixel_a, count, cal->cam[0]) &&
                 track_fit_camera(point, pixel_b, count, cal->cam[1]);
    if (!cal->valid) { return false; }

    for (unsigned i = 0; i < count; i++) {
        const float pixel[2][2] = { { pixel_a[i][0], pixel_a[i][1] }, { pixel_b[i][0], pixel_b[i][1] } };
        float found[3];
        error_mm[i] = 1e6f;
        if (track_triangulate(cal, pixel, found, 0)) {
            float dx = found[0] - point[i][0], dy = found[1] - point[i][1], dz = found[2] - point[i][2];
            error_mm[i] = sqrtf(dx * dx + dy * dy + dz * dz);
        }
    }
    return true;
}

unsigned track_find_bad_point(const float point[][3], const float pixel_a[][2],
                              const float pixel_b[][2], unsigned count, bool fitted,
                              const float error_mm[], float bad_mm)
{
    if (count > TRACK_CAL_MAX_POINTS) { return count; }

    if (fitted) {
        float sorted[TRACK_CAL_MAX_POINTS];
        unsigned worst = 0;
        for (unsigned i = 0; i < count; i++) {
            float e = error_mm[i];
            unsigned j = i;
            for (; j > 0U && sorted[j - 1U] > e; j--) { sorted[j] = sorted[j - 1U]; }
            sorted[j] = e;
            if (e > error_mm[worst]) { worst = i; }
        }
        float middle = sorted[count / 2U];
        return error_mm[worst] > bad_mm && error_mm[worst] > 3.0f * middle ? worst : count;
    }

    /* No fit: try leaving out each point in turn. Static: about 1 KB. */
    static float point2[TRACK_CAL_MAX_POINTS][3], a2[TRACK_CAL_MAX_POINTS][2], b2[TRACK_CAL_MAX_POINTS][2];
    static float error2[TRACK_CAL_MAX_POINTS];
    unsigned best = count;
    float best_sum = 0.0f;
    if (count <= TRACK_CAL_MIN_POINTS) { return count; }
    for (unsigned skip = 0; skip < count; skip++) {
        unsigned n = 0;
        for (unsigned i = 0; i < count; i++) {
            if (i == skip) { continue; }
            for (unsigned k = 0; k < 3U; k++) { point2[n][k] = point[i][k]; }
            for (unsigned k = 0; k < 2U; k++) {
                a2[n][k] = pixel_a[i][k];
                b2[n][k] = pixel_b[i][k];
            }
            n++;
        }
        track_calibration_t cal;
        if (!track_fit(point2, a2, b2, n, &cal, error2)) { continue; }
        float sum = 0.0f;
        for (unsigned i = 0; i < n; i++) { sum += error2[i] * error2[i]; }
        if (best == count || sum < best_sum) {
            best = skip;
            best_sum = sum;
        }
    }
    return best;
}
