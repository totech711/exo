#ifndef TRACK_CALIBRATE_H
#define TRACK_CALIBRATE_H

#include <stdbool.h>

/*
 * Camera models learned by calibration. Each camera has a 3 x 4 matrix M (rows
 * r1, r2, r3) that maps an arm position X = (x, y, z, 1), in arm mm, to the image
 * pixel where that camera sees the band when the user's hand is at the matching
 * place:
 *
 *   pixel x = (r1 . X) / (r3 . X),  pixel y = (r2 . X) / (r3 . X)
 *
 * This covers where each camera is, which way it points, how it is turned (even
 * 90 degrees or upside down), its lens, and how the hand area is scaled or shifted
 * from the arm's. So the cameras need not be level or at 90 degrees.
 */

#define TRACK_CAL_MIN_POINTS 6U     /* fewest points a camera model can be fitted from */
#define TRACK_CAL_MAX_POINTS 27U    /* most points track_find_bad_point handles */

typedef struct {
    bool valid;
    float cam[2][12];   /* camera A then B, each matrix row by row */
} track_calibration_t;

/* Fits one camera's matrix to count arm positions and the pixels where the camera
   saw the band. The points must not all be on one plane. The matrix is scaled so
   r3 . X is the distance in front of the camera, in arm mm. Returns false if
   the points do not fix the matrix, or a point would be behind the camera. */
bool track_fit_camera(const float point[][3], const float pixel[][2], unsigned count,
                      float matrix[12]);

/* Pixel where the camera sees an arm position. Returns false if the position is
   behind the camera. */
bool track_project(const float matrix[12], const float point[3], float pixel[2]);

/* One camera's view of a point at a known distance from center: on the camera's
   line of sight through pixel, distance from center, on the camera's side (the
   nearer of the two such points). If the line passes farther from center than
   that, the point of the line nearest to center. Returns false if the point is
   behind the camera. */
bool track_on_sphere(const float m[12], const float pixel[2], const float center[3], float distance,
                     float point[3]);

/* Arm position from both cameras' pixels: the place whose pixels are nearest to
   the seen ones. mismatch_px (may be NULL) is how far, in pixels, the seen pixels
   are from that place's pixels in both cameras together. It is near zero when
   both cameras see the same thing. Returns false if the position is not in
   front of both cameras. */
bool track_triangulate(const track_calibration_t *cal, const float pixel[2][2],
                       float point[3], float *mismatch_px);

/* Fits both cameras to count points. error_mm[i] is how far the position
   calculated from point i's pixels is from point i. Returns false (and leaves
   cal not valid) if either camera cannot be fitted. */
bool track_fit(const float point[][3], const float pixel_a[][2], const float pixel_b[][2],
               unsigned count, track_calibration_t *cal, float error_mm[]);

/* Finds a point that does not fit with the others, such as one where the band
   was in the wrong place. fitted and error_mm are track_fit's results. With a
   fit, it is the point with the largest error, if that is over bad_mm and over 3
   times the middle error. Without one, it is the point whose removal gives the
   best fit. Returns count if there is no such point. */
unsigned track_find_bad_point(const float point[][3], const float pixel_a[][2],
                              const float pixel_b[][2], unsigned count, bool fitted,
                              const float error_mm[], float bad_mm);

#endif
