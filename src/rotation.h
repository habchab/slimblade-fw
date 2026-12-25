/*
 * rotation.h - Estimate the ball's 3-D rotation from two 2-D optical sensors.
 *
 * Plain C99, no hardware access: also compiled on the PC by `make test`.
 * The Python reference implementation is sim/geometry.py; docs/math.md
 * derives the equations.
 *
 * In short: each sensor sees the ball surface move past it.  For a small
 * rotation vector theta (radians) of a ball of radius R, the surface at
 * unit position n moves by theta x (R n).  Projecting that onto the
 * sensor's two image axes gives two linear equations in theta, so two
 * sensors give four equations for three unknowns:
 *
 *     counts[4] = M[4x3] * theta[3]
 *
 * which is solved by least squares, theta = pinv(M) * counts.  The fourth,
 * redundant equation yields a "residual" that is zero for any genuine
 * rotation, a free check on sensor glitches and on the calibration.
 */
#ifndef ROTATION_H
#define ROTATION_H

#include <stdbool.h>
#include <stdint.h>

/* Where a sensor is and how it is turned.  See config.h for the frame. */
typedef struct {
    float azimuth_deg;      /* around the ball, CCW from +x seen from above */
    float elevation_deg;    /* above (+) / below (-) the equator            */
    float roll_deg;         /* sensor x axis, from horizontal toward "up"   */
    bool mirror;            /* sensor y axis flipped                        */
    float scale;            /* actual / nominal resolution                  */
} sensor_geometry_t;

typedef struct {
    float pinv[3][4];       /* counts -> theta (radians)                    */
    float consistency[4];   /* unit vector u with u . M = 0                 */
} rotation_estimator_t;

/*
 * Precompute the estimator for two sensors.  Call once at start-up.
 * Returns false if the geometry cannot observe all three axes (for
 * example both sensors at the same spot).
 */
bool rotation_init(rotation_estimator_t *est,
                   const sensor_geometry_t sensors[2],
                   float ball_radius_mm, float sensor_cpi);

/*
 * counts   : {A_x, A_y, B_x, B_y} as read from the sensors.
 * theta    : rotation since the previous call, radians, about x, y, z.
 * residual : how far the counts are from any rigid rotation, in counts
 *            (may be NULL).
 */
void rotation_estimate(const rotation_estimator_t *est,
                       const int16_t counts[4],
                       float theta[3], float *residual);

#endif /* ROTATION_H */
