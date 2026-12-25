/*
 * rotation.c - Least-squares 3-D rotation from two optical sensors.
 *
 * The set-up work (rotation_init) uses floats and runs once.  The per-sample
 * work (rotation_estimate) is 12 multiply-adds for theta plus 4 for the
 * residual - trivial for the Cortex-M4 FPU at 1 kHz.
 */
#include "rotation.h"

#include <math.h>

#define DEG_TO_RAD  0.017453292519943295f
#define MM_PER_INCH 25.4f

typedef struct { float x, y, z; } vec3;

static vec3 v3(float x, float y, float z) { vec3 v = {x, y, z}; return v; }

static vec3 v3_add(vec3 a, vec3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }

static vec3 v3_scale(vec3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }

static vec3 v3_cross(vec3 a, vec3 b)
{
    return v3(a.y * b.z - a.z * b.y,
              a.z * b.x - a.x * b.z,
              a.x * b.y - a.y * b.x);
}

/*
 * The sensor's position n on the unit sphere and its image axes ax, ay
 * (unit vectors in the plane tangent to the ball at n).
 *
 *   h = horizontal tangent, pointing counter-clockwise around the ball
 *   v = n x h, tangent pointing "up the ball"
 *   ax = h rotated by `roll` toward v;  ay = 90 degrees further (or
 *   opposite, if mirrored).
 */
static void sensor_basis(const sensor_geometry_t *g, vec3 *n, vec3 *ax, vec3 *ay)
{
    float az = g->azimuth_deg * DEG_TO_RAD;
    float el = g->elevation_deg * DEG_TO_RAD;
    float roll = g->roll_deg * DEG_TO_RAD;

    *n = v3(cosf(el) * cosf(az), cosf(el) * sinf(az), sinf(el));
    vec3 h = v3(-sinf(az), cosf(az), 0.0f);
    vec3 v = v3_cross(*n, h);

    *ax = v3_add(v3_scale(h, cosf(roll)), v3_scale(v, sinf(roll)));
    *ay = v3_add(v3_scale(h, -sinf(roll)), v3_scale(v, cosf(roll)));
    if (g->mirror) {
        *ay = v3_scale(*ay, -1.0f);
    }
}

/*
 * Inverse of a symmetric positive semi-definite 3x3 matrix (M^T M) via
 * cofactors.  Returns false if it is (nearly) singular.
 */
static bool invert_3x3(const float m[3][3], float out[3][3])
{
    float c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    float c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    float c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    float det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;

    /* Compare against the size of the matrix so the test is unit-free. */
    float typical = (m[0][0] + m[1][1] + m[2][2]) / 3.0f;
    if (!(fabsf(det) > 1e-6f * typical * typical * typical)) {
        return false;
    }
    float inv_det = 1.0f / det;

    out[0][0] = c00 * inv_det;
    out[1][0] = c01 * inv_det;
    out[2][0] = c02 * inv_det;
    out[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_det;
    out[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_det;
    out[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_det;
    out[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_det;
    out[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_det;
    out[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_det;
    return true;
}

/* Determinant of the 3x3 matrix formed by three of M's rows. */
static float det_rows(const float m[4][3], int r0, int r1, int r2)
{
    const float *a = m[r0], *b = m[r1], *c = m[r2];
    return a[0] * (b[1] * c[2] - b[2] * c[1])
         - a[1] * (b[0] * c[2] - b[2] * c[0])
         + a[2] * (b[0] * c[1] - b[1] * c[0]);
}

bool rotation_init(rotation_estimator_t *est,
                   const sensor_geometry_t sensors[2],
                   float ball_radius_mm, float sensor_cpi)
{
    /* Counts per radian of rotation for a unit lever arm. */
    const float k = ball_radius_mm * sensor_cpi / MM_PER_INCH;

    /* 1. Measurement matrix: counts = M * theta.
     *    A sensor axis `a` at position n reads  a . (theta x n)
     *    = theta . (n x a),  so its row of M is k * scale * (n x a). */
    float m[4][3];
    for (int s = 0; s < 2; s++) {
        vec3 n, ax, ay;
        sensor_basis(&sensors[s], &n, &ax, &ay);
        float gain = k * sensors[s].scale;
        vec3 row_x = v3_scale(v3_cross(n, ax), gain);
        vec3 row_y = v3_scale(v3_cross(n, ay), gain);
        m[2 * s][0] = row_x.x;  m[2 * s][1] = row_x.y;  m[2 * s][2] = row_x.z;
        m[2 * s + 1][0] = row_y.x;  m[2 * s + 1][1] = row_y.y;  m[2 * s + 1][2] = row_y.z;
    }

    /* 2. Pseudo-inverse  pinv = (M^T M)^-1 M^T. */
    float mtm[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            mtm[i][j] = 0.0f;
            for (int r = 0; r < 4; r++) {
                mtm[i][j] += m[r][i] * m[r][j];
            }
        }
    }
    float mtm_inv[3][3];
    if (!invert_3x3(mtm, mtm_inv)) {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        for (int r = 0; r < 4; r++) {
            est->pinv[i][r] = 0.0f;
            for (int j = 0; j < 3; j++) {
                est->pinv[i][r] += mtm_inv[i][j] * m[r][j];
            }
        }
    }

    /* 3. Consistency vector: u . M = 0.  Each component is a signed 3x3
     *    minor of M (the 4-D analogue of a cross product). */
    float u[4] = {
         det_rows(m, 1, 2, 3),
        -det_rows(m, 0, 2, 3),
         det_rows(m, 0, 1, 3),
        -det_rows(m, 0, 1, 2),
    };
    float length = sqrtf(u[0] * u[0] + u[1] * u[1] + u[2] * u[2] + u[3] * u[3]);
    for (int r = 0; r < 4; r++) {
        est->consistency[r] = (length > 0.0f) ? u[r] / length : 0.0f;
    }
    return true;
}

void rotation_estimate(const rotation_estimator_t *est,
                       const int16_t counts[4],
                       float theta[3], float *residual)
{
    float c[4] = {(float)counts[0], (float)counts[1], (float)counts[2], (float)counts[3]};

    for (int i = 0; i < 3; i++) {
        theta[i] = est->pinv[i][0] * c[0] + est->pinv[i][1] * c[1] +
                   est->pinv[i][2] * c[2] + est->pinv[i][3] * c[3];
    }
    if (residual) {
        *residual = est->consistency[0] * c[0] + est->consistency[1] * c[1] +
                    est->consistency[2] * c[2] + est->consistency[3] * c[3];
    }
}
