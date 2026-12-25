"""
geometry.py - Ball / sensor geometry and the rotation estimator.

This module is the reference implementation of the math in
`src/rotation.c`.  It deliberately uses only the Python standard library
(no numpy) so it runs anywhere, and so that every step is visible.

Coordinate frame (looking down at the trackball from above, as the user):

    x  -> to the right (east)
    y  -> away from the user (north)
    z  -> up, out of the desk

Angular velocity / rotation vectors follow the right-hand rule, so a
positive z rotation is a counter-clockwise twist when seen from above.

Sensor model
------------
A sensor sits at unit position `n` on the sphere (pointing from the ball
centre to the patch of ball surface the sensor images).  When the ball
rotates by a small rotation vector `theta` (radians), that surface patch
moves by

    d = theta x (R * n)                       (R = ball radius)

The sensor reports the projection of `d` onto its two image axes `ax`, `ay`
(unit tangent vectors), in counts:

    count_x = k * ax . (theta x n)  = k * theta . (n x ax)
    count_y = k * ay . (theta x n)  = k * theta . (n x ay)

with k = R * cpi / 25.4  (counts per radian of rotation, per unit lever).

So each sensor contributes two rows (n x ax) and (n x ay) to a 4x3 matrix
M, and the measurement is  c = M theta.  M has rank 3 as long as the two
sensors are not at the same or opposite position, so theta can be found
by least squares:  theta = pinv(M) c.  The fourth, redundant equation is
a free consistency check (see `consistency_vector`).
"""

import math

# ---------------------------------------------------------------------------
# Tiny linear algebra helpers (lists of floats)
# ---------------------------------------------------------------------------

def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


def scale(a, s):
    return [x * s for x in a]


def add(a, b):
    return [x + y for x, y in zip(a, b)]


def sub(a, b):
    return [x - y for x, y in zip(a, b)]


def norm(a):
    return math.sqrt(dot(a, a))


def matvec(m, v):
    return [dot(row, v) for row in m]


def transpose(m):
    return [list(col) for col in zip(*m)]


def matmul(a, b):
    bt = transpose(b)
    return [[dot(row, col) for col in bt] for row in a]


def inv3(m):
    """Inverse of a symmetric positive semi-definite 3x3 matrix (M^T M) by
    the adjugate (cofactor) formula.  Same singularity test as rotation.c."""
    (a, b, c), (d, e, f), (g, h, i) = m
    co = [[e * i - f * h, -(d * i - f * g), d * h - e * g],
          [-(b * i - c * h), a * i - c * g, -(a * h - b * g)],
          [b * f - c * e, -(a * f - c * d), a * e - b * d]]
    det = a * co[0][0] + b * co[0][1] + c * co[0][2]
    typical = (a + e + i) / 3.0          # size of the matrix, so the test is unit-free
    if not abs(det) > 1e-6 * typical ** 3:
        raise ValueError("singular matrix: sensors cannot observe all 3 axes")
    # inverse = adjugate / det, adjugate = cofactor transposed
    return [[co[j][i] / det for j in range(3)] for i in range(3)]


def sym_eigenvalues(m, sweeps=50):
    """Eigenvalues of a small symmetric matrix (cyclic Jacobi method)."""
    n = len(m)
    a = [row[:] for row in m]
    for _ in range(sweeps):
        off = sum(a[i][j] ** 2 for i in range(n) for j in range(n) if i != j)
        if off < 1e-20:
            break
        for p in range(n):
            for q in range(p + 1, n):
                if abs(a[p][q]) < 1e-30:
                    continue
                phi = 0.5 * math.atan2(2 * a[p][q], a[q][q] - a[p][p])
                c, s = math.cos(phi), math.sin(phi)
                for k in range(n):               # rotate columns p, q
                    akp, akq = a[k][p], a[k][q]
                    a[k][p] = c * akp - s * akq
                    a[k][q] = s * akp + c * akq
                for k in range(n):               # rotate rows p, q
                    apk, aqk = a[p][k], a[q][k]
                    a[p][k] = c * apk - s * aqk
                    a[q][k] = s * apk + c * aqk
    return sorted(a[i][i] for i in range(n))


# ---------------------------------------------------------------------------
# Sensor description
# ---------------------------------------------------------------------------

class Sensor:
    """
    One optical sensor looking at the ball.

    azimuth_deg   : direction of the sensor around the ball, measured
                    counter-clockwise from +x (east) when seen from above.
                    90 = far side (north), 180 = left side (west).
    elevation_deg : angle of the imaged patch above (+) or below (-) the
                    ball's equator.
    roll_deg      : rotation of the sensor's x axis inside the tangent
                    plane, measured from the horizontal tangent `h`
                    towards the "up the ball" tangent `v`.
    mirror        : True if the sensor's y axis is -(n x ax) instead of
                    +(n x ax) (lenses and PCB orientation can flip it).
    scale         : actual / nominal resolution.  The ball is curved and
                    not exactly at the design Z-height, so this is
                    rarely exactly 1.0.
    """

    def __init__(self, azimuth_deg, elevation_deg, roll_deg=0.0,
                 mirror=False, scale=1.0):
        self.azimuth_deg = azimuth_deg
        self.elevation_deg = elevation_deg
        self.roll_deg = roll_deg
        self.mirror = mirror
        self.scale = scale

    def basis(self):
        """Return (n, ax, ay): position and the two image axes (unit)."""
        az = math.radians(self.azimuth_deg)
        el = math.radians(self.elevation_deg)
        n = [math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)]
        h = [-math.sin(az), math.cos(az), 0.0]      # horizontal tangent
        v = cross(n, h)                             # tangent pointing "up the ball"
        r = math.radians(self.roll_deg)
        ax = add(scale(h, math.cos(r)), scale(v, math.sin(r)))
        ay = add(scale(h, -math.sin(r)), scale(v, math.cos(r)))
        if self.mirror:
            ay = scale(ay, -1.0)
        return n, ax, ay


def counts_per_radian(ball_radius_mm, cpi):
    """Counts a sensor reports for 1 rad of rotation at unit lever arm."""
    return ball_radius_mm * cpi / 25.4


def measurement_matrix(sensors, ball_radius_mm, cpi):
    """
    Build the 4x3 matrix M with  counts = M @ theta.
    Rows: [A_x, A_y, B_x, B_y].  Units: counts per radian.
    """
    k = counts_per_radian(ball_radius_mm, cpi)
    rows = []
    for s in sensors:
        n, ax, ay = s.basis()
        rows.append(scale(cross(n, ax), k * s.scale))
        rows.append(scale(cross(n, ay), k * s.scale))
    return rows


def pseudo_inverse(m):
    """Moore-Penrose pseudo-inverse of a tall full-column-rank matrix:
    pinv(M) = (M^T M)^-1 M^T.  Returns a 3x4 matrix."""
    mt = transpose(m)
    return matmul(inv3(matmul(mt, m)), mt)


def consistency_vector(m):
    """
    Unit 4-vector u with u . M = 0 (the left null space of M).

    For any rigid rotation, u . counts == 0 exactly.  A non-zero value
    means the measurement is not explained by any rotation: sensor noise,
    a sensor slipping/losing track, or wrong geometry/scale constants.
    That makes it useful for both glitch rejection and calibration.
    """
    # u is orthogonal to the 3 columns of M: generalised cross product,
    # computed via cofactors of the 3x4 matrix M^T.
    mt = transpose(m)
    u = []
    for i in range(4):
        cols = [j for j in range(4) if j != i]
        sub3 = [[mt[r][c] for c in cols] for r in range(3)]
        (a, b, c), (d, e, f), (g, h, k) = sub3
        det = a * (e * k - f * h) - b * (d * k - f * g) + c * (d * h - e * g)
        u.append(((-1) ** i) * det)
    length = norm(u)
    return scale(u, 1.0 / length)


class Estimator:
    """Least-squares rotation estimator, identical to src/rotation.c."""

    def __init__(self, sensors, ball_radius_mm, cpi):
        self.m = measurement_matrix(sensors, ball_radius_mm, cpi)
        self.p = pseudo_inverse(self.m)
        self.u = consistency_vector(self.m)

    def estimate(self, counts):
        """counts = [Ax, Ay, Bx, By]  ->  (theta [rad x3], residual [counts])"""
        theta = matvec(self.p, counts)
        residual = dot(self.u, counts)
        return theta, residual


# ---------------------------------------------------------------------------
# Nominal SlimBlade geometry (PLACEHOLDERS - see docs/math.md)
# ---------------------------------------------------------------------------

BALL_RADIUS_MM = 27.5      # 55 mm ball; measure yours
SENSOR_CPI = 2000          # ADNS-7550 maximum (H_RESOLUTION = 0x1a)


def nominal_sensors(elevation_deg=-45.0):
    """Sensor A on the far side (north), sensor B on the left (west)."""
    return [Sensor(azimuth_deg=90.0, elevation_deg=elevation_deg),
            Sensor(azimuth_deg=180.0, elevation_deg=elevation_deg)]
