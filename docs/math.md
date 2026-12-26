# Ball rotation from two optical sensors

This page derives what `src/rotation.c` and `sim/geometry.py` compute.

## Frame

Seen from above, as the user sits:

| axis | direction |
|------|-----------|
| +x   | right |
| +y   | away from the user |
| +z   | up |

Rotations follow the right-hand rule. A positive z rotation is a
counter-clockwise twist when seen from above.

## One sensor

Each ADNS-7550 images a small patch of the ball. Call the unit vector from
the ball centre to that patch **n**. The sensor reports motion along its
two image axes **a_x** and **a_y**, which are unit vectors in the plane
tangent to the ball at **n**.

If the ball (radius R) turns by a small rotation vector **θ** (radians),
the patch moves by

    d = θ × (R n)

and the sensor reports, with k = cpi / 25.4 counts per mm:

    count_x = k R · a_x · (θ × n) = k R · θ · (n × a_x)
    count_y = k R · θ · (n × a_y)

The second form uses the scalar triple product identity. It shows that each
sensor channel is a **linear** function of θ, with weight vector
`k R (n × a)`.

The two channels of one sensor span the plane perpendicular to **n**.
Rotation about **n** itself, which spins the patch in place, is invisible
to that sensor. One sensor therefore sees two of the three rotation axes.

### Describing where a sensor is (config.h)

| parameter | meaning |
|-----------|---------|
| azimuth   | angle around the ball, counter-clockwise from +x (90 = far side, 180 = left) |
| elevation | angle of the patch above (+) or below (−) the equator |
| roll      | rotation of the sensor's x axis, from the horizontal tangent **h** toward the "up the ball" tangent **v** = n × h |
| mirror    | the y axis is −(90° from x) instead of +; lenses and board orientation can flip it |
| scale     | real / nominal resolution. The ball is curved and not at the sensor's design height, so the 2000 cpi setting is not exactly 2000 cpi on the ball. |

## Two sensors

Stacking both sensors gives four equations in three unknowns:

    c = M θ          c = [A_x, A_y, B_x, B_y]ᵀ,  M is 4×3

M has rank 3 as long as the sensors are not at the same or opposite spots,
because sensor B sees the axis that is invisible to A. Least squares
gives the estimate:

    θ̂ = (Mᵀ M)⁻¹ Mᵀ c = P c

P is a constant 3×4 matrix, computed once at start-up. Each sample then
costs 12 multiply-adds.

### The redundant fourth equation

M has four rows but rank 3, so there is a unit vector **u** with
**u**ᵀ M = 0 (its left null space). For any genuine rigid rotation:

    r = u · c = 0

A non-zero residual r means the counts cannot come from any rotation. Three
things cause it:

* noise and quantisation: small;
* a sensor losing track or glitching: large and sudden;
* **wrong geometry or scale constants**: systematic.

The last point makes self-calibration possible. Record raw counts during
normal use, then search for the geometry that minimises Σ r². See
`sim/calibrate.py` and `docs/calibration.md`. With 4 equations and 3
unknowns, **u** carries 3 independent numbers. That is enough to fit the
elevation, sensor B's scale relative to A, and the discrete orientation of
each sensor. It is not enough to fit the common scale of both sensors,
which only changes overall speed.

### What the 2020 script was doing

`sensor_rotation_matrix.py` in the parent folder sets up the same 4×3
matrix (`R`) for an assumed 45° angle. It then estimates that angle from
data by requiring both sensors to agree. That is a special case of the
residual fit above.

## Numbers for the SlimBlade

55 mm ball (R = 27.5 mm), 2000 cpi:

* k R = 27.5 × 2000 / 25.4 = **2165 counts/rad = 37.8 counts/°** on a
  great circle, i.e. 0.026° per count.
* Twist (z) is seen with lever R cos(elevation). At −45° that is
  26.7 counts/° per sensor, about 400 counts per 15° scroll notch, or
  about 3 counts per 1/120-notch high-resolution step.
* Condition number of M at −45°: 2.0. The worst-observed direction is
  seen with half the sensitivity of the best. It gets worse as the sensors
  approach the poles: 5.5 at −75°.

So resolution is not the limit. The limits are geometry/scale accuracy
(fixed by calibration) and human imperfection (fixed by intent gating).

## From rotation to output (motion.c)

The pointer follows the top of the ball. Its surface moves by
θ × (0, 0, R) = (θ_y R, −θ_x R, 0). HID +y points down the screen
(toward the user):

    dx = θ_y · R · POINTER_CPI / 25.4
    dy = θ_x · R · POINTER_CPI / 25.4
    wheel (1/120 notch) = θ_z · 120 / SCROLL_DEG_PER_NOTCH

Each output keeps its fractional remainder for the next sample, so very
slow motion still adds up to whole counts.

### Intent gating

People never twist about a perfectly vertical axis. The simulation assumes
20% roll per axis while twisting and 8% twist while rolling. Mapping all
three axes straight to output makes the pointer wander while scrolling;
the simulation shows that in about 90% of twists. Instead, at the start of each
movement `motion.c` collects 0.6° of rotation and decides:

* |twist| > ratio × |roll| → **scroll** mode: only θ_z is output;
* otherwise → **pointer** mode: only θ_x, θ_y are output.

The collected rotation is then released, so nothing is lost. The mode is
held until the ball has been still for 120 ms. At 100°/s the decision takes
about 6 ms.

**Pointer-first** (`GATING_POINTER_FIRST`, on by default). While
undecided, rotation that so far looks like pointing (|twist| ≤ ratio ×
|roll|) is output at once, and the decision later releases only what has
not been sent yet. At the slow start of a hand movement, 0.6° can take
tens of milliseconds, and the cursor no longer waits for it.

A twist looks like scrolling from its first sample, so it is still held
back. Only a twist that starts out looking like a roll can leak pointer
motion, at most decide_angle's worth. The simulation measured no leak at
all.
