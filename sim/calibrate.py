#!/usr/bin/env python3
"""
calibrate.py - Find the real sensor geometry from recorded raw counts.

Step 1: build and flash the firmware in raw mode
            make clean && make RAW_SENSOR_REPORT=1 && make flash
        In this mode the HID report carries the raw sensor counts:
        X = A_x, Y = A_y, wheel = B_x, pan = B_y, plus a status byte.
        A report is sent every frame, moving or not.

        Find the device: the hidraw node whose HID_PHYS ends in /input0
        (the 3d_mouse branch adds a second one, /input1: not that one):
            grep -H HID_PHYS /sys/class/hidraw/hidraw*/device/uevent
        Check the sensors (Ctrl-C to stop):
            python3 sim/calibrate.py status /dev/hidrawN

Step 2: record, each into its own file (Ctrl-C to stop each one; needs
        read access to the hidraw node):
            python3 sim/calibrate.py record /dev/hidrawN free.csv
          ~30 s of varied motion: roll in every direction, twist both ways.
            python3 sim/calibrate.py record /dev/hidrawN twist.csv
          ~15 s of COUNTER-CLOCKWISE twists only (seen from above), fingers
          sliding along the ring around the ball.  Lift your fingers to go
          back for the next stroke; never twist clockwise in this file.
        Both recommended (they fix which way "forward" is, and tell
        mirror-image layouts apart):
            python3 sim/calibrate.py record /dev/hidrawN away.csv
          ~10 s rolling the top of the ball AWAY from you only, in strokes.
            python3 sim/calibrate.py record /dev/hidrawN right.csv
          ~10 s rolling the top of the ball to the RIGHT only, in strokes.

Step 3: fit
            python3 sim/calibrate.py fit free.csv --twist twist.csv \\
                                     [--away away.csv] [--right right.csv] [--no-snap]
        and copy the printed values into src/config.h.

How the fit works.  For any rigid rotation the four counts satisfy one
linear equation  u . counts = 0  (see geometry.consistency_vector); the
right geometry makes this residual small over the free-motion samples.
That alone cannot tell the real geometry from its mirror images: flipping
everything gives the same residual.  The guided recordings can, because
their rotation axis and sign are known:
  * twist (+z): gives each sensor's roll directly (the counts point along
    the twist direction), sensor B's scale relative to A, and the sign.
    The four mirror combinations are then tried and the one the free
    motion agrees with wins; then everything is refined together.
  * away (-x) / right (+y): the fit so far is right up to a turn of the
    whole picture about the vertical axis, and two mirror-image layouts
    (B 90 deg either side of A) still tie.  Both rolls together pick the
    layout and give the turn, applied as an offset to both azimuths.
    The turn is then rounded so the sensors sit exactly on the x/y axes:
    the strokes are done by hand and never quite straight (--no-snap
    keeps the measured turn).
Without --twist the old free-motion-only fit is used (rolls in 90 degree
steps, signs ambiguous).

What the fit cannot tell you: the common scale of both sensors (fix with
POINTER_CPI) and the angle between the two sensors around the ball, which
is assumed to be 90 degrees, either way round.

    python3 sim/calibrate.py selftest
checks the fit on synthetic data from a known, deliberately odd geometry.
"""

import csv
import math
import os
import random
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from geometry import (Estimator, Sensor, BALL_RADIUS_MM, SENSOR_CPI,  # noqa: E402
                      dot, matvec, measurement_matrix, norm)

REPORT_ID_MOUSE = 1
REPORT_SIZE = 10            # id, buttons, 4 x int16 (+ status byte in raw mode)
STATUS_OFFSET = 10

# Status bits per sensor nibble (RAW_STATUS_* in src/usb/usb_hid_trackball.h).
STATUS_BITS = (("init_ok", 0x1), ("pin_low", 0x2), ("mot", 0x4), ("fault", 0x8))
WINDOW = 10                 # reports summed per sample (~10 ms)


def record(device, out_path):
    """Read raw-mode HID reports and write A_x,A_y,B_x,B_y rows."""
    rows = 0
    with open(device, "rb", buffering=0) as dev, open(out_path, "w", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(["A_x", "A_y", "B_x", "B_y"])
        print("Recording - roll and twist the ball in every direction. Ctrl-C to stop.")
        try:
            while True:
                report = dev.read(64)
                if len(report) < REPORT_SIZE or report[0] != REPORT_ID_MOUSE:
                    continue
                if len(report) <= STATUS_OFFSET:
                    # The normal build's pointer/wheel data is useless here.
                    sys.exit("Report has no status byte: the trackball is running the normal "
                             "firmware.\nFlash the raw build (make clean && make "
                             "RAW_SENSOR_REPORT=1 && make flash) and record again.")
                ax, ay, bx, by = struct.unpack_from("<hhhh", report, 2)
                writer.writerow([ax, ay, bx, by])
                rows += 1
        except KeyboardInterrupt:
            pass
    print("\n%d reports written to %s" % (rows, out_path))


def status(device):
    """Print, twice a second, what each sensor reported (raw mode only)."""
    print("Per sensor: %% of frames with init_ok / MOTION pin low / MOT bit / fault,\n"
          "and summed |counts|.  Roll the ball.  Ctrl-C to stop.")
    with open(device, "rb", buffering=0) as dev:
        try:
            while True:
                n, flags, moved = 0, [[0] * 4 for _ in range(2)], [0, 0]
                end = time.monotonic() + 0.5
                while time.monotonic() < end:
                    report = dev.read(64)
                    if len(report) < REPORT_SIZE or report[0] != REPORT_ID_MOUSE:
                        continue
                    if len(report) <= STATUS_OFFSET:
                        sys.exit("Report has no status byte: not a RAW_SENSOR_REPORT=1 build?")
                    ax, ay, bx, by = struct.unpack_from("<hhhh", report, 2)
                    st = report[STATUS_OFFSET]
                    for i, nibble in enumerate((st & 0xF, st >> 4)):
                        for k, (_, bit) in enumerate(STATUS_BITS):
                            flags[i][k] += bool(nibble & bit)
                    moved[0] += abs(ax) + abs(ay)
                    moved[1] += abs(bx) + abs(by)
                    n += 1
                line = "%4d reports/s" % (2 * n)
                for i, name in enumerate("AB"):
                    pct = " ".join("%s %3d%%" % (label, 100 * c // max(n, 1))
                                   for (label, _), c in zip(STATUS_BITS, flags[i]))
                    line += " | %s: %s counts %5d" % (name, pct, moved[i])
                print(line, flush=True)
        except KeyboardInterrupt:
            pass


def to_windows(reports):
    """Sum consecutive reports into windows to reduce quantisation noise;
    windows without motion are dropped."""
    samples = []
    for i in range(0, len(reports) - WINDOW + 1, WINDOW):
        window = [sum(r[k] for r in reports[i:i + WINDOW]) for k in range(4)]
        if any(window):
            samples.append(window)
    return samples


def load_samples(path):
    with open(path, newline="") as f:
        return to_windows([[int(row[k]) for k in ("A_x", "A_y", "B_x", "B_y")]
                           for row in csv.DictReader(f)])


AZ_A, AZ_B = 90.0, 180.0            # nominal azimuths, as in config.h

# Known rotation axes of the guided recordings (right-hand rule, see
# geometry.py: x right, y away from the user, z up).
AXIS_TWIST = (0.0, 0.0, 1.0)        # counter-clockwise twist seen from above
AXIS_AWAY = (-1.0, 0.0, 0.0)        # top of the ball rolls away (+y)
AXIS_RIGHT = (0.0, 1.0, 0.0)        # top of the ball rolls right (+x)

MIRRORS = [(False, False), (False, True), (True, False), (True, True)]

# The away/right strokes are done by hand and are never quite straight, so
# the turn they give is rounded to put the sensors on the x/y axes exactly
# (A and B are 90 degrees apart, so both land on a multiple of 90).  Then
# a roll that moves only one sensor (about an axis through the other one)
# moves the pointer exactly horizontally or vertically.  Only done when
# the measured turn is this close to such a position.
SNAP_MAX_DEG = 10.0

# Elevation is searched below the equator only.  A sensor reflected through
# the ball's centre (position -n, both image axes reversed) sees exactly the
# same counts, so above/below cannot be measured; the SlimBlade's sensors
# look up at the ball from below.
ELEV_MIN, ELEV_MAX = -89.0, 0.0


def wrap_deg(a):
    """Angle in (-180, 180]."""
    a = math.fmod(a, 360.0)
    if a <= -180.0:
        a += 360.0
    elif a > 180.0:
        a -= 360.0
    return a


class Geometry:
    """The parameters being fitted.  Sensor A's scale is the reference."""

    FIELDS = ("elev", "roll_a", "mirror_a", "roll_b", "mirror_b", "scale_b", "az_offset",
              "az_sep")

    def __init__(self, elev, roll_a, mirror_a, roll_b, mirror_b, scale_b, az_offset=0.0,
                 az_sep=AZ_B - AZ_A):
        self.elev, self.roll_a, self.mirror_a = elev, roll_a, mirror_a
        self.roll_b, self.mirror_b, self.scale_b = roll_b, mirror_b, scale_b
        self.az_offset = az_offset
        self.az_sep = az_sep        # B's azimuth minus A's: +90 or -90

    def with_(self, **changes):
        values = {f: getattr(self, f) for f in self.FIELDS}
        values.update(changes)
        return Geometry(**values)

    def sensors(self):
        return [Sensor(AZ_A + self.az_offset, self.elev, self.roll_a, self.mirror_a, 1.0),
                Sensor(AZ_A + self.az_sep + self.az_offset, self.elev, self.roll_b,
                       self.mirror_b, self.scale_b)]

    def estimator(self):
        return Estimator(self.sensors(), BALL_RADIUS_MM, SENSOR_CPI)

    def matrix(self):
        return measurement_matrix(self.sensors(), BALL_RADIUS_MM, SENSOR_CPI)


def consistency_cost(samples, est):
    """Mean squared residual, relative to the mean squared count."""
    energy = sum(dot(s, s) for s in samples)
    resid = sum(dot(est.u, s) ** 2 for s in samples)
    return resid / energy


def cost(samples, sensors):
    return consistency_cost(samples, Estimator(sensors, BALL_RADIUS_MM, SENSOR_CPI))


def guided_cost(samples, m, axis):
    """How badly the samples disagree with a rotation about `axis`.

    The counts of a rotation about `axis` all point along M.axis.  Cost =
    fraction of the count energy off that direction (hand wobble, wrong
    geometry), plus 0..2 for the sign (0 = right way round)."""
    col = matvec(m, axis)
    unit = [c / norm(col) for c in col]
    energy = sum(dot(s, s) for s in samples)
    off = sum(dot(s, s) - dot(s, unit) ** 2 for s in samples)
    total = [sum(s[i] for s in samples) for i in range(4)]
    return off / energy + (1.0 - dot(total, unit) / norm(total))


def total_cost(g, free, twist):
    est = g.estimator()
    return consistency_cost(free, est) + guided_cost(twist, est.m, AXIS_TWIST)


def refine(g, free, twist):
    """Coordinate descent on the continuous parameters."""
    steps = {"elev": 2.0, "roll_a": 2.0, "roll_b": 2.0, "scale_b": 0.02}
    least = {"elev": 0.01, "roll_a": 0.01, "roll_b": 0.01, "scale_b": 0.0001}
    best = total_cost(g, free, twist)
    for _ in range(200):
        improved = False
        for name, step in steps.items():
            for sign in (1, -1):
                trial = g.with_(**{name: getattr(g, name) + sign * step})
                if name == "elev" and not ELEV_MIN < trial.elev < ELEV_MAX:
                    continue
                c = total_cost(trial, free, twist)
                if c < best:
                    g, best, improved = trial, c, True
                    break
        if not improved:
            if all(steps[k] <= least[k] for k in steps):
                break
            steps = {k: max(v / 2, least[k]) for k, v in steps.items()}
    return g, best


def fit_guided(free, twist, quiet=False):
    """Fit using the free-motion samples and a counter-clockwise twist."""
    say = (lambda *a: None) if quiet else print
    total = [sum(s[i] for s in twist) for i in range(4)]
    mag_a, mag_b = math.hypot(total[0], total[1]), math.hypot(total[2], total[3])
    if mag_a < 1 or mag_b < 1:
        sys.exit("A sensor saw nothing in the twist recording (A %.0f, B %.0f counts)."
                 % (mag_a, mag_b))
    # z twist:  count_x ~ cos(roll),  count_y ~ -sin(roll)  (+sin if mirrored)
    phi_a = math.degrees(math.atan2(total[1], total[0]))
    phi_b = math.degrees(math.atan2(total[3], total[2]))
    scale_b = mag_b / mag_a
    if not 0.5 < scale_b < 2.0:
        sys.exit("In the twist recording sensor B saw %.2f times as much as A; the two"
                 " should be similar.\nIs it a raw-mode recording of counter-clockwise"
                 " twists, and do both sensors track (calibrate.py status)?" % scale_b)

    say("\nTwist: sensor A counts point at %.1f deg, B at %.1f deg; |B|/|A| = %.3f"
        % (phi_a, phi_b, scale_b))
    say("Layouts (lower is better):")
    results = []
    for sep in (90.0, -90.0):
        for mirror_a, mirror_b in MIRRORS:
            seed = Geometry(0.0, phi_a if mirror_a else -phi_a, mirror_a,
                            phi_b if mirror_b else -phi_b, mirror_b, scale_b, az_sep=sep)
            c, elev = min((total_cost(seed.with_(elev=e), free, twist), e)
                          for e in range(-87, 0, 2))
            g, c = refine(seed.with_(elev=float(elev)), free, twist)
            results.append((c, g))
            say("  B %s of A | A mirror %d | B mirror %d   cost %.2e"
                % ("90 deg ccw" if sep > 0 else "90 deg cw ", mirror_a, mirror_b, c))
    results.sort(key=lambda r: r[0])
    return results


def pick_layout(results, free, twist, guided, quiet=False):
    """Choose among fit_guided's candidates.

    Free motion and the twist alone leave pairs of layouts with equal cost
    (mirror images).  The away/right rolls tell them apart: turn each
    candidate so the rolls point right, then add how well they fit."""
    say = (lambda *a: None) if quiet else print
    best_cost = results[0][0]
    if not guided:
        if not quiet and results[1][0] < 2 * best_cost:
            print("WARNING: the best two layouts are close and nothing tells them apart:"
                  " record away.csv / right.csv.")
        return results[0][1]
    if len(guided) < 2 and not quiet:
        print("WARNING: only one of away/right was given.  One roll direction cannot"
              " tell mirror-image layouts apart; record both.")
    scored = []
    for c, g in results:
        if c > 2 * best_cost:
            continue                # free motion already rules it out
        g = g.with_(az_offset=frame_offset(g, guided, quiet=True))
        m = g.matrix()
        score = c + sum(guided_cost(samples, m, axis) for _, samples, axis in guided)
        scored.append((score, g))
    scored.sort(key=lambda r: r[0])
    say("\nWith the away/right rolls (lower is better):")
    for score, g in scored:
        say("  B 90 deg %s of A | A mirror %d | B mirror %d   score %.2e"
            % ("ccw" if g.az_sep > 0 else "cw ", g.mirror_a, g.mirror_b, score))
    if not quiet and len(scored) > 1 and scored[1][0] < 1.5 * scored[0][0]:
        print("WARNING: the best two are close; record the away/right strokes again,"
              " straighter.")
    return scored[0][1]


def frame_offset(g, guided, quiet=False):
    """Turn the whole fit about z so the guided rolls point the right way.

    `guided` is a list of (name, samples, axis).  Returns degrees to add to
    both azimuths."""
    say = (lambda *a: None) if quiet else print
    est = g.estimator()
    sx = sy = 0.0
    deltas = []
    for name, samples, axis in guided:
        theta = [sum(t) for t in zip(*(est.estimate(s)[0] for s in samples))]
        got = math.degrees(math.atan2(theta[1], theta[0]))
        want = math.degrees(math.atan2(axis[1], axis[0]))
        delta = wrap_deg(want - got)
        tilt = math.degrees(math.atan2(abs(theta[2]), math.hypot(theta[0], theta[1])))
        say("%s: rotation axis off by %.1f deg around z (%.1f deg tilted out of"
            " the horizontal plane)" % (name, delta, tilt))
        deltas.append(delta)
        sx += math.cos(math.radians(delta))
        sy += math.sin(math.radians(delta))
    if len(deltas) == 2 and abs(wrap_deg(deltas[0] - deltas[1])) > 20.0 and not quiet:
        print("WARNING: away and right disagree by %.0f deg: the fit is probably a mirror"
              " image of the real geometry.  Check the recordings' directions."
              % abs(wrap_deg(deltas[0] - deltas[1])))
    return math.degrees(math.atan2(sy, sx))


def print_config(g):
    sens = g.sensors()
    print("\nPaste into src/config.h:")
    for name, s in zip("AB", sens):
        print("#define SENSOR_%s_AZIMUTH_DEG    %7.1ff" % (name, s.azimuth_deg % 360.0))
        print("#define SENSOR_%s_ELEVATION_DEG  %7.2ff" % (name, s.elevation_deg))
        print("#define SENSOR_%s_ROLL_DEG       %7.1ff" % (name, wrap_deg(s.roll_deg)))
        print("#define SENSOR_%s_MIRROR         %d" % (name, s.mirror))
        print("#define SENSOR_%s_SCALE          %7.3ff" % (name, s.scale))


def fit_free_only(samples):
    """The old fit: free motion only, rolls in 90 degree steps."""
    orientations = [(r, m) for r in (0, 90, 180, 270) for m in (False, True)]
    results = []
    for ra, ma in orientations:
        for rb, mb in orientations:
            g = Geometry(-45.0, ra, ma, rb, mb, 1.0)
            results.append((cost(samples, g.sensors()), g))
    results.sort(key=lambda r: r[0])
    print("\nBest orientations (relative cost; lower is better):")
    for c, g in results[:4]:
        print("  A roll %3d mirror %d | B roll %3d mirror %d   cost %.2e"
              % (g.roll_a, g.mirror_a, g.roll_b, g.mirror_b, c))
    g = results[0][1]

    def search(elevs, scales):
        return min((cost(samples, g.with_(elev=e, scale_b=s).sensors()), e, s)
                   for e in elevs for s in scales)
    c, e, s = search(range(-75, 1, 3), [0.7 + 0.03 * i for i in range(21)])
    c, e, s = search([e + 0.25 * i for i in range(-12, 13)],
                     [s + 0.005 * i for i in range(-6, 7)])
    print("\nFitted: elevation %.2f deg, sensor B scale %.3f, cost %.2e" % (e, s, c))
    print("Signs are ambiguous without --twist: see docs/calibration.md.")
    return g.with_(elev=e, scale_b=s)


def snap_offset(g, quiet=False):
    """Round az_offset so sensor A sits exactly on a multiple of 90 deg."""
    az_a = AZ_A + g.az_offset
    target = 90.0 * round(az_a / 90.0)
    change = wrap_deg(target - az_a)
    if abs(change) > SNAP_MAX_DEG:
        if not quiet:
            print("Not snapping: the sensors are %.1f deg from the x/y axes, more than"
                  " hand error (%.0f deg).  Check the layout." % (abs(change), SNAP_MAX_DEG))
        return g
    if not quiet:
        print("Snapping to the x/y axes: turning both sensors a further %+.1f deg"
              " (taken as hand error in away/right)." % change)
    return g.with_(az_offset=g.az_offset + change)


def fit(free_path, twist_path=None, away_path=None, right_path=None, snap=True):
    free = load_samples(free_path)
    if len(free) < 200:
        sys.exit("Only %d samples with motion in %s; record longer." % (len(free), free_path))
    print("%d free-motion samples" % len(free))
    if twist_path is None:
        if away_path or right_path:
            sys.exit("--away/--right need --twist.")
        print_config(fit_free_only(free))
        return

    twist = load_samples(twist_path)
    if len(twist) < 50:
        sys.exit("Only %d samples with motion in %s; record longer." % (len(twist), twist_path))
    guided = [(name, load_samples(path), axis)
              for name, path, axis in (("away", away_path, AXIS_AWAY),
                                       ("right", right_path, AXIS_RIGHT)) if path]
    g = pick_layout(fit_guided(free, twist), free, twist, guided)
    est = g.estimator()
    print("\nFree-motion residual %.2e, twist off-axis + sign %.2e"
          % (consistency_cost(free, est), guided_cost(twist, est.m, AXIS_TWIST)))
    if guided:
        print()
        frame_offset(g.with_(az_offset=0.0), guided)
        print("Turning both sensors %.1f deg around the ball." % g.az_offset)
        if snap:
            g = snap_offset(g)
        print("Check, after turning:")
        frame_offset(g, guided)
    else:
        print("\nNo --away/--right: which way is 'forward' was not checked.")
    print_config(g)
    print("\nWith this geometry, keep POINTER_INVERT_X/Y and SCROLL_INVERT at 0.")


# ---------------------------------------------------------------------------
# Self-test on synthetic data
# ---------------------------------------------------------------------------

def synth_reports(g, omega, ms, rng):
    """Raw-mode reports (one per ms) for angular velocity omega(t) [rad/s],
    with the sensors' integer quantisation and a little count noise."""
    m = g.matrix()
    carry = [0.0] * 4
    reports = []
    for i in range(ms):
        w = omega(i / 1000.0)
        exact = matvec(m, [x / 1000.0 for x in w])
        row = []
        for k in range(4):
            carry[k] += exact[k] + (rng.gauss(0, 0.3) if any(w) else 0.0)
            n = int(round(carry[k]))
            carry[k] -= n
            row.append(n)
        reports.append(row)
    return reports


def strokes(t, rate, period=0.5, on=0.35):
    """Repeated strokes in one direction: half-sine pulses, then a gap."""
    phase = math.fmod(t, period)
    return rate * math.sin(math.pi * phase / on) if phase < on else 0.0


def selftest():
    rng = random.Random(1)
    true = Geometry(elev=-38.0, roll_a=37.0, mirror_a=True, roll_b=-160.0,
                    mirror_b=False, scale_b=0.88, az_offset=25.0)

    # Free motion: angular velocity drifts randomly, ~2 rad/s.
    state = [0.0, 0.0, 0.0]

    def free_omega(t):
        for k in range(3):
            state[k] = 0.995 * state[k] + rng.gauss(0, 0.15)
        return list(state)

    def guided(axis, wobble, bias_deg):
        b = math.radians(bias_deg)          # hand not quite straight

        def omega(t):
            w = strokes(t, 3.0)
            ax = [axis[0] * math.cos(b) - axis[1] * math.sin(b),
                  axis[0] * math.sin(b) + axis[1] * math.cos(b), axis[2]]
            return [w * a + abs(w) * rng.gauss(0, wobble) for a in ax]
        return omega

    free = to_windows(synth_reports(true, free_omega, 30000, rng))
    twist = to_windows(synth_reports(true, guided(AXIS_TWIST, 0.03, 0), 15000, rng))
    away = to_windows(synth_reports(true, guided(AXIS_AWAY, 0.10, 5.0), 10000, rng))
    right = to_windows(synth_reports(true, guided(AXIS_RIGHT, 0.10, -3.0), 10000, rng))

    g = pick_layout(fit_guided(free, twist, quiet=True), free, twist,
                    [("away", away, AXIS_AWAY), ("right", right, AXIS_RIGHT)], quiet=True)
    mt, mf = true.matrix(), g.matrix()
    scale = max(abs(x) for row in mt for x in row)
    err = max(abs(a - b) for ra, rb in zip(mt, mf) for a, b in zip(ra, rb)) / scale
    print("true: elev %.1f  A roll %.1f mirror %d  B roll %.1f mirror %d  scale %.3f  az %+.1f"
          % (true.elev, true.roll_a, true.mirror_a, true.roll_b, true.mirror_b,
             true.scale_b, true.az_offset))
    print("fit:  elev %.1f  A roll %.1f mirror %d  B roll %.1f mirror %d  scale %.3f  az %+.1f"
          % (g.elev, wrap_deg(g.roll_a), g.mirror_a, wrap_deg(g.roll_b), g.mirror_b,
             g.scale_b, g.az_offset))
    print("largest matrix error: %.1f%% of the largest entry" % (100 * err))
    if err > 0.05 or (g.mirror_a, g.mirror_b) != (true.mirror_a, true.mirror_b):
        sys.exit("selftest FAILED")

    # Sensors on the axes (like the SlimBlade), strokes 4 and 2 deg crooked:
    # snapping must take the frame back to exactly 0.
    on_axes = true.with_(az_offset=0.0, az_sep=-90.0)
    free = to_windows(synth_reports(on_axes, free_omega, 30000, rng))
    twist = to_windows(synth_reports(on_axes, guided(AXIS_TWIST, 0.03, 0), 15000, rng))
    away = to_windows(synth_reports(on_axes, guided(AXIS_AWAY, 0.10, 4.0), 10000, rng))
    right = to_windows(synth_reports(on_axes, guided(AXIS_RIGHT, 0.10, 2.0), 10000, rng))
    g = pick_layout(fit_guided(free, twist, quiet=True), free, twist,
                    [("away", away, AXIS_AWAY), ("right", right, AXIS_RIGHT)], quiet=True)
    measured = g.az_offset
    g = snap_offset(g, quiet=True)
    print("on the axes, strokes 4/2 deg crooked: measured turn %+.1f deg, snapped %+.1f deg"
          % (measured, g.az_offset))
    if abs(wrap_deg(g.az_offset)) > 1e-9 or abs(wrap_deg(g.az_sep + 90.0)) > 1e-9:
        sys.exit("selftest FAILED")
    print("selftest passed")


def main():
    args = sys.argv[1:]
    if len(args) == 3 and args[0] == "record":
        record(args[1], args[2])
    elif len(args) >= 2 and args[0] == "fit":
        opts = {"--twist": None, "--away": None, "--right": None}
        rest = args[2:]
        snap = "--no-snap" not in rest
        rest = [a for a in rest if a != "--no-snap"]
        while rest:
            if len(rest) < 2 or rest[0] not in opts:
                sys.exit(__doc__)
            opts[rest[0]] = rest[1]
            rest = rest[2:]
        fit(args[1], opts["--twist"], opts["--away"], opts["--right"], snap)
    elif len(args) == 2 and args[0] == "status":
        status(args[1])
    elif args == ["selftest"]:
        selftest()
    else:
        print(__doc__)
        sys.exit(1)


if __name__ == "__main__":
    main()
