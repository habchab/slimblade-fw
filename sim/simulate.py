#!/usr/bin/env python3
"""
simulate.py - Does 3-D rotation from two ADNS-7550 sensors work, and how well?

Runs a set of numerical experiments using only the Python standard library:

  1. Observability - how many counts per degree each rotation axis
     produces, for different sensor elevations.
  2. Accuracy      - estimated vs true rotation for realistic gestures,
     including integer counts, the sensor's frame rate, tracking noise
     and resolution (scale) errors.
  3. Calibration   - recovering the sensor elevation and scale mismatch
     from ordinary use, using the redundant 4th measurement.
  4. Cross-talk    - spurious scrolling while pointing and vice versa,
     with and without intent gating.
  5. Smoothness    - legacy wheel notches vs high-resolution scrolling.

Usage:   python3 sim/simulate.py            (about 10-20 s)
The numbers are written to stdout; docs/simulation.md discusses them.
"""

import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from geometry import (Estimator, Sensor, BALL_RADIUS_MM, SENSOR_CPI,  # noqa: E402
                      measurement_matrix, transpose, matmul, sym_eigenvalues,
                      counts_per_radian, nominal_sensors, norm, cross, scale)
from frame_sync import FrameSync, FrameSyncConfig                    # noqa: E402
from motion import (MotionConfig, MotionProcessor, GATING_FREE,      # noqa: E402
                    GATING_LOCK, WHEEL_HIRES_PER_DETENT)

RNG = random.Random(2026)

SUBSTEPS_PER_MS = 10        # physics resolution: 0.1 ms
READ_PERIOD_MS = 1          # MCU polls the sensors once per USB frame
FRAME_PERIOD_MS = 2.5       # sensor motion update period seen in the 2020 study
TRACKING_NOISE = 0.02       # 2 % random per-frame tracking error
DEG = math.pi / 180.0


# ---------------------------------------------------------------------------
# Gesture generation
# ---------------------------------------------------------------------------

def min_jerk_rate(t, duration, angle):
    """Angular rate (rad/s) of a minimum-jerk move of `angle` rad."""
    if t < 0 or t > duration:
        return 0.0
    tau = t / duration
    return angle / duration * (30 * tau**2 - 60 * tau**3 + 30 * tau**4)


def make_gesture(kind, rng=RNG):
    """Return (axis, angle_rad, duration_s) for a 'point' or 'twist' gesture.

    'point': roll about a random horizontal axis, with a little unintended
             twist (sigma 8 % of the motion).
    'twist': spin about z, with unintended roll (sigma 20 % per axis) since
             fingers on the side of a ball also push it.
    """
    if kind == "point":
        phi = rng.uniform(0, 2 * math.pi)
        axis = [math.cos(phi), math.sin(phi), rng.gauss(0, 0.08)]
        angle = rng.uniform(5, 60) * DEG
        duration = rng.uniform(0.15, 0.5)
    elif kind == "twist":
        axis = [rng.gauss(0, 0.2), rng.gauss(0, 0.2), rng.choice([-1, 1])]
        angle = rng.uniform(10, 90) * DEG
        duration = rng.uniform(0.2, 0.8)
    else:
        raise ValueError(kind)
    length = norm(axis)
    return [a / length for a in axis], angle, duration


# ---------------------------------------------------------------------------
# Sensor + MCU pipeline
# ---------------------------------------------------------------------------

class SensorSim:
    """
    One ADNS-7550 as seen by the MCU.

    Internally the sensor tracks the surface continuously, updates its
    motion registers once per frame, and keeps sub-count remainders (it
    reports differences of a quantised cumulative position, so counts are
    never lost - only delayed by up to one count).  Reading the registers
    returns everything accumulated since the previous read.
    """

    def __init__(self, sensor, ball_radius_mm, cpi, frame_ms, noise, rng):
        n, ax, ay = sensor.basis()
        k = counts_per_radian(ball_radius_mm, cpi) * sensor.scale
        self.row_x = scale(cross(n, ax), k)
        self.row_y = scale(cross(n, ay), k)
        self.frame_ms = frame_ms
        self.noise = noise
        self.rng = rng
        self.surface = [0.0, 0.0]      # true motion within the current frame
        self.position = [0.0, 0.0]     # sensor's internal cumulative position
        self.reported = [0, 0]         # integer position already reported
        self.register = [0, 0]         # Delta_X / Delta_Y registers
        self.next_frame = frame_ms * rng.random()   # sensors are not in sync

    def advance(self, theta_step, t_ms):
        """Ball rotated by `theta_step` (rad) during a substep ending at t_ms."""
        self.surface[0] += sum(r * w for r, w in zip(self.row_x, theta_step))
        self.surface[1] += sum(r * w for r, w in zip(self.row_y, theta_step))
        if t_ms >= self.next_frame:
            self.next_frame += self.frame_ms
            for i in range(2):
                measured = self.surface[i] * (1 + self.rng.gauss(0, self.noise))
                self.position[i] += measured
                whole = math.floor(self.position[i] + 0.5)
                self.register[i] += whole - self.reported[i]
                self.reported[i] = whole
                self.surface[i] = 0.0

    def read(self):
        """Motion burst read: returns and clears the delta registers."""
        out = self.register
        self.register = [0, 0]
        return out


def run_gesture(axis, angle, duration, true_sensors, estimator, processor=None,
                frame_ms=FRAME_PERIOD_MS, noise=TRACKING_NOISE, rng=RNG,
                tail_ms=200, log=None, constant_rate=False):
    """
    Simulate one gesture end to end.

    Returns a dict with the true and estimated cumulative rotation, the
    per-millisecond estimate error, the redundant-equation residuals and
    the summed HID outputs.
    """
    sims = [SensorSim(s, BALL_RADIUS_MM, SENSOR_CPI, frame_ms, noise, rng)
            for s in true_sensors]
    total_ms = int(duration * 1000) + tail_ms
    dt = 1e-3 / SUBSTEPS_PER_MS
    true_total = [0.0, 0.0, 0.0]
    est_total = [0.0, 0.0, 0.0]
    out_total = [0, 0, 0]
    residuals = []
    wheel_events = []
    first_pointer_ms = None

    for ms in range(total_ms):
        for sub in range(SUBSTEPS_PER_MS):
            t = (ms * SUBSTEPS_PER_MS + sub + 0.5) * dt
            if constant_rate:
                rate = angle / duration if t <= duration else 0.0
            else:
                rate = min_jerk_rate(t, duration, angle)
            step = [a * rate * dt for a in axis]
            true_total = [a + b for a, b in zip(true_total, step)]
            for s in sims:
                s.advance(step, t * 1000)

        counts = sims[0].read() + sims[1].read()
        theta, residual = estimator.estimate(counts)
        est_total = [a + b for a, b in zip(est_total, theta)]
        if any(counts):
            residuals.append(residual)
        if processor is not None:
            dx, dy, wheel = processor.update(theta, READ_PERIOD_MS)
            out_total = [out_total[0] + dx, out_total[1] + dy, out_total[2] + wheel]
            if wheel:
                wheel_events.append((ms, wheel))
            if (dx or dy) and first_pointer_ms is None:
                first_pointer_ms = ms
        if log is not None:
            log.append((ms, true_total[:], est_total[:]))

    return {
        "true": true_total,
        "est": est_total,
        "out": out_total,
        "residuals": residuals,
        "wheel_events": wheel_events,
        "first_pointer_ms": first_pointer_ms,
    }


# ---------------------------------------------------------------------------
# Experiments
# ---------------------------------------------------------------------------

def header(title):
    print()
    print("=" * 78)
    print(title)
    print("=" * 78)


def exp_observability():
    header("1. Observability vs sensor elevation (both sensors, R = %.1f mm, %d cpi)"
           % (BALL_RADIUS_MM, SENSOR_CPI))
    print("Counts produced per degree of rotation about each axis (summed over the\n"
          "4 sensor channels, root-sum-square), and the singular values of M.\n"
          "A small singular value means that direction of rotation is poorly seen.\n")
    print("  elev | cnt/deg  x     y     z   |  sigma_min  sigma_max  cond")
    for elev in (0, -15, -30, -45, -60, -75):
        m = measurement_matrix(nominal_sensors(elev), BALL_RADIUS_MM, SENSOR_CPI)
        cols = transpose(m)
        per_deg = [norm(c) * DEG for c in cols]
        eig = sym_eigenvalues(matmul(transpose(m), m))
        smin, smax = math.sqrt(max(eig[0], 0)) * DEG, math.sqrt(eig[-1]) * DEG
        print("  %4d | %5.1f %5.1f %5.1f      |  %7.2f    %7.2f  %6.2f"
              % (elev, *per_deg, smin, smax, smax / smin if smin else float("inf")))
    k = counts_per_radian(BALL_RADIUS_MM, SENSOR_CPI)
    print("\nOne sensor on a great circle: %.1f counts/deg = %.4f deg/count."
          % (k * DEG, 1 / (k * DEG)))
    print("Twist-to-scroll is seen with a lever of R*cos(elev): at -45 deg that is\n"
          "%.1f counts/deg per sensor, i.e. ~%.0f counts for a 15 deg scroll notch."
          % (k * DEG * math.cos(45 * DEG), 15 * k * DEG * math.cos(45 * DEG)))


def exp_accuracy():
    header("2. Accuracy of the 3-D estimate for realistic gestures")
    print("Each row: 200 random gestures.  Error = |estimated - true| cumulative\n"
          "rotation at the end of the gesture, as a fraction of the gesture angle,\n"
          "and the worst absolute error.  Integer counts, %.1f ms sensor frames and\n"
          "%.0f%% tracking noise are always on.\n" % (FRAME_PERIOD_MS, TRACKING_NOISE * 100))

    cases = [
        ("ideal geometry, perfect scale", nominal_sensors(-45), nominal_sensors(-45)),
        ("sensor B 8% low resolution",
         [Sensor(90, -45), Sensor(180, -45, scale=0.92)], nominal_sensors(-45)),
        ("elevation really -40 (assumed -45)", nominal_sensors(-40), nominal_sensors(-45)),
    ]
    print("  %-36s %-6s  %8s  %8s  %8s" % ("case", "kind", "mean err", "p95 err", "max deg"))
    for name, true_s, assumed_s in cases:
        est = Estimator(assumed_s, BALL_RADIUS_MM, SENSOR_CPI)
        for kind in ("point", "twist"):
            errs, abs_errs = [], []
            for _ in range(200):
                axis, angle, dur = make_gesture(kind)
                r = run_gesture(axis, angle, dur, true_s, est, tail_ms=20)
                e = norm([a - b for a, b in zip(r["est"], r["true"])])
                errs.append(e / angle)
                abs_errs.append(e / DEG)
            errs.sort()
            print("  %-36s %-6s  %7.2f%%  %7.2f%%  %8.3f"
                  % (name, kind, 100 * sum(errs) / len(errs),
                     100 * errs[int(0.95 * len(errs))], max(abs_errs)))


def exp_resolution_limit():
    header("2b. Slow-motion resolution (quantisation limit)")
    print("A very slow twist of 2 deg/s for 1 s, sampled every 1 ms.  Most 1-ms\n"
          "samples contain 0 or 1 counts; the estimator still integrates to the\n"
          "right total because the sensor keeps its sub-count remainder.\n")
    est = Estimator(nominal_sensors(-45), BALL_RADIUS_MM, SENSOR_CPI)
    log = []
    r = run_gesture([0, 0, 1], 2 * DEG, 1.0, nominal_sensors(-45), est,
                    noise=0.0, tail_ms=50, log=log)
    worst = max(abs(e[2] - t[2]) for _, t, e in log) / DEG
    print("  true total %.4f deg, estimated %.4f deg, worst lag during motion %.4f deg"
          % (r["true"][2] / DEG, r["est"][2] / DEG, worst))


def fit_geometry(samples, elevations, scales):
    """
    Grid-search the (elevation, scale_B) pair whose consistency vector best
    annihilates the recorded counts.  Cost = mean squared residual divided
    by mean squared count (scale-free).
    """
    energy = sum(sum(c * c for c in s) for s in samples) / len(samples)
    best = None
    for elev in elevations:
        for sb in scales:
            est = Estimator([Sensor(90, elev), Sensor(180, elev, scale=sb)],
                            BALL_RADIUS_MM, SENSOR_CPI)
            cost = sum((sum(u * c for u, c in zip(est.u, s))) ** 2 for s in samples)
            cost /= len(samples) * energy
            if best is None or cost < best[0]:
                best = (cost, elev, sb)
    return best


def exp_calibration():
    header("3. Self-calibration from the redundant measurement")
    true_elev, true_sb = -41.0, 0.92
    print("Truth: elevation %.1f deg, sensor B scale %.2f.  Record the raw counts of\n"
          "60 ordinary gestures (mixed pointing and twisting), then search for the\n"
          "geometry that makes the 4th equation consistent.\n" % (true_elev, true_sb))
    true_s = [Sensor(90, true_elev), Sensor(180, true_elev, scale=true_sb)]
    sims = [SensorSim(s, BALL_RADIUS_MM, SENSOR_CPI, FRAME_PERIOD_MS, TRACKING_NOISE, RNG)
            for s in true_s]
    samples = []
    for g in range(60):
        axis, angle, dur = make_gesture("twist" if g % 3 == 0 else "point")
        dt = 1e-3 / SUBSTEPS_PER_MS
        window = [0, 0, 0, 0]
        for ms in range(int(dur * 1000)):
            for sub in range(SUBSTEPS_PER_MS):
                t = (ms * SUBSTEPS_PER_MS + sub + 0.5) * dt
                step = [a * min_jerk_rate(t, dur, angle) * dt for a in axis]
                for s in sims:
                    s.advance(step, t * 1000 + g * 1e4)
            c = sims[0].read() + sims[1].read()
            window = [w + x for w, x in zip(window, c)]
            if ms % 10 == 9:              # 10-ms windows: less quantisation noise
                if any(window):
                    samples.append(window)
                window = [0, 0, 0, 0]

    coarse = fit_geometry(samples, [e * 1.0 for e in range(-60, -19, 2)],
                          [0.80 + 0.02 * i for i in range(21)])
    fine = fit_geometry(samples,
                        [coarse[1] + 0.25 * i for i in range(-8, 9)],
                        [coarse[2] + 0.005 * i for i in range(-8, 9)])
    print("  %d samples.  Coarse fit: elev %.1f, scale_B %.3f" % (len(samples), coarse[1], coarse[2]))
    print("  Fine fit  : elev %.2f deg, scale_B %.3f  (normalised cost %.2e)"
          % (fine[1], fine[2], fine[0]))
    nominal = Estimator(nominal_sensors(-45), BALL_RADIUS_MM, SENSOR_CPI)
    print("  Residual RMS with nominal geometry : %.2f counts / 10 ms"
          % math.sqrt(sum(sum(u * c for u, c in zip(nominal.u, s)) ** 2 for s in samples) / len(samples)))
    fitted = Estimator([Sensor(90, fine[1]), Sensor(180, fine[1], scale=fine[2])],
                       BALL_RADIUS_MM, SENSOR_CPI)
    print("  Residual RMS with fitted geometry  : %.2f counts / 10 ms"
          % math.sqrt(sum(sum(u * c for u, c in zip(fitted.u, s)) ** 2 for s in samples) / len(samples)))
    print("  Note: the common scale of both sensors is NOT observable this way (it\n"
          "  only changes overall speed, which the user tunes anyway).")


def exp_crosstalk():
    header("4. Cross-talk: unwanted scroll while pointing, unwanted pointer while twisting")
    print("100 gestures of each kind with realistic human imperfection (see\n"
          "make_gesture).  Scroll is in wheel notches (15 deg twist = 1 notch),\n"
          "pointer in counts at 1000 cpi of ball-surface travel.  'start' is\n"
          "the mean time from the start of a pointing gesture to the first\n"
          "pointer output (minimum-jerk moves start slowly, so even free mode\n"
          "needs a few ms to reach the first whole count).\n"
          "  lock     = hold everything until the decision (GATING_POINTER_FIRST 0)\n"
          "  lock+pf  = pointer-first, the default (GATING_POINTER_FIRST 1)\n")
    est = Estimator(nominal_sensors(-45), BALL_RADIUS_MM, SENSOR_CPI)
    print("  %-8s %-7s %22s %24s %10s %8s"
          % ("gating", "kind", "intended output (mean)", "unintended output (mean)",
             "misclass.", "start"))
    modes = [("free", dict(gating=GATING_FREE)),
             ("lock", dict(gating=GATING_LOCK, pointer_first=False)),
             ("lock+pf", dict(gating=GATING_LOCK, pointer_first=True))]
    gestures = {kind: [make_gesture(kind) for _ in range(100)] for kind in ("point", "twist")}
    for gating, options in modes:
        for kind in ("point", "twist"):
            intended, unintended, wrong, start = 0.0, 0.0, 0, 0.0
            for axis, angle, dur in gestures[kind]:
                proc = MotionProcessor(MotionConfig(**options))
                r = run_gesture(axis, angle, dur, nominal_sensors(-45), est, processor=proc)
                if kind == "point" and r["first_pointer_ms"] is not None:
                    start += r["first_pointer_ms"]
                ptr = math.hypot(r["out"][0], r["out"][1])
                notches = abs(r["out"][2]) / WHEEL_HIRES_PER_DETENT
                if kind == "point":
                    intended += ptr
                    unintended += notches
                    wrong += notches > 0.5
                else:
                    intended += notches
                    unintended += ptr
                    wrong += ptr > 50
            if kind == "point":
                print("  %-8s %-7s %15.0f counts %17.2f notches %9d%% %5.1f ms"
                      % (gating, kind, intended / 100, unintended / 100, wrong, start / 100))
            else:
                print("  %-8s %-7s %14.2f notches %18.0f counts %9d%%"
                      % (gating, kind, intended / 100, unintended / 100, wrong))


def exp_smoothness():
    header("5. Scroll smoothness: legacy notches vs high-resolution wheel")
    print("A steady 30 deg/s twist for 2 s (2 notches/s).  'Events' are USB\n"
          "reports carrying a non-zero wheel value.\n")
    est = Estimator(nominal_sensors(-45), BALL_RADIUS_MM, SENSOR_CPI)
    proc = MotionProcessor(MotionConfig(gating=GATING_LOCK))
    r = run_gesture([0, 0, -1], 60 * DEG, 2.0, nominal_sensors(-45), est,
                    processor=proc, tail_ms=0, constant_rate=True)
    events = [(ms, w) for ms, w in r["wheel_events"] if 500 <= ms < 1500]
    hires_gaps = [b[0] - a[0] for a, b in zip(events, events[1:])]
    total = sum(w for _, w in events)
    carry, legacy_all = 0, []
    for ms, w in r["wheel_events"]:
        carry += w
        whole = int(carry / WHEEL_HIRES_PER_DETENT)
        if whole:
            carry -= whole * WHEEL_HIRES_PER_DETENT
            legacy_all.append(ms)
    legacy_events = [ms for ms in legacy_all if 500 <= ms < 1500]
    # Gaps over the whole twist: with only ~2 notches per second the middle
    # second alone may hold a single notch.
    legacy_gaps = [b - a for a, b in zip(legacy_all, legacy_all[1:])]
    print("  middle second of the twist:")
    print("    high-res : %4d events, mean step %.1f/120 notch, max gap %d ms"
          % (len(events), abs(total) / max(len(events), 1), max(hires_gaps or [0])))
    print("    legacy   : %4d events, step 1 notch,          max gap %d ms (whole twist)"
          % (len(legacy_events), max(legacy_gaps or [0])))
    print("  With the resolution multiplier the host gets a scroll update every few\n"
          "  ms instead of a jump every few hundred ms - that is the 'smooth' part.")


def simulate_report_timing(scheme, poll_phase_us, frames=20000, drift_ppm=100.0,
                           jitter_us=10.0, rng=None):
    """
    Data age at the moment the host collects each report.

    Host: SOF every 1000 us; polls our endpoint at poll_phase_us (+/- jitter)
    into each frame.  The ball moves all the time, so every sensor read has
    new data.  'age' = poll time - time of the newest sensor read in the
    report.  Both schemes see the same host.

      'tick' - the original loop: own 1 ms SysTick (crystal off by
               drift_ppm from the host), sensors read one after the other
               with HAL calls (~160 us), then the endpoint armed if free.
      'sync' - frame_sync: read both sensors at once (~75-80 us), at the
               moment frame_sync picks after each SOF.

    Returns (mean age, 99th percentile, max, fraction of polls with no
    report, FrameSync or None).
    """
    rng = rng or random.Random(1)
    FIFO_US = 3          # arm -> data in the TX FIFO (USB interrupt)
    DATAIN_US = 12       # poll -> DataIn interrupt (packet + handshake)
    polls = [1000 * j + poll_phase_us + rng.uniform(-jitter_us, jitter_us)
             for j in range(frames + 10)]   # the tick loop may run ahead
    ages = []
    state = {"busy": False, "read": 0.0, "armed": 0.0, "i": 0, "empty": 0}
    fs = FrameSync(FrameSyncConfig()) if scheme == "sync" else None

    def polls_until(t):
        while polls[state["i"]] < t:
            p = polls[state["i"]]
            state["i"] += 1
            if state["busy"] and state["armed"] + FIFO_US < p:
                ages.append(p - state["read"])
                state["busy"] = False
                if fs:
                    seen = p + DATAIN_US
                    fs.report_collected(seen - 1000 * math.floor(seen / 1000),
                                        seen - state["armed"])
            else:
                state["empty"] += 1

    tick_period = 1000.0 * (1 + drift_ppm * 1e-6)
    tick = rng.uniform(0, 1000)
    for k in range(frames):
        if scheme == "tick":
            read = tick
            tick += tick_period
            work = 160 + rng.uniform(0, 5)
        else:
            polls_until(1000 * k)
            read = 1000 * k + fs.start_us()
            work = 75 + rng.uniform(0, 5)
        polls_until(read + work)
        if fs:
            fs.work_done(work)
        if not state["busy"]:
            state.update(busy=True, read=read, armed=read + work)
    ages = ages[len(ages) // 10:]                  # skip the settling time
    ages.sort()
    return (sum(ages) / len(ages), ages[int(0.99 * len(ages))], ages[-1],
            state["empty"] / frames, fs)


def exp_report_timing():
    header("6. Report latency: free-running 1 ms loop vs reads locked to the host's poll")
    print("Age of the sensor data when the host collects the report (lower is\n"
          "better), for three hosts that poll early, mid-frame and late.  20 s of\n"
          "continuous motion; host poll jitter +/-10 us; our crystal 100 ppm off\n"
          "from the host's.  The sensor's own frame time comes on top of both.\n")
    print("  %-6s %-10s %9s %9s %9s %12s %8s %8s"
          % ("scheme", "host poll", "mean age", "99 %", "max", "empty polls", "missed", "guard"))
    for phase in (50, 500, 950):
        for scheme in ("tick", "sync"):
            mean, p99, worst, empty, fs = simulate_report_timing(scheme, phase)
            guard = "%d us" % fs.guard_us if fs else "-"
            missed = "%.2f%%" % (100 * fs.misses / max(1, fs.hits + fs.misses)) if fs else "-"
            print("  %-6s %4d us    %6.0f us %6.0f us %6.0f us %11.1f%% %8s %8s"
                  % (scheme, phase, mean, p99, worst, 100 * empty, missed, guard))
    print("  'empty polls' are frames where the host got nothing although the\n"
          "  ball was moving: the 1 ms tick and the USB frame drift past each\n"
          "  other, so now and then two reads land in one frame and none in the\n"
          "  next (visible as micro-stutter).  Locked reads never do that.\n"
          "  'missed' reports came too late for their poll and went out one frame\n"
          "  later; each miss widens the guard.  The first 2 s (guard settling\n"
          "  from 150 us) are excluded from the ages.")


def main():
    print("SlimBlade dual-sensor rotation simulation")
    print("ball radius %.1f mm, %d cpi, read every %d ms, sensor frame %.1f ms"
          % (BALL_RADIUS_MM, SENSOR_CPI, READ_PERIOD_MS, FRAME_PERIOD_MS))
    exp_observability()
    exp_accuracy()
    exp_resolution_limit()
    exp_calibration()
    exp_crosstalk()
    exp_smoothness()
    exp_report_timing()


if __name__ == "__main__":
    main()
