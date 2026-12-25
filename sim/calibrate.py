#!/usr/bin/env python3
"""
calibrate.py - Find the real sensor geometry from recorded raw counts.

Step 1: build and flash the firmware in raw mode
            make clean && make RAW_SENSOR_REPORT=1 && make flash
        In this mode the HID report carries the raw sensor counts:
        X = A_x, Y = A_y, wheel = B_x, pan = B_y.

Step 2: record about 30 s of varied motion (roll in every direction,
        twist both ways).  Find the device with `ls /dev/hidraw*` and
        `cat /sys/class/hidraw/hidraw*/device/uevent`.
            python3 sim/calibrate.py record /dev/hidraw3 counts.csv
        (Ctrl-C to stop.  Needs read access to the hidraw node.)

Step 3: fit
            python3 sim/calibrate.py fit counts.csv
        and copy the printed values into src/config.h.

How the fit works: for any rigid rotation, the four counts satisfy one
linear equation  u . counts = 0  (see geometry.consistency_vector).  The
geometry that makes this residual smallest over all recorded samples is
the real one.  First every sensor orientation (roll 0/90/180/270, mirrored
or not) is tried, then elevation and sensor B's relative scale are refined.

What the fit cannot tell you: the overall sign of each axis as the user
sees it (flipping everything at once gives the same residual) and the
common scale of both sensors.  Fix those with POINTER_INVERT_X/Y,
SCROLL_INVERT and POINTER_CPI after flashing the normal firmware.
"""

import csv
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from geometry import Estimator, Sensor, BALL_RADIUS_MM, SENSOR_CPI  # noqa: E402

REPORT_ID_MOUSE = 1
REPORT_SIZE = 10            # id, buttons, 4 x int16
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
                ax, ay, bx, by = struct.unpack_from("<hhhh", report, 2)
                writer.writerow([ax, ay, bx, by])
                rows += 1
        except KeyboardInterrupt:
            pass
    print("\n%d reports written to %s" % (rows, out_path))


def load_samples(path):
    """Sum consecutive reports into windows to reduce quantisation noise."""
    samples, window, n = [], [0, 0, 0, 0], 0
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            window = [w + int(row[k]) for w, k in zip(window, ("A_x", "A_y", "B_x", "B_y"))]
            n += 1
            if n == WINDOW:
                if any(window):
                    samples.append(window)
                window, n = [0, 0, 0, 0], 0
    return samples


def cost(samples, sensors):
    """Mean squared residual, relative to the mean squared count."""
    est = Estimator(sensors, BALL_RADIUS_MM, SENSOR_CPI)
    energy = sum(sum(c * c for c in s) for s in samples)
    resid = sum(sum(u * c for u, c in zip(est.u, s)) ** 2 for s in samples)
    return resid / energy


def make_sensors(elev, roll_a, mirror_a, roll_b, mirror_b, scale_b):
    return [Sensor(90, elev, roll_a, mirror_a, 1.0),
            Sensor(180, elev, roll_b, mirror_b, scale_b)]


def fit(path):
    samples = load_samples(path)
    if len(samples) < 200:
        sys.exit("Only %d samples with motion; record longer." % len(samples))
    print("%d samples" % len(samples))

    # 1. Orientation: which way is each sensor turned / mirrored?
    orientations = [(r, m) for r in (0, 90, 180, 270) for m in (False, True)]
    results = []
    for ra, ma in orientations:
        for rb, mb in orientations:
            results.append((cost(samples, make_sensors(-45, ra, ma, rb, mb, 1.0)), ra, ma, rb, mb))
    results.sort()
    print("\nBest orientations (relative cost; lower is better):")
    for c, ra, ma, rb, mb in results[:4]:
        print("  A roll %3d mirror %d | B roll %3d mirror %d   cost %.2e" % (ra, ma, rb, mb, c))
    _, ra, ma, rb, mb = results[0]

    # 2. Elevation (shared) and sensor B scale: coarse then fine grid.
    def search(elevs, scales):
        return min((cost(samples, make_sensors(e, ra, ma, rb, mb, s)), e, s)
                   for e in elevs for s in scales)
    c, e, s = search(range(-75, 1, 3), [0.7 + 0.03 * i for i in range(21)])
    c, e, s = search([e + 0.25 * i for i in range(-12, 13)],
                     [s + 0.005 * i for i in range(-6, 7)])

    print("\nFitted: elevation %.2f deg, sensor B scale %.3f, cost %.2e" % (e, s, c))
    print("\nPaste into src/config.h:")
    print("#define SENSOR_A_ELEVATION_DEG  %7.2ff" % e)
    print("#define SENSOR_A_ROLL_DEG       %7.1ff" % ra)
    print("#define SENSOR_A_MIRROR         %d" % ma)
    print("#define SENSOR_A_SCALE             1.0f")
    print("#define SENSOR_B_ELEVATION_DEG  %7.2ff" % e)
    print("#define SENSOR_B_ROLL_DEG       %7.1ff" % rb)
    print("#define SENSOR_B_MIRROR         %d" % mb)
    print("#define SENSOR_B_SCALE          %7.3ff" % s)


def main():
    if len(sys.argv) == 4 and sys.argv[1] == "record":
        record(sys.argv[2], sys.argv[3])
    elif len(sys.argv) == 3 and sys.argv[1] == "fit":
        fit(sys.argv[2])
    else:
        print(__doc__)
        sys.exit(1)


if __name__ == "__main__":
    main()
