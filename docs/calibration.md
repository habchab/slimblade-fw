# Calibrating the sensor geometry

The geometry values in `src/config.h` (elevation, roll, mirror, scale) are
placeholders. You can find them without measuring anything mechanically:
the redundant fourth sensor channel tells you when they are wrong. See
[math.md](math.md).

1. **Build and flash in raw mode.**

       make clean
       make RAW_SENSOR_REPORT=1
       make flash        # or: make dfu

   The trackball now sends raw counts: X = A_x, Y = A_y, wheel = B_x,
   pan = B_y. The cursor will misbehave, which is expected.

2. **Record** about 30 s of varied motion: roll in all directions, and
   twist both ways.

       ls /dev/hidraw*                              # find the device
       python3 sim/calibrate.py record /dev/hidrawN counts.csv

   You may need read permission on the node, e.g.
   `sudo chmod a+r /dev/hidrawN` for a one-off.

3. **Fit.**

       python3 sim/calibrate.py fit counts.csv

   Paste the printed `#define`s into `src/config.h`.

4. **Rebuild normally** (`make clean && make && make flash`) and check the
   directions:
   * The residual cannot tell the fitted orientation apart from its
     "everything flipped" twin, where both rolls are +180°. If rolling
     right moves the pointer left **and** up/down **and** scroll are all
     reversed, add 180 to both `SENSOR_*_ROLL_DEG`.
   * If only one axis is reversed, set `POINTER_INVERT_X/Y` or
     `SCROLL_INVERT` to taste.
   * Adjust `POINTER_CPI` and `SCROLL_DEG_PER_NOTCH` for speed.

5. **Tune gating** if scrolling starts too eagerly or too reluctantly:
   * `GATING_SCROLL_RATIO`: higher means a twist must be purer to count
     as a scroll.
   * `GATING_DECIDE_ANGLE_DEG`: how much motion is collected before
     deciding.
   * `GATING_RELEASE_MS`: how long the ball must be still before a new
     decision.
