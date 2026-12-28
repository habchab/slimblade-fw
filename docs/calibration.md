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
   pan = B_y. The cursor will misbehave, which is expected. Each report
   also carries a vendor-defined status byte (ignored by the host's mouse
   driver), and a report is sent every frame. Both sensors are read every
   frame, whatever their MOTION pins say.

   Find the device: the hidraw node whose `HID_PHYS` ends in `/input0`
   (with the `3d_mouse` branch there is a second one, `/input1`, the 3-D
   interface, which is silent in raw mode):

       grep -H HID_PHYS /sys/class/hidraw/hidraw*/device/uevent

   Check that both sensors work, rolling the ball:

       python3 sim/calibrate.py status /dev/hidrawN

   Per sensor it shows how often each status bit was set:

   | bit | meaning | while rolling, expect |
   |---|---|---|
   | `init_ok` | sensor answered at start-up | 100% |
   | `pin_low` | MOTION pin was low before the read | > 0% |
   | `mot` | Motion register's MOT bit was set | > 0% |
   | `fault` | laser fault, `LP_VALID` clear, or overflow (counts dropped) | 0% |

   `mot` without `pin_low` means the MOTION pin is wrong or not wired:
   in the normal build that sensor would never be read. No `mot` and no
   counts while rolling means the sensor sees nothing (focus, ball,
   laser current). `fault` set means the counts are being thrown away.

2. **Record**, each motion into its own file. You may need read
   permission on the node, e.g. `sudo chmod a+r /dev/hidrawN` for a
   one-off. Stop each recording with Ctrl-C.

   | file | motion | length |
   |---|---|---|
   | `free.csv` | anything: roll in all directions, twist both ways | ~30 s |
   | `twist.csv` | **counter-clockwise twists only**, seen from above, fingers sliding along the ring around the ball. Lift them to go back; never twist clockwise. | ~15 s |
   | `away.csv` | roll the top of the ball **away** from you only, in strokes | ~10 s |
   | `right.csv` | roll the top of the ball to the **right** only, in strokes | ~10 s |

       python3 sim/calibrate.py record /dev/hidrawN free.csv     # and so on

   Record **both** `away` and `right`. Free motion and the twist leave
   two mirror-image layouts with exactly the same cost (sensor B 90°
   counter-clockwise or clockwise of A, seen from above), and one roll
   direction cannot tell them apart either; two can. On the real
   trackball this mattered: B is clockwise of A, the opposite of the
   original guess.

3. **Fit.**

       python3 sim/calibrate.py fit free.csv --twist twist.csv \
                                --away away.csv --right right.csv

   Paste the printed `#define`s into `src/config.h`. What each recording
   pins down:
   * **free**: the consistency residual (see [math.md](math.md)). On its
     own it cannot tell the real geometry from its mirror images.
   * **twist**: the ring makes this a rotation about the vertical axis,
     in a known direction. The counts then point along each sensor's
     view of that twist, which gives its roll directly, sensor B's scale
     relative to A, and the sign. The four mirror combinations are tried;
     the free motion picks one. A warning is printed if two are close.
   * **away/right**: with only free and twist, the result can still be
     turned as a whole about the vertical axis, or be the mirror image
     described above. For every layout the free motion allows, the fit
     finds the turn that points the rolls the right way and scores how
     well both rolls then fit; the best wins, and the turn is added to
     both `SENSOR_*_AZIMUTH_DEG`. The fit prints how far off each
     recording was before and after: a few degrees is hand wobble. If
     the two disagree by a lot, the fit says so.
   * **snap**: the strokes are done by hand, so the turn is then rounded
     to put the sensors exactly on the x/y axes (if within 10°). A roll
     that only one sensor sees (about an axis through the other) then
     moves the pointer exactly horizontally or vertically, instead of a
     degree or so off. `--no-snap` keeps the measured turn.

   What it cannot find: the common scale of both sensors (`POINTER_CPI`
   takes care of it), and the angle between the sensors around the ball,
   which is assumed to be 90° (either way round). Elevation is searched below the equator
   only: a sensor reflected through the ball's centre sees the same
   counts, so above or below cannot be measured.

   `python3 sim/calibrate.py selftest` runs the fit on synthetic
   recordings from a known, deliberately odd geometry.

   Without `--twist`, the old free-motion-only fit runs (rolls in 90°
   steps). Its result may be the "everything flipped" twin, with both
   rolls off by 180°; if rolling right moves the pointer left **and**
   up/down **and** scroll are all reversed, add 180 to both
   `SENSOR_*_ROLL_DEG`.

4. **Rebuild normally** (`make clean && make && make flash`) and check the
   directions. With the guided fit, `POINTER_INVERT_X/Y` and
   `SCROLL_INVERT` should stay at 0. Adjust `POINTER_CPI` and
   `SCROLL_DEG_PER_NOTCH` for speed.

5. **Tune gating** if scrolling starts too eagerly or too reluctantly:
   * `GATING_SCROLL_RATIO`: higher means a twist must be purer to count
     as a scroll.
   * `GATING_DECIDE_ANGLE_DEG`: how much motion is collected before
     deciding.
   * `GATING_RELEASE_MS`: how long the ball must be still before a new
     decision.
