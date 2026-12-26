# Simulation results

`python3 sim/simulate.py` (or `make sim`) needs only the Python standard
library. The full output is in [simulation-output.txt](simulation-output.txt).

## What is modelled

* **Geometry**: 55 mm ball; sensors at the far side and the left side, 45°
  below the equator. The elevation is a placeholder until it is measured.
* **ADNS-7550**: 2000 cpi with integer counts. The sensor keeps a sub-count
  remainder, so counts are delayed but never lost. Registers update once
  per 2.5 ms frame, the rate seen in the 2020 study. The two sensors' frames
  are not synchronised. Each frame has 2% random tracking error.
* **MCU**: reads both sensors every 1 ms, matching the 1000 Hz USB report
  rate. Experiment 6 models the timing within the millisecond (host poll
  phase, jitter, clock drift).
* **Hand**: minimum-jerk movements. Pointing includes ~8% unintended twist;
  twisting includes ~20% unintended roll per axis.

## Findings

1. **Resolution is plentiful.** One count is 0.026° of ball rotation. A
   15° scroll notch is about 400 counts, so each 1/120-notch
   high-resolution step is about 3 counts. A 2°/s crawl integrates
   correctly.

2. **The 3-D estimate is accurate if the geometry is right.** With correct
   constants, the end-of-gesture error is 0.1–0.2% (mean), limited by the
   2% tracking noise.

3. **Geometry/scale errors matter.** An 8% resolution mismatch between the
   sensors, or a 5° elevation error, gives 5–8% error and cross-coupling
   between axes. This is the main thing to get right on real hardware.

4. **The redundant equation fixes it.** Fitting elevation and relative
   scale to minimise the residual recovers both exactly from ~60 ordinary
   gestures (−41.00°, 0.920). The residual drops from 2.4 to 0.44
   counts/10 ms. `sim/calibrate.py` does the same with real recorded data.
   On synthetic data it recovers −38.00° / 0.900 and the sensor
   orientations.

5. **Intent gating is needed for twist-to-scroll.** Without it, 91% of
   twists also move the pointer, by about 230 counts on average. With
   gating, 0% of twists move the pointer and 0% of pointing gestures
   scroll; nothing intended is lost.
   * Holding everything until the decision delays the first pointer
     movement by ~25 ms (47 ms vs 21 ms).
   * Pointer-first gating (the default) passes motion that looks like
     pointing at once. It starts as fast as no gating (21.5 ms) and still
     leaks nothing during twists.

6. **High-resolution scrolling is what makes it smooth.** At a steady
   30°/s twist:
   * high-res: a scroll update every ~4 ms (worst gap 5 ms, set by the
     sensor frame rate);
   * legacy notch scrolling: one jump every 500 ms.

7. **Locking the read to the host's poll cuts latency ~6×.**
   * A free-running 1 ms loop delivers data 640–700 µs old on average,
     and up to 1.2 ms. It also leaves 0.4% of frames empty while the ball
     moves (micro-stutter).
   * Reads timed by `frame_sync` deliver data ~110 µs old (99th
     percentile ≤ 210 µs), with no empty frames, wherever in the frame the
     host polls.
   * See [latency.md](latency.md).

## Limits of the simulation

* The tracking-noise model is generic. The ADNS-7550 on a curved, glossy
  ball may behave differently, especially at the lowest laser power
  setting.
* SmartSpeed changes the sensor frame rate with speed. Only a fixed
  2.5 ms is modelled.
* Hand motion is synthetic. Tune `GATING_*` in `config.h` on the real
  device.
