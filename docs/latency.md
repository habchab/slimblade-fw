# Latency and update rate

The aim is for ball movement to reach the host as soon as possible, in as
many reports as possible.

## The chain

| Stage | Time | Can firmware change it? |
|---|---|---|
| Sensor: motion → its registers | up to one sensor frame (2.5 ms seen in the 2020 study; SmartSpeed varies it) | No. The ADNS-7550 has no documented frame-rate or rest-mode register. |
| Gating: start of a gesture | was up to ~25 ms extra; now none for pointing | Yes: `GATING_POINTER_FIRST` |
| Buttons: debounce | was 5 ms on every click and release; now none | Yes: `BUTTON_DEBOUNCE_EAGER` |
| Registers → report armed (SPI read + maths) | ~75–80 µs | Yes: both sensors are read at once |
| Armed → host collects it | was 0–1 ms (mean ~0.5); now ~20–30 µs | Yes: reads locked to the host's poll |
| USB report rate | 1000/s (1 ms polling) | No. 1 ms is the fastest full-speed USB allows, and the F401 has no high-speed USB. |

The host's input stack and display come on top of all of these.

## 1. Reads locked to the host's poll (`frame_sync.c`)

Full-speed USB runs in 1 ms frames. Each frame starts with a SOF packet,
and the host polls the mouse endpoint once per frame, always at about the
same point in it.

**Before.** The main loop ran on its own 1 ms SysTick. That tick is not
locked to USB, so:
- the report waited a random 0–1 ms after the read before the host
  collected it;
- the tick and the frame slowly drift past each other. Each time they
  cross, one frame gets two reads and the next frame gets none, which
  shows up as micro-stutter.

**Now.**
- The USB class time-stamps every SOF, every report it arms and every
  report the host collects, using the CPU cycle counter.
- From those time stamps, `frame_sync` learns:
  - the host's poll phase: when in the frame the host polls;
  - the work time: how long reading and processing take;
  - a guard margin, which widens after a missed poll and narrows by 1 µs
    after every 50 frames that make it.
- The main loop then starts the sensor read at
  `poll phase − work time − guard` after each SOF. If that time is before
  the SOF (the host polls early in the frame), the read happens at the end
  of the previous frame instead.

Simulation (`make sim`, experiment 6), with continuous motion, ±10 µs host
jitter and a 100 ppm clock difference:

| | Mean data age at collection | 99th percentile | Frames with no report while moving |
|---|---|---|---|
| Old 1 ms tick | 640–700 µs | 1160 µs | 0.4 % |
| Frame-locked | 107–115 µs | 185–210 µs | 0 % |

Notes:
- Without SOFs (not yet enumerated, or suspended) the loop falls back to
  the SysTick, so the sensors are still drained.
- The schedule is fitted to frames in which the sensors were actually
  read. So when the ball starts moving after a pause, the first read is
  not late.
- Tunables: `FRAME_SYNC_*` in `config.h`.

## 2. Both sensors read at once

The sensors are on separate SPI buses (SPI1 and SPI2) running at the same
clock. `adns7550_read_motion_pair()` starts each byte on both buses, then
collects it from both. It drives the SPI registers directly, because each
HAL call costs several microseconds per byte.

The read now takes about as long as reading one sensor: ~70 µs, down from
~150 µs. Both sensors' data also describe the same instant, which suits
the 3-D fit.

The SPI clock stays at 656 kHz because the datasheet maximum is 1 MHz and
no prescaler of the 84 MHz clock fits closer below it. Lowering SYSCLK to
64 MHz would allow exactly 1 MHz and save ~20 µs more, at the cost of
departing from the clock setup the 2020 study verified.

## 3. Pointer-first gating

Intent gating used to hold back all motion until 0.6° of rotation had
been collected, and only then decide between pointing and scrolling. For
the slow start of a normal hand movement, that is tens of milliseconds.

With `GATING_POINTER_FIRST 1` (the default), motion is passed to the
pointer at once while the collected motion still looks like pointing.
Twists look like scrolling from their first sample, so they are still held
back.

Simulation, experiment 4, using the same 100 gestures for each mode:

| Mode | First pointer output after gesture start | Pointer leak during twists |
|---|---|---|
| no gating | 21.4 ms | 234 counts, 91 % of twists |
| gating, hold until decided | 46.9 ms | 0 |
| gating, pointer-first | 21.5 ms | 0 |

The ~21 ms in every row is the time a minimum-jerk hand movement takes to
roll one whole output count. It is the floor, and pointer-first reaches it.

## 4. Eager button debounce

The old debounce accepted a change only after the switch had held its new
level for `BUTTON_DEBOUNCE_MS` (5 ms), so every click and every release
arrived 5 ms late.

With `BUTTON_DEBOUNCE_EAGER 1` (the default), the first edge is reported
in the next report, and the switch is then ignored for 5 ms while its
contacts bounce. The trade-off: one electrical glitch on the line would
count as a click. With switches to ground and pull-ups on short wires,
that should not happen. If it does, set it back to 0.

## What is left

- **Sensor frame time.** This is now the largest delay, and firmware cannot
  shorten it with documented registers. Measure it on hardware: watch the
  MOTION pin, or count reports with zero motion while the ball turns
  steadily.
- **Host side.** Linux uses the endpoint's 1 ms interval for mice by
  default (`usbhid.mousepoll=0`). Check with
  `cat /sys/module/usbhid/parameters/mousepoll`.

## Checking on hardware

- `evhz`, or `evtest` with timestamps, should show ~1000 events/s while the
  ball turns quickly.
- To see the guard settle, read `frame_sync` in a debugger:
  - `guard_us` should fall to `FRAME_SYNC_GUARD_MIN_US` within seconds;
  - `misses` should stay small compared with `hits`.
