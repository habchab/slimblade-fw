# Dual-sensor trackball firmware (SlimBlade controller replacement)

Replacement firmware for a Kensington SlimBlade-style trackball. The
original controller is replaced by an **STM32F401**, which reads both
ADNS-7550 laser sensors and combines them into the ball's full **3-D
rotation**:

* rolling the ball moves the pointer;
* twisting it about the vertical axis scrolls, **smoothly**, using HID
  high-resolution scrolling (1/120-notch steps at 1000 reports/s);
* **low latency**: each frame the sensors are read just before the host
  polls (~0.1 ms data age instead of ~0.65 ms), both at once, and the
  pointer starts moving without waiting for the point/scroll decision.

> Status: written and simulated, **not yet built or run on hardware**.
> Pin assignments for buttons/LED and the sensor geometry are
> placeholders (marked `PLACEHOLDER` in the source).

## Why replace the controller?

The original CY7C63743 is **one-time-programmable** and **low-speed USB**
only, which limits it to ~125 reports/s. See
[docs/hardware.md](docs/hardware.md#can-the-original-cy7c63743-be-reprogrammed).

## How it works

    ADNS-7550 A ─┐                     ┌─ pointer dx, dy
                 ├─ rotation.c ── θ ── motion.c ─┤
    ADNS-7550 B ─┘  (least squares)    (gating)  └─ wheel (1/120 notch)
                                                          │
                                              usb_hid_trackball.c → host

* [docs/math.md](docs/math.md): derivation of the 4×3 sensor model,
  least-squares estimate, consistency residual and intent gating.
* [docs/simulation.md](docs/simulation.md): what the simulation shows
  (accuracy, calibration, cross-talk, smoothness, report timing).
* [docs/latency.md](docs/latency.md): where the latency goes and what the
  firmware does about it.
* [docs/calibration.md](docs/calibration.md): finding the real sensor
  geometry from recorded data.
* [docs/hardware.md](docs/hardware.md): teardown notes, connector pinout,
  **laser safety**.

## Layout

    Makefile                 cross-compile, flash, host tests, simulation
    linker/stm32f401cc.ld    memory map
    scripts/fetch_deps.sh    fetches ST HAL / CMSIS / USB library into third_party/
    src/
      config.h               ← all tunables: geometry, feel, gating, laser
      board.h / board.c      ← pin map (PLACEHOLDERS), clocks, SPI
      main.c                 per USB frame: read → estimate → gate → report
      frame_sync.c           times the read to just before the host's poll (portable C)
      adns7550.c             sensor driver (both sensors read at once)
      rotation.c             3-D rotation estimator (portable C)
      motion.c               pointer/scroll conversion + gating (portable C)
      buttons.c              debounced switches
      notch_click.c          scroll notches for the buzzer click (portable C)
      buzzer.c               TIM1 burst on the buzzer, one per notch
      usb/                   HID class (hi-res wheel), descriptors, HAL glue
      startup_stm32f401.c    vector table + reset handler, in C
    sim/
      geometry.py            reference implementation of rotation.c
      motion.py              reference implementation of motion.c
      frame_sync.py          reference implementation of frame_sync.c
      simulate.py            experiments (stdlib only)
      calibrate.py           record raw counts over hidraw, fit geometry
    tests/test_math.c        host unit tests for rotation.c / motion.c / frame_sync.c / notch_click.c

## Building (once the environment is set up)

Requirements: `arm-none-eabi-gcc` (with newlib-nano), `make`, `git`,
Python 3, and `st-flash` (ST-Link) or `dfu-util`.

    make deps                # or: scripts/fetch_deps.sh --from-cubeide ../STM32CubeIDE/workspace_1.4.0/3_integrated
    make                     # → build/slimblade.elf / .bin / .hex
    make flash               # SWD via ST-Link
    make dfu                 # or USB DFU (hold BOOT0, reset)
    make test                # host unit tests for the maths
    make sim                 # run the simulation

The `--from-cubeide` option copies the exact ST library versions used by
the 2020 study, which needs no network access.

## Hardware hookup

| STM32 | Sensor A (far side) | Sensor B (left side) |
|-------|---------------------|----------------------|
| SCK   | PA5 (SPI1) | PB10 (SPI2) |
| MISO  | PA6 | PB14 |
| MOSI  | PA7 | PB15 |
| NCS   | PA4 | PB12 |
| MOTION| PA3 | PB13 |

These pins come from the 2020 study. Sensors also need 5 V, 3.3 V and GND
on the FFC. Buttons S1–S4 go to PB0, PB1, PB6 and PB7 (placeholders,
switch to GND). USB uses PA11/PA12.

## Safety

The ADNS-7550 is a laser sensor. The firmware starts it at the **lowest**
laser current. Read [docs/hardware.md](docs/hardware.md#laser-power-eye-safety)
before changing `ADNS7550_LASER_*` in `config.h`.

## License

Copyright (C) 2026 the slimblade-fw authors.

This firmware, the simulation and the tools are free software: you can
redistribute them and/or modify them under the terms of the **GNU General
Public License version 3** as published by the Free Software Foundation
(see [LICENSE](LICENSE)), or (at your option) any later version. They are
distributed WITHOUT ANY WARRANTY.

The ST HAL, CMSIS and USB Device Library fetched into `third_party/` are
not part of this repository. They keep their own licences (BSD-3-Clause /
Apache-2.0), which are GPL-3.0 compatible.
