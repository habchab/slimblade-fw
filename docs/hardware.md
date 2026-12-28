# Hardware notes

Based on the teardown photos in
`../Imgur Album  Kensington SlimBlade Trackball disassembly/`, the
datasheets in the parent folder, and the 2020 STM32CubeIDE study.

## What is inside

* **Main board** (U-shaped, "NEW ENERGY", silkscreen 65100001693A). It carries:
  * the controller U1, a Cypress **CY7C63743-SXC**;
  * switches S1–S4;
  * a buzzer;
  * a 5-pin cable header J1;
  * two FFC connectors to the sensor boards: J2 (signals `*_N`) and J3
    (`*_W`).
* **Two sensor boards**, mounted vertically against the ball
  cup. Each has an **Avago ADNS-7550** laser sensor, looking at the ball
  through a window in the cup: one at the far side, one at the side. The
  silkscreen suffixes `_N` / `_W` suggest north and west.
* Test pads on the main board are labelled VCC, V33, GND, MOTION, MOSI,
  MISO, SCLK, NCS, SCL, SDA for each sensor.

### Sensor FFC (0.5 mm pitch, 10 pins)

| pin | signal | notes |
|-----|--------|-------|
| 1 | SCL | I²C, probably to an IS24C08 EEPROM (datasheet in the parent folder) |
| 2 | SDA | |
| 3 | GND | |
| 4 | NCS | SPI chip select, active low |
| 5 | 3V3 | sensor VDDIO |
| 6 | 5V | sensor VDD5 (the ADNS-7550 needs 4.0–5.25 V) |
| 7 | SCLK | SPI mode 3, ≤ 1 MHz |
| 8 | MOSI | |
| 9 | MISO | |
| 10 | MOTION | active low, data waiting |

Because the I/O runs at 3.3 V, an STM32 can be wired straight to the
connector.

## Can the original CY7C63743 be reprogrammed?

**No, not in any practical sense.** The datasheet answers it:

| | CY7C63743 | Consequence |
|---|---|---|
| Program memory | 8 KB **EPROM, One-Time Programmable** (SOIC/PDIP packages have no erase window) | The chip in the trackball already holds Kensington's firmware and cannot be erased. Every firmware iteration would need a new blank chip. |
| Availability | Discontinued enCoRe part; needs a Cypress-supported EPROM programmer | Blank chips and programmers are hard to find. |
| USB | **Low-speed only** (1.5 Mbit/s, 8-byte packets) | The host polls a low-speed interrupt endpoint at most every 8–10 ms: **≈ 100–125 reports/s**, versus 1000/s at full speed. That directly limits smoothness. |
| CPU | 8-bit, 12 MHz, no multiply, 256 bytes RAM | A 3×4 matrix multiply at 1 kHz would be possible in fixed point, but tight. |

The real limits are the OTP memory and low-speed USB, not the maths.
Even a perfect firmware on this chip would report at about an eighth of
the rate an STM32 can. The STM32F401 replacement is the right call. It is
cheap, has a full-speed USB device and an FPU, and the 2020 study already
read both sensors with it.

### Before removing U1

* Probe how the switches and buzzer are wired to U1, so the STM32 can take
  them over. The pin numbers in `src/board.h` are placeholders. For the
  buzzer, note whether U1 drives it directly or through a transistor, and
  whether it is a piezo or a magnetic one (a magnetic buzzer draws tens
  of mA: too much for an STM32 pin without a transistor).

### Buzzer

The SlimBlade's buzzer is a TDK piezo, switched by a transistor with a
pull-up. With the usual low-side NPN and the pull-up on the collector
(it recharges the piezo when the transistor turns off), the pin drives
the transistor's base, high = on, and `BUZZER_ACTIVE_LOW` stays 0. If the
pull-up is on the base instead, or the transistor is a PNP, "off" means
the pin high: set `BUZZER_ACTIVE_LOW 1`, or the pull-up passes current
the whole time.

The firmware clicks the buzzer once per scroll notch (`src/notch_click.c`,
`src/buzzer.c`), like a detented wheel. A click is a burst of
`BUZZER_CLICK_CYCLES` periods at `BUZZER_FREQ_HZ`, made by TIM1 on its
own, so the pin must be **TIM1_CH1 (PA8)**. Set `BUZZER_FREQ_HZ` near the
buzzer's resonance (often printed on it, typically 2–4 kHz) for the
loudest tick, and `BUZZER_CLICK_CYCLES` for its length. If the pin's
idle level must be high, set `BUZZER_ACTIVE_LOW`. `BUZZER_ENABLED 0`
turns it off.
* **Read out the EEPROM(s)** on the SCL/SDA lines while the original
  firmware is still intact. They most likely contain the per-unit laser
  power calibration; see below.

## Laser power (eye safety)

The ADNS-7550 datasheet requires the laser current to be calibrated per
unit, so the beam stays below 506 µW (IEC 60825-1 Class 1). The values
must be restored after every reset. The 2020 study wrote range `01` and
current `0xFF`. **That is the maximum current in that range and was never
calibrated.**

This firmware uses range `01`, current `0x80` (`config.h`): the middle
of the 2–5 mA range, about 3.5 mA. The lowest setting (range `00`,
~0.9–3 mA) is below the VCSEL threshold current (3.0 mA for die C,
4.2 mA for die A), so the laser does not emit at all: on the hardware,
`calibrate.py status` showed no motion from either sensor. By the
datasheet's slope efficiency (0.35–0.4 W/A above threshold), 3.5 mA gives
at most ~0.2 mW, under the 506 µW limit. Range `01` at `0xFF` (~5 mA, the
2020 study) can reach ~0.7 mW. A die-A VCSEL may still not lase at
3.5 mA. If tracking is poor:

1. use the values Kensington stored, if they can be read from the EEPROM;
   or
2. calibrate with an optical power meter, following the datasheet
   procedure.

Do not simply turn the current up.

## Differences from the 2020 study

* The datasheet init sequence writes `0x27` to register `0x3C` first. The
  study wrote `0x5A`. This firmware follows the datasheet.
* The study ran the CPU from the 16 MHz HSI. This firmware runs at 84 MHz
  from the PLL. SPI is ~656 kHz on both buses, below the sensor's 1 MHz
  limit.
* The study noted that motion data "only appears to update every 2.5 ms".
  The simulation uses that as its sensor frame period. It does not hurt
  accuracy, because counts are never lost, only delayed.
