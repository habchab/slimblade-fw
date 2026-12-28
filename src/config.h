/*
 * config.h - Everything you are likely to want to tune, in one place.
 *
 * Geometry values marked PLACEHOLDER have not been measured on a real
 * SlimBlade yet.  Run the firmware with RAW_SENSOR_REPORT=1 and
 * sim/calibrate.py to find the real ones (see docs/calibration.md).
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ------------------------------------------------------------------------
 * Ball and sensors
 *
 * Frame (seen from above, as the user): +x right, +y away from the user,
 * +z up.  Azimuth is measured counter-clockwise from +x, so 90 = far side,
 * 180 = left side.  Elevation is the angle of the imaged spot above (+) or
 * below (-) the ball's equator.  See docs/math.md for roll and mirror.
 * --------------------------------------------------------------------- */
#define BALL_RADIUS_MM            27.5f   /* 55 mm ball. PLACEHOLDER: measure */
#define SENSOR_CPI                2000.0f /* must match ADNS7550_RESOLUTION   */

/* Fitted with sim/calibrate.py on 2026-12-27 (guided twist/away/right).
 * Sensor A (SPI A) turned out to be on the user's left (west) and B on the
 * far side (north): the other way round from the original assumption.
 * Azimuths and rolls rounded to multiples of 90 deg (fit: azimuths
 * 179.3/89.3, taken as hand error in the away/right strokes; rolls
 * 86.6/88.4), so motion seen by one sensor only points the cursor exactly
 * horizontally or vertically. */
#define SENSOR_A_AZIMUTH_DEG     180.f
#define SENSOR_A_ELEVATION_DEG   -13.08f
#define SENSOR_A_ROLL_DEG         90.f
#define SENSOR_A_MIRROR            0
#define SENSOR_A_SCALE             1.000f

#define SENSOR_B_AZIMUTH_DEG      90.f
#define SENSOR_B_ELEVATION_DEG   -13.08f
#define SENSOR_B_ROLL_DEG         90.f
#define SENSOR_B_MIRROR            0
#define SENSOR_B_SCALE             1.055f

/* ------------------------------------------------------------------------
 * Output feel
 * --------------------------------------------------------------------- */
/* Pointer counts per inch of ball surface travel (at the top of the ball).
 * The host's own speed / acceleration setting still applies on top. */
#define POINTER_CPI               1000.0f

/* Degrees of twist for one scroll-wheel notch.  With high-resolution
 * scrolling the host still receives 120 small steps per notch. */
#define SCROLL_DEG_PER_NOTCH      5.0f

#define POINTER_INVERT_X          0
#define POINTER_INVERT_Y          0
#define SCROLL_INVERT             1       /* 0: clockwise twist scrolls down */

/* ------------------------------------------------------------------------
 * Buzzer: a click for every scroll notch, like a detented wheel.
 * --------------------------------------------------------------------- */
#define BUZZER_ENABLED            1
#define BUZZER_FREQ_HZ            4000    /* PLACEHOLDER: buzzer's resonance */
#define BUZZER_CLICK_CYCLES       4       /* periods per click: 1 ms at 4 kHz */
#define BUZZER_ACTIVE_LOW         0       /* 1 if "off" needs the pin high
                                           * (e.g. PNP, or pull-up on the base) */

/* ------------------------------------------------------------------------
 * Buttons: which HID button each switch (board silkscreen S1..S4) sends.
 * PLACEHOLDER: check which corner each switch is in on your unit.
 * --------------------------------------------------------------------- */
#define HID_BUTTON_LEFT           0x01
#define HID_BUTTON_RIGHT          0x02
#define HID_BUTTON_MIDDLE         0x04
#define HID_BUTTON_BACK           0x08
#define HID_BUTTON_FORWARD        0x10

#define BUTTON_S1_ACTION          HID_BUTTON_RIGHT
#define BUTTON_S2_ACTION          HID_BUTTON_LEFT
#define BUTTON_S3_ACTION          HID_BUTTON_MIDDLE
#define BUTTON_S4_ACTION          HID_BUTTON_BACK

#define BUTTON_DEBOUNCE_MS        5
#define BUTTON_DEBOUNCE_EAGER     1       /* 1: report at once, then ignore bounces
                                             for DEBOUNCE_MS (no added latency);
                                             0: wait until stable for DEBOUNCE_MS */

/* ------------------------------------------------------------------------
 * Intent gating (point OR scroll, never both at once) - see motion.h
 * --------------------------------------------------------------------- */
#define GATING_ENABLED            1       /* 0 = output pointer and scroll freely */
#define GATING_POINTER_FIRST      1       /* 1 = no start-up delay for the pointer;
                                             0 = hold everything until decided   */
#define GATING_DECIDE_ANGLE_DEG   0.6f    /* rotation collected before deciding  */
#define GATING_SCROLL_RATIO       0.7f    /* scroll if |twist| > ratio * |roll|  */
#define GATING_RELEASE_MS         10      /* stillness that ends a gesture       */
#define GATING_STILL_DEG_PER_MS   0.005f  /* slower than this counts as still    */

/* ------------------------------------------------------------------------
 * Report timing (see frame_sync.h and docs/latency.md)
 *
 * Each frame the sensors are read just before the host polls, leaving
 * this much margin.  The margin adapts between MIN and MAX: it grows by
 * STEP_UP whenever a report misses its poll and shrinks by 1 us after
 * RELAX_FRAMES reports in a row make it.
 * --------------------------------------------------------------------- */
#define FRAME_SYNC_GUARD_MIN_US       20
#define FRAME_SYNC_GUARD_MAX_US       300
#define FRAME_SYNC_GUARD_STEP_UP_US   25
#define FRAME_SYNC_RELAX_FRAMES       50

/* ------------------------------------------------------------------------
 * Sensor driver
 * --------------------------------------------------------------------- */
/* H_RESOLUTION (0x36) value.  0x1a = H_RES_EN | 2000 cpi.
 * 0x12 = 400, 0x14 = 800, 0x16 = 1200, 0x18 = 1600, 0x1a = 2000 cpi. */
#define ADNS7550_RESOLUTION       0x1a

/* Laser power.  The ADNS-7550 datasheet requires each unit to be
 * calibrated so the beam stays under 506 uW (IEC 60825-1 Class 1).  The
 * original firmware probably keeps per-unit values in the IS24C08 EEPROM
 * on the sensor I2C lines - read those out and use them here.
 *
 * Until then: range 01, mid current (~3.5 mA).  Range 00 (~0.9-3 mA) is
 * below the VCSEL threshold (3.0 mA die C, 4.2 mA die A) and does not lase
 * at all: on hardware it gave no motion.  By the datasheet's slope
 * efficiency (0.35-0.4 W/A above threshold) ~3.5 mA is <= ~0.2 mW, so
 * under the limit; range 01 at 0xff (~5 mA, the 2020 study) can reach
 * ~0.7 mW.  Do not go higher without measuring the optical power.
 *   LASER_CTRL0 (0x1a) bits 7:6 = range, LASER_CTRL1 (0x1f) = complement
 *   LSRPWR_CFG0 (0x1c) = current,        LSRPWR_CFG1 (0x1d) = complement */
#define ADNS7550_LASER_CTRL0      0x40    /* range 01: ~2-5 mA              */
#define ADNS7550_LASER_CTRL1      0x80    /* complement of range bits       */
#define ADNS7550_LSRPWR_CFG0      0x80    /* mid current in range (~3.5 mA) */
#define ADNS7550_LSRPWR_CFG1      0x7f    /* complement                     */

/* ------------------------------------------------------------------------
 * Debug / calibration
 * --------------------------------------------------------------------- */
/* 1 = send raw sensor counts instead of pointer data:
 *     X = A_x, Y = A_y, wheel = B_x, pan = B_y (all 16-bit).
 * The cursor will behave strangely; this is for sim/calibrate.py only.
 * Can also be set from the command line:  make RAW_SENSOR_REPORT=1  */
#ifndef RAW_SENSOR_REPORT
#define RAW_SENSOR_REPORT         0
#endif

/* 1 = drive the status LED (see main.c).  Only wanted while bringing the
 * hardware up; in normal use it stays dark.  board_panic() still blinks. */
#define STATUS_LED_ENABLED        RAW_SENSOR_REPORT

#endif /* CONFIG_H */
