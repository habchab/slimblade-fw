/*
 * main.c - Dual-sensor trackball firmware.
 *
 * Once per 1 ms USB frame, timed to finish just before the host polls
 * (see frame_sync.h and docs/latency.md):
 *
 *   sensors --SPI--> raw counts {A_x, A_y, B_x, B_y}   (both read at once)
 *           --rotation.c--> ball rotation (theta_x, theta_y, theta_z)
 *           --motion.c-->   pointer dx/dy + high-resolution wheel
 *           --usb-->        HID report to the host (1000 reports/s)
 *
 * Status LED (raw builds only, STATUS_LED_ENABLED; otherwise dark):
 *              on   = connected, host enabled smooth (high-res) scrolling
 *              off  = connected with notch scrolling, or not connected
 *              slow blink = a sensor did not respond at start-up
 */
#include <stdbool.h>
#include <stdint.h>

#include "adns7550.h"
#include "board.h"
#include "buttons.h"
#include "buzzer.h"
#include "config.h"
#include "frame_sync.h"
#include "motion.h"
#include "notch_click.h"
#include "rotation.h"
#include "usb/usb_hid_trackball.h"
#include "usb/usbd_desc.h"
#include "usbd_core.h"

static USBD_HandleTypeDef usb_device;

static adns7550_t sensor_a = {
    .spi = &board_spi_a,
    .ncs_port = SENSOR_A_NCS_PORT, .ncs_pin = SENSOR_A_NCS_PIN,
    .motion_port = SENSOR_A_MOTION_PORT, .motion_pin = SENSOR_A_MOTION_PIN,
};

static adns7550_t sensor_b = {
    .spi = &board_spi_b,
    .ncs_port = SENSOR_B_NCS_PORT, .ncs_pin = SENSOR_B_NCS_PIN,
    .motion_port = SENSOR_B_MOTION_PORT, .motion_pin = SENSOR_B_MOTION_PIN,
};

static const sensor_geometry_t sensor_geometry[2] = {
    {
        .azimuth_deg = SENSOR_A_AZIMUTH_DEG,
        .elevation_deg = SENSOR_A_ELEVATION_DEG,
        .roll_deg = SENSOR_A_ROLL_DEG,
        .mirror = SENSOR_A_MIRROR,
        .scale = SENSOR_A_SCALE,
    },
    {
        .azimuth_deg = SENSOR_B_AZIMUTH_DEG,
        .elevation_deg = SENSOR_B_ELEVATION_DEG,
        .roll_deg = SENSOR_B_ROLL_DEG,
        .mirror = SENSOR_B_MIRROR,
        .scale = SENSOR_B_SCALE,
    },
};

static const motion_config_t motion_config = {
    .ball_radius_mm = BALL_RADIUS_MM,
    .pointer_cpi = POINTER_CPI,
    .scroll_deg_per_notch = SCROLL_DEG_PER_NOTCH,
    .gating_enabled = GATING_ENABLED,
    .pointer_first = GATING_POINTER_FIRST,
    .decide_angle_deg = GATING_DECIDE_ANGLE_DEG,
    .scroll_ratio = GATING_SCROLL_RATIO,
    .release_ms = GATING_RELEASE_MS,
    .still_deg_per_ms = GATING_STILL_DEG_PER_MS,
    .invert_x = POINTER_INVERT_X,
    .invert_y = POINTER_INVERT_Y,
    .invert_scroll = SCROLL_INVERT,
};

static const frame_sync_config_t frame_sync_config = {
    .guard_min_us = FRAME_SYNC_GUARD_MIN_US,
    .guard_max_us = FRAME_SYNC_GUARD_MAX_US,
    .guard_step_up_us = FRAME_SYNC_GUARD_STEP_UP_US,
    .guard_relax_frames = FRAME_SYNC_RELAX_FRAMES,
};

static frame_sync_t frame_sync;

/* Read both sensors at once into counts[0..3] = {A_x, A_y, B_x, B_y}.
 * A sensor with nothing new, or reporting lost/invalid data, gives zeros.
 * Returns true if the SPI read was done (false: nothing was pending).
 *
 * In raw mode both sensors are read every time, whatever their MOTION pins
 * say, and *status gets the RAW_STATUS_* bits (A low nibble, B high), so a
 * wrong MOTION pin can be told apart from a sensor that sees nothing. */
static bool read_sensors(int16_t counts[4], uint8_t *status)
{
    adns7550_t *const sensors[2] = {&sensor_a, &sensor_b};
    bool pin_low[2] = {false, false};
#if RAW_SENSOR_REPORT
    for (int i = 0; i < 2; i++) {
        pin_low[i] = adns7550_motion_pending(sensors[i]);
    }
#endif
    adns7550_motion_t m[2];
    bool did_read = adns7550_read_motion_pair(&sensor_a, &sensor_b, &m[0], &m[1],
                                              RAW_SENSOR_REPORT);
    *status = 0;
    for (int i = 0; i < 2; i++) {
        bool valid = !m[i].overflow && !m[i].laser_fault;
        counts[2 * i] = valid ? m[i].dx : 0;
        counts[2 * i + 1] = valid ? m[i].dy : 0;

        uint8_t s = (sensors[i]->ok ? RAW_STATUS_INIT_OK : 0) |
                    (pin_low[i] ? RAW_STATUS_MOTION_PIN : 0) |
                    (m[i].moved ? RAW_STATUS_MOT : 0) |
                    (valid ? 0 : RAW_STATUS_FAULT);
        *status |= (uint8_t)(s << (4 * i));
    }
    return did_read;
}

/*
 * Wait until it is time to read the sensors, and return how many
 * milliseconds have passed since the previous time (normally 1).
 *
 * While USB is configured, this is once per frame at the moment
 * frame_sync picked.  Without SOFs (not enumerated, or suspended) it falls
 * back to every 2 ms on the SysTick, so the sensors are still drained.
 */
static uint32_t wait_for_read_time(void)
{
    static uint32_t last_frame;
    static uint32_t last_run_ms;

    for (;;) {
        uint32_t phase_cycles, wait_cycles;
        if (hid_take_collection(&phase_cycles, &wait_cycles)) {
            frame_sync_report_collected(&frame_sync, phase_cycles / BOARD_CYCLES_PER_US,
                                        wait_cycles / BOARD_CYCLES_PER_US);
        }

        uint32_t frame, sof_cycles;
        hid_frame_timing(&frame, &sof_cycles);
        uint32_t now_ms = HAL_GetTick();

        if (frame != last_frame) {
            uint32_t start = frame_sync_start_us(&frame_sync) * BOARD_CYCLES_PER_US;
            while (board_cycles() - sof_cycles < start) {
                /* Busy-wait: much finer than any timer interrupt would be.
                 * USB interrupts still run.  Stop if the next SOF came. */
                uint32_t f, s;
                hid_frame_timing(&f, &s);
                if (f != frame) {
                    break;
                }
            }
            uint32_t frames = frame - last_frame;
            last_frame = frame;
            last_run_ms = now_ms;
            return (frames > 0 && frames < 1000) ? frames : 1;
        }

        if (now_ms - last_run_ms >= 2) {
            uint32_t ms = now_ms - last_run_ms;
            last_run_ms = now_ms;
            return ms < 1000 ? ms : 1000;
        }

        __WFI();            /* sleep until the next interrupt (SOF, SysTick) */
    }
}

#if STATUS_LED_ENABLED
static void update_led(bool sensors_ok, uint32_t now_ms)
{
    if (!sensors_ok) {
        board_led((now_ms / 500) % 2 == 0);
    } else {
        board_led(usb_device.dev_state == USBD_STATE_CONFIGURED && hid_hires_wheel_enabled());
    }
}
#endif

int main(void)
{
    board_init();

    /* Start both sensors (each takes ~50 ms). */
    bool a_ok = adns7550_init(&sensor_a);
    bool b_ok = adns7550_init(&sensor_b);
    bool sensors_ok = a_ok && b_ok;

    rotation_estimator_t estimator;
    if (!rotation_init(&estimator, sensor_geometry, BALL_RADIUS_MM, SENSOR_CPI)) {
        board_panic();      /* geometry in config.h cannot see all 3 axes */
    }

    motion_processor_t motion;
    motion_init(&motion, &motion_config);

    notch_click_t notch;
    notch_click_init(&notch);
#if BUZZER_ENABLED && !RAW_SENSOR_REPORT
    buzzer_init();
#endif

    frame_sync_init(&frame_sync, &frame_sync_config);

    USBD_Init(&usb_device, &usb_descriptors, DEVICE_FS);
    USBD_RegisterClass(&usb_device, &usb_hid_trackball_class);
    USBD_Start(&usb_device);

    for (;;) {
        uint32_t dt_ms = wait_for_read_time();
        uint32_t work_start = board_cycles();

        /* Both sensors are read at the same moment (separate SPI buses). */
        int16_t counts[4];
        uint8_t sensor_status;
        bool did_read = read_sensors(counts, &sensor_status);

        uint8_t buttons = buttons_update();

#if RAW_SENSOR_REPORT
        (void)dt_ms;
        (void)estimator;
        (void)motion;
        (void)notch;
        hid_queue_raw(counts[0], counts[1], counts[2], counts[3], sensor_status);
#else
        (void)sensor_status;
        float theta[3];
        rotation_estimate(&estimator, counts, theta, NULL);

        motion_output_t out;
        motion_update(&motion, theta, dt_ms, &out);
        hid_queue_motion(out.dx, out.dy, out.wheel_hires, 0);

#if BUZZER_ENABLED
        /* After the report is queued: the click is not on the latency path. */
        if (notch_click_update(&notch, out.wheel_hires) > 0) {
            buzzer_click();
        }
#else
        (void)notch;
#endif
#endif

        hid_flush(&usb_device, buttons);

        /* Time the sensor-read-to-armed path, but only when the sensors
         * were actually read: that is the case the schedule must fit. */
        if (did_read) {
            frame_sync_work_done(&frame_sync, (board_cycles() - work_start) / BOARD_CYCLES_PER_US);
        }
#if STATUS_LED_ENABLED
        update_led(sensors_ok, HAL_GetTick());
#else
        (void)sensors_ok;
#endif
    }
}
