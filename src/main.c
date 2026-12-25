/*
 * main.c - Dual-sensor trackball firmware.
 *
 * Every millisecond:
 *
 *   sensors --SPI--> raw counts {A_x, A_y, B_x, B_y}
 *           --rotation.c--> ball rotation (theta_x, theta_y, theta_z)
 *           --motion.c-->   pointer dx/dy + high-resolution wheel
 *           --usb-->        HID report to the host (1000 reports/s)
 *
 * Status LED:  on   = connected, host enabled smooth (high-res) scrolling
 *              off  = connected with notch scrolling, or not connected
 *              slow blink = a sensor did not respond at start-up
 */
#include <stdbool.h>
#include <stdint.h>

#include "adns7550.h"
#include "board.h"
#include "buttons.h"
#include "config.h"
#include "motion.h"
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
    .decide_angle_deg = GATING_DECIDE_ANGLE_DEG,
    .scroll_ratio = GATING_SCROLL_RATIO,
    .release_ms = GATING_RELEASE_MS,
    .still_deg_per_ms = GATING_STILL_DEG_PER_MS,
    .invert_x = POINTER_INVERT_X,
    .invert_y = POINTER_INVERT_Y,
    .invert_scroll = SCROLL_INVERT,
};

/* Read one sensor's counts into out[0..1].  Leaves zeros if the sensor
 * has nothing new, failed to start, or reports lost/invalid data. */
static void read_sensor(adns7550_t *sensor, int16_t out[2])
{
    out[0] = 0;
    out[1] = 0;
    if (!sensor->ok || !adns7550_motion_pending(sensor)) {
        return;
    }
    adns7550_motion_t m;
    adns7550_read_motion(sensor, &m);
    if (m.overflow || m.laser_fault) {
        return;
    }
    out[0] = m.dx;
    out[1] = m.dy;
}

static void update_led(bool sensors_ok, uint32_t now_ms)
{
    if (!sensors_ok) {
        board_led((now_ms / 500) % 2 == 0);
    } else {
        board_led(usb_device.dev_state == USBD_STATE_CONFIGURED && hid_hires_wheel_enabled());
    }
}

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

    USBD_Init(&usb_device, &usb_descriptors, DEVICE_FS);
    USBD_RegisterClass(&usb_device, &usb_hid_trackball_class);
    USBD_Start(&usb_device);

    uint32_t last_ms = HAL_GetTick();

    for (;;) {
        /* Sleep until the next interrupt; run once per millisecond tick. */
        __WFI();
        uint32_t now_ms = HAL_GetTick();
        if (now_ms == last_ms) {
            continue;
        }
        uint32_t dt_ms = now_ms - last_ms;
        last_ms = now_ms;

        /* Read both sensors back to back (~150 us) so they describe the
         * same moment as closely as possible. */
        int16_t counts[4];
        read_sensor(&sensor_a, &counts[0]);
        read_sensor(&sensor_b, &counts[2]);

        uint8_t buttons = buttons_update();

#if RAW_SENSOR_REPORT
        (void)dt_ms;
        (void)estimator;
        (void)motion;
        hid_queue_raw(counts[0], counts[1], counts[2], counts[3]);
#else
        float theta[3];
        rotation_estimate(&estimator, counts, theta, NULL);

        motion_output_t out;
        motion_update(&motion, theta, dt_ms, &out);
        hid_queue_motion(out.dx, out.dy, out.wheel_hires, 0);
#endif

        hid_flush(&usb_device, buttons);
        update_led(sensors_ok, now_ms);
    }
}
