/*
 * usb_hid_trackball.h - USB HID mouse class with high-resolution scrolling.
 *
 * A small replacement for ST's HID class (usbd_hid.c), whose report
 * descriptor is fixed to a basic 3-button mouse.  This one adds:
 *
 *   - 16-bit X / Y / wheel / horizontal pan
 *   - 5 buttons
 *   - the HID "Resolution Multiplier" feature (Windows 8+, Linux 5.0+):
 *     once the host enables it, one wheel unit means 1/120 of a notch,
 *     which is what makes scrolling smooth instead of jumping by notches.
 *     Hosts that do not enable it (BIOS, macOS) get ordinary notches.
 *
 * Usage from the main loop:
 *     hid_queue_motion(dx, dy, wheel_hires, 0);   // as often as you like
 *     hid_flush(&usb_device, buttons);            // once per USB frame
 *
 * The class also time-stamps every start-of-frame, every report it arms
 * and every report the host collects, so the main loop can schedule the
 * sensor read just before the host's poll (see frame_sync.h).
 */
#ifndef USB_HID_TRACKBALL_H
#define USB_HID_TRACKBALL_H

#include <stdbool.h>
#include <stdint.h>
#include "usbd_def.h"

extern USBD_ClassTypeDef usb_hid_trackball_class;

/* Add motion to the next report.  Wheel and pan are in 1/120 notch units;
 * they are converted to whole notches if the host did not enable
 * high-resolution scrolling. */
void hid_queue_motion(int32_t dx, int32_t dy, int32_t wheel_hires, int32_t pan_hires);

/* Add values that go into the report fields unchanged (raw calibration
 * mode: no notch conversion).  `status` replaces the raw report's status
 * byte (RAW_STATUS_* bits, sensor A in the low nibble, B in the high). */
void hid_queue_raw(int32_t x, int32_t y, int32_t wheel, int32_t pan, uint8_t status);

/* Raw-mode status bits, per sensor nibble. */
#define RAW_STATUS_INIT_OK      0x1     /* sensor answered at start-up      */
#define RAW_STATUS_MOTION_PIN   0x2     /* MOTION pin was low before the read */
#define RAW_STATUS_MOT          0x4     /* Motion register MOT bit was set  */
#define RAW_STATUS_FAULT        0x8     /* laser fault, LP_VALID clear, or overflow */

/* Send a report if there is something new and the endpoint is free
 * (raw mode: every time the endpoint is free).
 * Returns true if a report was handed to the USB hardware. */
bool hid_flush(USBD_HandleTypeDef *pdev, uint8_t buttons);

/* True once the host has switched on high-resolution wheel scrolling. */
bool hid_hires_wheel_enabled(void);

/*
 * Timing, for frame_sync.  All times are DWT cycle counts (board_cycles()).
 */
/* Number of USB frames (SOFs) seen so far, and the time of the latest. */
void hid_frame_timing(uint32_t *frame_count, uint32_t *sof_cycles);

/* If the host collected a report since the last call: how long after its
 * frame's SOF, and how long after hid_flush() armed it.  Returns false if
 * nothing was collected. */
bool hid_take_collection(uint32_t *phase_cycles, uint32_t *wait_cycles);

#endif /* USB_HID_TRACKBALL_H */
