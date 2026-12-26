/*
 * motion.h - Turn ball rotation into pointer movement and scrolling.
 *
 * Plain C99, no hardware access (also compiled by `make test`).
 * Reference implementation: sim/motion.py.
 *
 * Two jobs:
 *
 *  1. Unit conversion with carry.  Every millisecond the estimator
 *     produces a fraction of an output count.  The fractional remainder is
 *     kept for the next sample, so slow movements are not lost to
 *     rounding.
 *
 *  2. Intent gating.  Nobody twists the ball perfectly about the vertical
 *     axis, or rolls it with zero twist.  At the start of each movement
 *     the processor collects a little rotation (decide_angle), then
 *     decides whether the user is POINTING or SCROLLING and outputs only
 *     that until the ball has been still for release_ms.  The collected
 *     rotation is released after the decision, so nothing is lost; at
 *     normal speeds the decision takes a few milliseconds.
 *
 *     pointer_first (lowest latency): while undecided, as long as the
 *     collected motion looks like pointing, it is output at once instead
 *     of being held back.  A slow pointer movement then starts moving the
 *     cursor with no delay.  Twists look like scrolling from their first
 *     sample, so they are still held back; only a twist that starts out
 *     looking like a roll leaks a little pointer motion (bounded by
 *     decide_angle) before it is recognised.
 */
#ifndef MOTION_H
#define MOTION_H

#include <stdbool.h>
#include <stdint.h>

#define WHEEL_HIRES_PER_NOTCH 120   /* HID Resolution Multiplier convention */

typedef enum {
    MOTION_IDLE,      /* ball still, or not yet decided */
    MOTION_POINTER,
    MOTION_SCROLL,
} motion_mode_t;

typedef struct {
    float ball_radius_mm;
    float pointer_cpi;            /* output counts per inch of ball surface */
    float scroll_deg_per_notch;
    bool gating_enabled;
    bool pointer_first;           /* output pointer motion before deciding  */
    float decide_angle_deg;
    float scroll_ratio;
    uint32_t release_ms;
    float still_deg_per_ms;
    bool invert_x, invert_y, invert_scroll;
} motion_config_t;

typedef struct {
    int32_t dx;                   /* pointer, HID convention: +x right, +y down */
    int32_t dy;
    int32_t wheel_hires;          /* 1/120 notch units, + = scroll up        */
} motion_output_t;

typedef struct {
    /* derived from the config */
    float pointer_per_rad;
    float wheel_per_rad;
    float decide_angle_rad;
    float still_rad_per_ms;
    motion_config_t cfg;

    /* state */
    motion_mode_t mode;
    float pending[3];             /* rotation collected while deciding (rad) */
    float sent[2];                /* of which already output (pointer_first) */
    uint32_t still_ms;
    float carry_x, carry_y, carry_wheel;
} motion_processor_t;

void motion_init(motion_processor_t *mp, const motion_config_t *cfg);

/* theta: rotation for this sample (rad, about x, y, z); dt_ms: sample period. */
void motion_update(motion_processor_t *mp, const float theta[3], uint32_t dt_ms,
                   motion_output_t *out);

#endif /* MOTION_H */
