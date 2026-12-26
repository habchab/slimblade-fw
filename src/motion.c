/*
 * motion.c - Pointer / scroll output with intent gating.  See motion.h.
 */
#include "motion.h"

#include <math.h>

#define DEG_TO_RAD  0.017453292519943295f
#define MM_PER_INCH 25.4f

/* Add `value` to the running remainder, return the whole part, keep the
 * fraction.  (int32_t) truncates toward zero, so +/- behave the same. */
static int32_t take_whole(float *carry, float value)
{
    float total = *carry + value;
    int32_t whole = (int32_t)total;
    *carry = total - (float)whole;
    return whole;
}

void motion_init(motion_processor_t *mp, const motion_config_t *cfg)
{
    mp->cfg = *cfg;
    mp->pointer_per_rad = cfg->ball_radius_mm * cfg->pointer_cpi / MM_PER_INCH;
    mp->wheel_per_rad = WHEEL_HIRES_PER_NOTCH / (cfg->scroll_deg_per_notch * DEG_TO_RAD);
    mp->decide_angle_rad = cfg->decide_angle_deg * DEG_TO_RAD;
    mp->still_rad_per_ms = cfg->still_deg_per_ms * DEG_TO_RAD;

    mp->mode = MOTION_IDLE;
    mp->pending[0] = mp->pending[1] = mp->pending[2] = 0.0f;
    mp->sent[0] = mp->sent[1] = 0.0f;
    mp->still_ms = 0;
    mp->carry_x = mp->carry_y = mp->carry_wheel = 0.0f;
}

void motion_update(motion_processor_t *mp, const float theta[3], uint32_t dt_ms,
                   motion_output_t *out)
{
    const motion_config_t *cfg = &mp->cfg;

    /* How long has the ball been still? */
    float magnitude = sqrtf(theta[0] * theta[0] + theta[1] * theta[1] + theta[2] * theta[2]);
    if (magnitude < mp->still_rad_per_ms * (float)dt_ms) {
        mp->still_ms += dt_ms;
    } else {
        mp->still_ms = 0;
    }

    float point[3] = {0.0f, 0.0f, 0.0f};    /* rotation routed to the pointer */
    float twist = 0.0f;                     /* rotation routed to the wheel   */

    if (!cfg->gating_enabled) {
        point[0] = theta[0];
        point[1] = theta[1];
        twist = theta[2];

    } else if (mp->mode == MOTION_IDLE) {
        for (int i = 0; i < 3; i++) {
            mp->pending[i] += theta[i];
        }
        float roll = hypotf(mp->pending[0], mp->pending[1]);
        float spin = fabsf(mp->pending[2]);

        bool looks_like_scroll = spin > cfg->scroll_ratio * roll;

        if (hypotf(roll, spin) >= mp->decide_angle_rad) {
            /* Decide, then release what was collected (and not yet sent)
             * so nothing is lost. */
            if (looks_like_scroll) {
                mp->mode = MOTION_SCROLL;
                twist = mp->pending[2];
            } else {
                mp->mode = MOTION_POINTER;
                point[0] = mp->pending[0] - mp->sent[0];
                point[1] = mp->pending[1] - mp->sent[1];
            }
            mp->pending[0] = mp->pending[1] = mp->pending[2] = 0.0f;
            mp->sent[0] = mp->sent[1] = 0.0f;
        } else if (cfg->pointer_first && !looks_like_scroll) {
            /* Probably pointing: output what was collected so far now. */
            point[0] = mp->pending[0] - mp->sent[0];
            point[1] = mp->pending[1] - mp->sent[1];
            mp->sent[0] = mp->pending[0];
            mp->sent[1] = mp->pending[1];
        } else if (mp->still_ms >= cfg->release_ms) {
            /* Only a tiny jitter happened: forget it. */
            mp->pending[0] = mp->pending[1] = mp->pending[2] = 0.0f;
            mp->sent[0] = mp->sent[1] = 0.0f;
        }

    } else {
        if (mp->mode == MOTION_POINTER) {
            point[0] = theta[0];
            point[1] = theta[1];
        } else {
            twist = theta[2];
        }
        if (mp->still_ms >= cfg->release_ms) {
            mp->mode = MOTION_IDLE;
        }
    }

    /*
     * Rotation -> output.  The pointer follows the top of the ball, whose
     * surface moves by theta x (0, 0, R) = (theta_y R, -theta_x R, 0).
     * HID +y is down the screen, i.e. toward the user (-y in our frame), so
     *   dx = +theta_y * R,  dy = +theta_x * R.
     * A counter-clockwise twist (theta_z > 0) gives a positive wheel value
     * (scroll up), so clockwise scrolls down.
     */
    float sx = cfg->invert_x ? -1.0f : 1.0f;
    float sy = cfg->invert_y ? -1.0f : 1.0f;
    float sw = cfg->invert_scroll ? -1.0f : 1.0f;

    out->dx = take_whole(&mp->carry_x, sx * point[1] * mp->pointer_per_rad);
    out->dy = take_whole(&mp->carry_y, sy * point[0] * mp->pointer_per_rad);
    out->wheel_hires = take_whole(&mp->carry_wheel, sw * twist * mp->wheel_per_rad);
}
