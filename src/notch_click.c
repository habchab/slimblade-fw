/*
 * notch_click.c - see notch_click.h.
 */
#include "notch_click.h"

#include "motion.h"     /* WHEEL_HIRES_PER_NOTCH */

void notch_click_init(notch_click_t *n)
{
    n->since_click = 0;
}

uint32_t notch_click_update(notch_click_t *n, int32_t wheel_hires)
{
    n->since_click += wheel_hires;
    uint32_t clicks = 0;
    while (n->since_click >= WHEEL_HIRES_PER_NOTCH) {
        n->since_click -= WHEEL_HIRES_PER_NOTCH;
        clicks++;
    }
    while (n->since_click <= -WHEEL_HIRES_PER_NOTCH) {
        n->since_click += WHEEL_HIRES_PER_NOTCH;
        clicks++;
    }
    return clicks;
}
