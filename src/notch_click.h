/*
 * notch_click.h - Turn smooth high-resolution scrolling into "notches",
 *                 for the buzzer's click (like a detented wheel).
 *
 * A click comes every full notch of travel (WHEEL_HIRES_PER_NOTCH) away
 * from where the previous click was, in either direction.  So the
 * imaginary detents sit at the last click +/- one notch: wobbling around
 * one spot does not chatter, and reversing clicks after one notch back.
 * Partial notches carry over between gestures, as the host's do.
 */
#ifndef NOTCH_CLICK_H
#define NOTCH_CLICK_H

#include <stdint.h>

typedef struct {
    int32_t since_click;    /* 1/120 notch units since the last click */
} notch_click_t;

void notch_click_init(notch_click_t *n);

/* Add wheel motion (1/120 notch units, either sign).  Returns how many
 * notches were completed: the number of clicks due. */
uint32_t notch_click_update(notch_click_t *n, int32_t wheel_hires);

#endif /* NOTCH_CLICK_H */
