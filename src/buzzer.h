/*
 * buzzer.h - Short clicks on the SlimBlade's buzzer.
 *
 * A click is a burst of BUZZER_CLICK_CYCLES square-wave periods at
 * BUZZER_FREQ_HZ, made entirely by TIM1 (one-pulse mode + repetition
 * counter): no interrupts, no CPU time, nothing to stop afterwards.
 * The pin must be TIM1_CH1 (PA8, AF1); see board.h.
 */
#ifndef BUZZER_H
#define BUZZER_H

#include <stdbool.h>

void buzzer_init(void);

/* Start a click.  Returns false (and does nothing) if one is still
 * sounding: very fast scrolling then clicks at the burst rate. */
bool buzzer_click(void);

#endif /* BUZZER_H */
