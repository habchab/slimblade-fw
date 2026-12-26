/*
 * buttons.h - The four switches around the ball, debounced.
 */
#ifndef BUTTONS_H
#define BUTTONS_H

#include <stdint.h>

/* Call every millisecond (once per USB frame).  Returns the HID button bit mask (see config.h). */
uint8_t buttons_update(void);

#endif /* BUTTONS_H */
