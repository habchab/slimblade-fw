/*
 * buttons.c - Debounce the four switches and map them to HID buttons.
 *
 * Debouncing, chosen by BUTTON_DEBOUNCE_EAGER in config.h:
 *
 *   eager (1, default, no added latency): a change is reported at once,
 *     then the switch is ignored for BUTTON_DEBOUNCE_MS while its contacts
 *     bounce.
 *   integrating (0): a change is reported only after the raw input has
 *     held the new level for BUTTON_DEBOUNCE_MS in a row.  Immune to
 *     single glitches, but every click and release arrives that much later.
 *
 * Called once per USB frame, i.e. every millisecond.
 */
#include "buttons.h"

#include <stdbool.h>
#include "board.h"
#include "config.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    uint8_t action;         /* HID button bit this switch sends */
    bool pressed;           /* debounced state                  */
    uint8_t counter;        /* eager: lock-out ms left; integrating: ms
                               the raw input has disagreed             */
} button_t;

static button_t buttons[] = {
    {BUTTON_S1_PORT, BUTTON_S1_PIN, BUTTON_S1_ACTION, false, 0},
    {BUTTON_S2_PORT, BUTTON_S2_PIN, BUTTON_S2_ACTION, false, 0},
    {BUTTON_S3_PORT, BUTTON_S3_PIN, BUTTON_S3_ACTION, false, 0},
    {BUTTON_S4_PORT, BUTTON_S4_PIN, BUTTON_S4_ACTION, false, 0},
};

#define BUTTON_COUNT (sizeof(buttons) / sizeof(buttons[0]))

uint8_t buttons_update(void)
{
    uint8_t mask = 0;

    for (unsigned i = 0; i < BUTTON_COUNT; i++) {
        button_t *b = &buttons[i];
        /* Switches pull the input to ground when pressed. */
        bool raw = HAL_GPIO_ReadPin(b->port, b->pin) == GPIO_PIN_RESET;

#if BUTTON_DEBOUNCE_EAGER
        if (b->counter > 0) {
            b->counter--;                       /* still bouncing: ignore */
        } else if (raw != b->pressed) {
            b->pressed = raw;
            b->counter = BUTTON_DEBOUNCE_MS;
        }
#else
        if (raw == b->pressed) {
            b->counter = 0;
        } else if (++b->counter >= BUTTON_DEBOUNCE_MS) {
            b->pressed = raw;
            b->counter = 0;
        }
#endif

        if (b->pressed) {
            mask |= b->action;
        }
    }
    return mask;
}
