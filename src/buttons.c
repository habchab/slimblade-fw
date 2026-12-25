/*
 * buttons.c - Debounce the four switches and map them to HID buttons.
 *
 * Debouncing: a switch's reported state only changes after its raw input
 * has held the new level for BUTTON_DEBOUNCE_MS consecutive milliseconds.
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
    uint8_t counter;        /* ms the raw input has disagreed   */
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

        if (raw == b->pressed) {
            b->counter = 0;
        } else if (++b->counter >= BUTTON_DEBOUNCE_MS) {
            b->pressed = raw;
            b->counter = 0;
        }

        if (b->pressed) {
            mask |= b->action;
        }
    }
    return mask;
}
