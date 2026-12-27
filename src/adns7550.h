/*
 * adns7550.h - Driver for the Avago ADNS-7550 laser mouse sensor.
 *
 * Only what this project needs: power-up, resolution, laser power and
 * motion burst reads.  Register numbers and timing are from the Avago
 * datasheet (AV02-0257EN).
 */
#ifndef ADNS7550_H
#define ADNS7550_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"

typedef struct {
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef *ncs_port;
    uint16_t ncs_pin;
    GPIO_TypeDef *motion_port;
    uint16_t motion_pin;
    bool ok;                /* set by adns7550_init() if the sensor answered */
} adns7550_t;

typedef struct {
    int16_t dx;             /* counts since the previous read, +/-2047      */
    int16_t dy;
    bool moved;             /* MOT bit: the sensor saw motion since last read */
    bool overflow;          /* the 12-bit accumulators overflowed: data lost */
    bool laser_fault;       /* VCSEL shorted or laser power settings invalid */
} adns7550_motion_t;

/* Power the sensor up and configure it.  Returns false if it does not
 * respond with the right product ID.  Takes about 50 ms. */
bool adns7550_init(adns7550_t *sensor);

/* True when the sensor's MOTION pin says new data is waiting. */
bool adns7550_motion_pending(const adns7550_t *sensor);

/* Burst-read and clear the motion registers. */
void adns7550_read_motion(adns7550_t *sensor, adns7550_motion_t *motion);

/* Burst-read two sensors at the same time.  They must be on different SPI
 * peripherals (otherwise this falls back to one after the other).  A
 * sensor that failed to start is not read and gets zero motion; so is one
 * with no motion pending, unless `poll` is true (then the MOTION pin is
 * ignored, for diagnostics).  About 70 us for both at 656 kHz.  Returns
 * true if at least one sensor was read. */
bool adns7550_read_motion_pair(adns7550_t *a, adns7550_t *b,
                               adns7550_motion_t *ma, adns7550_motion_t *mb, bool poll);

#endif /* ADNS7550_H */
