/*
 * adns7550.c - Driver for the Avago ADNS-7550 laser mouse sensor.
 */
#include "adns7550.h"
#include "board.h"
#include "config.h"

/* ---- Registers ---------------------------------------------------------- */
#define REG_PRODUCT_ID          0x00
#define REG_MOTION              0x02
#define REG_DELTA_X_L           0x03
#define REG_DELTA_Y_L           0x04
#define REG_DELTA_XY_H          0x05
#define REG_LASER_CTRL0         0x1a
#define REG_LSRPWR_CFG0         0x1c
#define REG_LSRPWR_CFG1         0x1d
#define REG_LASER_CTRL1         0x1f
#define REG_OBSERVATION         0x2e
#define REG_H_RESOLUTION        0x36
#define REG_POWER_UP_RESET      0x3a
#define REG_INVERSE_PRODUCT_ID  0x3f
#define REG_MOTION_BURST        0x42

#define PRODUCT_ID              0x32
#define INVERSE_PRODUCT_ID      0xcd
#define POWER_UP_RESET_VALUE    0x5a

#define MOTION_BIT_MOT          0x80
#define MOTION_BIT_OVF          0x10
#define MOTION_BIT_LP_VALID     0x08
#define MOTION_BIT_FAULT        0x04

#define WRITE_FLAG              0x80   /* MSB of the address byte = write */

/* ---- Serial port timing (datasheet "AC Electrical Specifications") ------ */
#define T_SRAD_US               4      /* read: address -> first data bit    */
#define T_SCLK_NCS_WRITE_US     20     /* write: last bit -> NCS high        */
#define T_SWW_US                30     /* write -> next write                */
#define T_SRR_US                1      /* read -> next command (0.5 us)      */
#define T_BEXIT_US              1      /* burst: NCS high time (0.5 us)      */
#define T_WAKEUP_MS             23     /* reset -> valid motion              */

/* ---- Low-level helpers -------------------------------------------------- */

static void chip_select(const adns7550_t *s)
{
    HAL_GPIO_WritePin(s->ncs_port, s->ncs_pin, GPIO_PIN_RESET);
}

static void chip_deselect(const adns7550_t *s)
{
    HAL_GPIO_WritePin(s->ncs_port, s->ncs_pin, GPIO_PIN_SET);
}

/* Clock one byte out and one byte in. */
static uint8_t transfer(const adns7550_t *s, uint8_t out)
{
    uint8_t in = 0;
    HAL_SPI_TransmitReceive(s->spi, &out, &in, 1, 10);
    return in;
}

static void write_register(const adns7550_t *s, uint8_t reg, uint8_t value)
{
    chip_select(s);
    transfer(s, reg | WRITE_FLAG);
    transfer(s, value);
    board_delay_us(T_SCLK_NCS_WRITE_US);
    chip_deselect(s);
    board_delay_us(T_SWW_US - T_SCLK_NCS_WRITE_US);
}

static uint8_t read_register(const adns7550_t *s, uint8_t reg)
{
    chip_select(s);
    transfer(s, reg);
    board_delay_us(T_SRAD_US);
    uint8_t value = transfer(s, 0x00);
    chip_deselect(s);
    board_delay_us(T_SRR_US);
    return value;
}

/* Delta X and Y are 12-bit two's complement numbers split over 3 bytes. */
static int16_t sign_extend_12bit(uint16_t raw)
{
    return (raw & 0x800) ? (int16_t)(raw - 0x1000) : (int16_t)raw;
}

/* ---- Public API --------------------------------------------------------- */

bool adns7550_init(adns7550_t *s)
{
    /* Datasheet "Power up" sequence. */
    chip_deselect(s);                                  /* reset the serial port */
    board_delay_us(10);
    chip_select(s);
    board_delay_us(10);
    chip_deselect(s);

    write_register(s, REG_POWER_UP_RESET, POWER_UP_RESET_VALUE);
    HAL_Delay(T_WAKEUP_MS + 2);

    /* The observation register self-test: clear it, wait, all of bits 0-3
     * must come back set (the study saw this take ~0.9 ms). */
    write_register(s, REG_OBSERVATION, 0x00);
    HAL_Delay(2);
    uint8_t observation = read_register(s, REG_OBSERVATION);

    /* Read the motion registers once, regardless of the MOTION pin. */
    (void)read_register(s, REG_MOTION);
    (void)read_register(s, REG_DELTA_X_L);
    (void)read_register(s, REG_DELTA_Y_L);
    (void)read_register(s, REG_DELTA_XY_H);

    /* Undocumented register writes required by the datasheet, verbatim. */
    write_register(s, 0x3c, 0x27);
    write_register(s, 0x22, 0x0a);
    write_register(s, 0x21, 0x01);
    write_register(s, 0x3c, 0x32);
    write_register(s, 0x23, 0x20);
    write_register(s, 0x3c, 0x05);
    write_register(s, 0x37, 0xb9);

    /* Laser power: see the warning in config.h. */
    write_register(s, REG_LASER_CTRL0, ADNS7550_LASER_CTRL0);
    write_register(s, REG_LASER_CTRL1, ADNS7550_LASER_CTRL1);
    write_register(s, REG_LSRPWR_CFG0, ADNS7550_LSRPWR_CFG0);
    write_register(s, REG_LSRPWR_CFG1, ADNS7550_LSRPWR_CFG1);

    write_register(s, REG_H_RESOLUTION, ADNS7550_RESOLUTION);

    uint8_t id = read_register(s, REG_PRODUCT_ID);
    uint8_t inverse_id = read_register(s, REG_INVERSE_PRODUCT_ID);

    s->ok = (id == PRODUCT_ID) && (inverse_id == INVERSE_PRODUCT_ID) &&
            ((observation & 0x0f) == 0x0f);
    return s->ok;
}

bool adns7550_motion_pending(const adns7550_t *s)
{
    return HAL_GPIO_ReadPin(s->motion_port, s->motion_pin) == GPIO_PIN_RESET;
}

/*
 * Motion burst: after the 0x42 address the sensor streams Motion,
 * Delta_X_L, Delta_Y_L, Delta_XY_H, ... ; we stop after the fourth byte.
 * Takes about 70 us at 656 kHz.
 */
void adns7550_read_motion(adns7550_t *s, adns7550_motion_t *m)
{
    chip_select(s);
    transfer(s, REG_MOTION_BURST);
    board_delay_us(T_SRAD_US);
    uint8_t motion = transfer(s, 0x00);
    uint8_t x_low = transfer(s, 0x00);
    uint8_t y_low = transfer(s, 0x00);
    uint8_t xy_high = transfer(s, 0x00);
    chip_deselect(s);
    board_delay_us(T_BEXIT_US);

    uint16_t x_raw = (uint16_t)(((xy_high & 0xf0) << 4) | x_low);
    uint16_t y_raw = (uint16_t)(((xy_high & 0x0f) << 8) | y_low);

    bool has_motion = (motion & MOTION_BIT_MOT) != 0;
    m->dx = has_motion ? sign_extend_12bit(x_raw) : 0;
    m->dy = has_motion ? sign_extend_12bit(y_raw) : 0;
    m->overflow = (motion & MOTION_BIT_OVF) != 0;
    m->laser_fault = (motion & MOTION_BIT_FAULT) != 0 ||
                     (motion & MOTION_BIT_LP_VALID) == 0;
}
