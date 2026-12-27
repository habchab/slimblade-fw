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

/* Decode the first four bytes of a motion burst. */
static void decode_burst(const uint8_t b[4], adns7550_motion_t *m)
{
    uint8_t motion = b[0], x_low = b[1], y_low = b[2], xy_high = b[3];
    uint16_t x_raw = (uint16_t)(((xy_high & 0xf0) << 4) | x_low);
    uint16_t y_raw = (uint16_t)(((xy_high & 0x0f) << 8) | y_low);

    bool has_motion = (motion & MOTION_BIT_MOT) != 0;
    m->dx = has_motion ? sign_extend_12bit(x_raw) : 0;
    m->dy = has_motion ? sign_extend_12bit(y_raw) : 0;
    m->moved = has_motion;
    m->overflow = (motion & MOTION_BIT_OVF) != 0;
    m->laser_fault = (motion & MOTION_BIT_FAULT) != 0 ||
                     (motion & MOTION_BIT_LP_VALID) == 0;
}

static const adns7550_motion_t no_motion = {0};

/*
 * Motion burst on up to two sensors at once.
 *
 * After the 0x42 address each sensor streams Motion, Delta_X_L, Delta_Y_L,
 * Delta_XY_H, ...; we stop after the fourth byte.  The two sensors sit on
 * separate SPI peripherals running at the same clock, so every byte is
 * started on both and then collected from both: the pair takes as long as
 * one sensor would.  Registers are used directly (not HAL_SPI_*) because
 * the HAL's per-call overhead is several microseconds per byte.
 */
static void burst_pair(adns7550_t *a, adns7550_t *b, uint8_t out_a[4], uint8_t out_b[4])
{
    SPI_TypeDef *spi[2] = {a ? a->spi->Instance : NULL, b ? b->spi->Instance : NULL};
    uint8_t *out[2] = {out_a, out_b};

    for (int i = 0; i < 2; i++) {
        if (spi[i]) {
            while (spi[i]->SR & SPI_SR_RXNE) {
                (void)spi[i]->DR;               /* drop any stale byte */
            }
        }
    }
    if (a) {
        chip_select(a);
    }
    if (b) {
        chip_select(b);
    }

    for (int n = 0; n < 5; n++) {               /* address byte + 4 data bytes */
        if (n == 1) {
            board_delay_us(T_SRAD_US);          /* address -> first data bit */
        }
        uint8_t tx = (n == 0) ? REG_MOTION_BURST : 0x00;
        for (int i = 0; i < 2; i++) {
            if (spi[i]) {
                while (!(spi[i]->SR & SPI_SR_TXE)) {
                }
                *(volatile uint8_t *)&spi[i]->DR = tx;
            }
        }
        for (int i = 0; i < 2; i++) {
            if (spi[i]) {
                while (!(spi[i]->SR & SPI_SR_RXNE)) {
                }
                uint8_t rx = *(volatile uint8_t *)&spi[i]->DR;
                if (n > 0) {
                    out[i][n - 1] = rx;
                }
            }
        }
    }

    if (a) {

        chip_deselect(a);

    }
    if (b) {
        chip_deselect(b);
    }
    board_delay_us(T_BEXIT_US);
}

void adns7550_read_motion(adns7550_t *s, adns7550_motion_t *m)
{
    uint8_t burst[4];
    burst_pair(s, NULL, burst, NULL);
    decode_burst(burst, m);
}

bool adns7550_read_motion_pair(adns7550_t *a, adns7550_t *b,
                               adns7550_motion_t *ma, adns7550_motion_t *mb, bool poll)
{
    bool read_a = a->ok && (poll || adns7550_motion_pending(a));
    bool read_b = b->ok && (poll || adns7550_motion_pending(b));
    *ma = no_motion;
    *mb = no_motion;

    if (a->spi->Instance == b->spi->Instance) {     /* shared bus: one at a time */
        if (read_a) {
            adns7550_read_motion(a, ma);
        }
        if (read_b) {
            adns7550_read_motion(b, mb);
        }
        return read_a || read_b;
    }
    if (!read_a && !read_b) {
        return false;
    }
    uint8_t burst_a[4], burst_b[4];
    burst_pair(read_a ? a : NULL, read_b ? b : NULL, burst_a, burst_b);
    if (read_a) {
        decode_burst(burst_a, ma);
    }
    if (read_b) {
        decode_burst(burst_b, mb);
    }
    return true;
}
