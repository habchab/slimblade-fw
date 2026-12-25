/*
 * board.c - Clock tree, GPIO and SPI set-up for the STM32F401.
 */
#include "board.h"

SPI_HandleTypeDef board_spi_a;
SPI_HandleTypeDef board_spi_b;

/*
 * 25 MHz HSE -> PLL -> 84 MHz SYSCLK and 48 MHz USB clock.
 *   VCO in  = 25 MHz / M(25)  = 1 MHz
 *   VCO out = 1 MHz  * N(336) = 336 MHz
 *   SYSCLK  = 336 / P(4)      = 84 MHz   (F401 maximum)
 *   USB     = 336 / Q(7)      = 48 MHz   (must be exactly 48 MHz)
 *   APB1    = 84 / 2          = 42 MHz   (maximum 42 MHz)
 *   APB2    = 84 / 1          = 84 MHz
 */
static void clock_init(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 25;
    osc.PLL.PLLN = 336;
    osc.PLL.PLLP = RCC_PLLP_DIV4;
    osc.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        board_panic();
    }

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) {
        board_panic();
    }
}

/* The DWT cycle counter gives cheap, accurate microsecond delays. */
static void microsecond_timer_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void board_delay_us(uint32_t us)
{
    const uint32_t start = DWT->CYCCNT;
    const uint32_t cycles = us * (SystemCoreClock / 1000000u);
    while ((DWT->CYCCNT - start) < cycles) {
        /* wait; unsigned subtraction handles counter wrap-around */
    }
}

static void gpio_output(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState initial)
{
    GPIO_InitTypeDef init = {0};
    HAL_GPIO_WritePin(port, pin, initial);      /* set level before enabling */
    init.Pin = pin;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(port, &init);
}

static void gpio_input_pullup(GPIO_TypeDef *port, uint16_t pin)
{
    GPIO_InitTypeDef init = {0};
    init.Pin = pin;
    init.Mode = GPIO_MODE_INPUT;
    init.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(port, &init);
}

static void gpio_spi(GPIO_TypeDef *port, uint16_t pin, uint8_t alternate)
{
    GPIO_InitTypeDef init = {0};
    init.Pin = pin;
    init.Mode = GPIO_MODE_AF_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_HIGH;
    init.Alternate = alternate;
    HAL_GPIO_Init(port, &init);
}

/*
 * ADNS-7550 serial port: SPI mode 3 (clock idles high, data captured on
 * the rising edge), MSB first, at most 1 MHz.  NCS is driven by software
 * because the sensor needs it held across multi-byte bursts.
 */
static void spi_init(SPI_HandleTypeDef *spi, SPI_TypeDef *instance, uint32_t prescaler)
{
    spi->Instance = instance;
    spi->Init.Mode = SPI_MODE_MASTER;
    spi->Init.Direction = SPI_DIRECTION_2LINES;
    spi->Init.DataSize = SPI_DATASIZE_8BIT;
    spi->Init.CLKPolarity = SPI_POLARITY_HIGH;
    spi->Init.CLKPhase = SPI_PHASE_2EDGE;
    spi->Init.NSS = SPI_NSS_SOFT;
    spi->Init.BaudRatePrescaler = prescaler;
    spi->Init.FirstBit = SPI_FIRSTBIT_MSB;
    spi->Init.TIMode = SPI_TIMODE_DISABLE;
    spi->Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    spi->Init.CRCPolynomial = 10;
    if (HAL_SPI_Init(spi) != HAL_OK) {
        board_panic();
    }
    __HAL_SPI_ENABLE(spi);
}

void board_init(void)
{
    HAL_Init();                 /* also starts the 1 ms SysTick */
    clock_init();
    microsecond_timer_init();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();

    /* Chip selects start inactive (high). */
    gpio_output(SENSOR_A_NCS_PORT, SENSOR_A_NCS_PIN, GPIO_PIN_SET);
    gpio_output(SENSOR_B_NCS_PORT, SENSOR_B_NCS_PIN, GPIO_PIN_SET);

    gpio_spi(SENSOR_A_SCK_PORT, SENSOR_A_SCK_PIN, SENSOR_A_SPI_AF);
    gpio_spi(SENSOR_A_MISO_PORT, SENSOR_A_MISO_PIN, SENSOR_A_SPI_AF);
    gpio_spi(SENSOR_A_MOSI_PORT, SENSOR_A_MOSI_PIN, SENSOR_A_SPI_AF);
    gpio_spi(SENSOR_B_SCK_PORT, SENSOR_B_SCK_PIN, SENSOR_B_SPI_AF);
    gpio_spi(SENSOR_B_MISO_PORT, SENSOR_B_MISO_PIN, SENSOR_B_SPI_AF);
    gpio_spi(SENSOR_B_MOSI_PORT, SENSOR_B_MOSI_PIN, SENSOR_B_SPI_AF);

    /* MOTION is open-drain-ish active low on the sensor; pull it up. */
    gpio_input_pullup(SENSOR_A_MOTION_PORT, SENSOR_A_MOTION_PIN);
    gpio_input_pullup(SENSOR_B_MOTION_PORT, SENSOR_B_MOTION_PIN);

    gpio_input_pullup(BUTTON_S1_PORT, BUTTON_S1_PIN);
    gpio_input_pullup(BUTTON_S2_PORT, BUTTON_S2_PIN);
    gpio_input_pullup(BUTTON_S3_PORT, BUTTON_S3_PIN);
    gpio_input_pullup(BUTTON_S4_PORT, BUTTON_S4_PIN);

    gpio_output(LED_PORT, LED_PIN, LED_ACTIVE_LOW ? GPIO_PIN_SET : GPIO_PIN_RESET);

    spi_init(&board_spi_a, SENSOR_A_SPI, SENSOR_A_SPI_PRESCALER);
    spi_init(&board_spi_b, SENSOR_B_SPI, SENSOR_B_SPI_PRESCALER);
}

void board_led(bool on)
{
    bool level = LED_ACTIVE_LOW ? !on : on;
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void board_panic(void)
{
    __disable_irq();
    for (;;) {
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        for (volatile uint32_t i = 0; i < 400000u; i++) {
            /* crude delay: SysTick is off with interrupts disabled */
        }
    }
}
