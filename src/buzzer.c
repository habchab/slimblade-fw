/*
 * buzzer.c - see buzzer.h.  Registers are used directly; the HAL timer
 * module is not part of this build.
 */
#include "buzzer.h"

#include "board.h"
#include "config.h"

_Static_assert(BUZZER_CLICK_CYCLES >= 1 && BUZZER_CLICK_CYCLES <= 256,
               "TIM1's repetition counter is 8 bits");
_Static_assert(BUZZER_FREQ_HZ >= 1300 && BUZZER_FREQ_HZ <= 20000,
               "ARR is 16 bits at 84 MHz; above 20 kHz nothing is audible");

void buzzer_init(void)
{
    __HAL_RCC_TIM1_CLK_ENABLE();

    /* TIM1 runs from APB2: twice PCLK2 if APB2 is divided (RM0368 6.2). */
    uint32_t clock = HAL_RCC_GetPCLK2Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE2) != RCC_CFGR_PPRE2_DIV1) {
        clock *= 2;
    }
    uint32_t period = clock / BUZZER_FREQ_HZ;

    TIM1->CR1 = TIM_CR1_OPM | TIM_CR1_ARPE;     /* stop by itself at the end */
    TIM1->PSC = 0;
    TIM1->ARR = period - 1;
    TIM1->CCR1 = period / 2;                    /* 50% duty */
    TIM1->RCR = BUZZER_CLICK_CYCLES - 1;        /* periods per click - 1 */
    /* PWM mode 2: inactive while CNT < CCR1.  The counter rests at 0, so
     * the pin rests inactive between clicks. */
    TIM1->CCMR1 = (7u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM1->CCER = TIM_CCER_CC1E | (BUZZER_ACTIVE_LOW ? TIM_CCER_CC1P : 0);
    TIM1->EGR = TIM_EGR_UG;                     /* load PSC, ARR, RCR, CCR1 */
    TIM1->SR = 0;
    TIM1->BDTR = TIM_BDTR_MOE;                  /* advanced timer: enable outputs */

    GPIO_InitTypeDef io = {
        .Pin = BUZZER_PIN,
        .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_LOW,
        .Alternate = BUZZER_AF,
    };
    HAL_GPIO_Init(BUZZER_PORT, &io);
}

bool buzzer_click(void)
{
    if (TIM1->CR1 & TIM_CR1_CEN) {
        return false;
    }
    TIM1->CR1 |= TIM_CR1_CEN;
    return true;
}
