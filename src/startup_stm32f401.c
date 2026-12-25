/*
 * startup_stm32f401.c - Vector table and reset handler, in C.
 *
 * Replaces ST's assembly startup file.  On reset the CPU loads the stack
 * pointer from vector 0 and jumps to Reset_Handler (vector 1), which:
 *   1. copies initialised data (.data) from flash to RAM,
 *   2. zeroes .bss,
 *   3. calls SystemInit() (FPU on, from ST's system_stm32f4xx.c),
 *   4. runs C library constructors and calls main().
 */
#include <stdint.h>
#include "stm32f4xx.h"

/* Symbols defined by the linker script. */
extern uint32_t _estack;
extern uint32_t _sidata, _sdata, _edata;   /* .data: load address, start, end */
extern uint32_t _sbss, _ebss;              /* .bss: start, end                */

extern int main(void);
extern void SystemInit(void);
extern void __libc_init_array(void);

void Reset_Handler(void);

/* Any interrupt without its own handler ends up here. */
void Default_Handler(void)
{
    for (;;) {
    }
}

/* Handlers implemented in stm32f4xx_it.c (weak defaults fall back to
 * Default_Handler if a handler is not written). */
#define WEAK_ALIAS __attribute__((weak, alias("Default_Handler")))
void NMI_Handler(void) WEAK_ALIAS;
void HardFault_Handler(void) WEAK_ALIAS;
void MemManage_Handler(void) WEAK_ALIAS;
void BusFault_Handler(void) WEAK_ALIAS;
void UsageFault_Handler(void) WEAK_ALIAS;
void SVC_Handler(void) WEAK_ALIAS;
void DebugMon_Handler(void) WEAK_ALIAS;
void PendSV_Handler(void) WEAK_ALIAS;
void SysTick_Handler(void) WEAK_ALIAS;
void OTG_FS_IRQHandler(void) WEAK_ALIAS;

/* 16 Cortex-M4 system vectors + 85 STM32F401 peripheral interrupts. */
#define VECTOR_COUNT (16 + 85)

typedef void (*vector_t)(void);

/*
 * The table is placed at the start of flash by the linker script.
 * Every entry defaults to Default_Handler; the ones we use are set by
 * index (16 + IRQ number for peripheral interrupts).
 */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Woverride-init"
__attribute__((section(".isr_vector"), used))
const vector_t vector_table[VECTOR_COUNT] = {
    [0 ... VECTOR_COUNT - 1] = Default_Handler,

    [0]  = (vector_t)&_estack,     /* initial stack pointer */
    [1]  = Reset_Handler,
    [2]  = NMI_Handler,
    [3]  = HardFault_Handler,
    [4]  = MemManage_Handler,
    [5]  = BusFault_Handler,
    [6]  = UsageFault_Handler,
    [7]  = 0, [8] = 0, [9] = 0, [10] = 0,    /* reserved */
    [11] = SVC_Handler,
    [12] = DebugMon_Handler,
    [13] = 0,                                 /* reserved */
    [14] = PendSV_Handler,
    [15] = SysTick_Handler,

    [16 + OTG_FS_IRQn] = OTG_FS_IRQHandler,
};
#pragma GCC diagnostic pop

void Reset_Handler(void)
{
    uint32_t *src = &_sidata;
    for (uint32_t *dst = &_sdata; dst < &_edata; ) {
        *dst++ = *src++;
    }
    for (uint32_t *dst = &_sbss; dst < &_ebss; ) {
        *dst++ = 0;
    }

    SystemInit();
    __libc_init_array();
    main();

    for (;;) {      /* main() should never return */
    }
}
