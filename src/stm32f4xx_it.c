/*
 * stm32f4xx_it.c - Interrupt handlers.
 *
 * Only two interrupts do real work: SysTick (the HAL millisecond tick) and
 * the USB peripheral.  Faults stop the firmware with a blinking LED.
 */
#include "stm32f4xx_hal.h"
#include "board.h"

extern PCD_HandleTypeDef usb_pcd;

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void OTG_FS_IRQHandler(void)
{
    HAL_PCD_IRQHandler(&usb_pcd);
}

void NMI_Handler(void)        { }
void HardFault_Handler(void)  { board_panic(); }
void MemManage_Handler(void)  { board_panic(); }
void BusFault_Handler(void)   { board_panic(); }
void UsageFault_Handler(void) { board_panic(); }
void SVC_Handler(void)        { }
void DebugMon_Handler(void)   { }
void PendSV_Handler(void)     { }
