/*
 * stm32f401cc.ld - Memory layout for the STM32F401CC (256 kB flash, 64 kB RAM).
 *
 * Use STM32F401CE (512 kB / 96 kB) values here if your board has that chip;
 * the firmware is far smaller than either.
 */

ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 256K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 64K
}

/* The stack starts at the top of RAM and grows down. */
_estack = ORIGIN(RAM) + LENGTH(RAM);

/* Fail the link if less than this is left for heap + stack. */
_min_stack_and_heap = 0x1000;

SECTIONS
{
    /* Vector table first: the CPU reads it from address 0 at reset. */
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > FLASH

    /* Code and read-only data. */
    .text :
    {
        . = ALIGN(4);
        *(.text*)
        *(.rodata*)
        KEEP(*(.init))
        KEEP(*(.fini))
        . = ALIGN(4);
    } > FLASH

    /* C++/libc constructor tables used by __libc_init_array(). */
    .preinit_array : { PROVIDE_HIDDEN(__preinit_array_start = .); KEEP(*(.preinit_array*)); PROVIDE_HIDDEN(__preinit_array_end = .); } > FLASH
    .init_array    : { PROVIDE_HIDDEN(__init_array_start = .); KEEP(*(SORT(.init_array.*))); KEEP(*(.init_array*)); PROVIDE_HIDDEN(__init_array_end = .); } > FLASH
    .fini_array    : { PROVIDE_HIDDEN(__fini_array_start = .); KEEP(*(SORT(.fini_array.*))); KEEP(*(.fini_array*)); PROVIDE_HIDDEN(__fini_array_end = .); } > FLASH

    /* Exception unwinding tables (from libgcc / newlib). */
    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
    .ARM.exidx : { __exidx_start = .; *(.ARM.exidx*); __exidx_end = .; } > FLASH

    /* Initialised variables: live in RAM, initial values stored in flash. */
    _sidata = LOADADDR(.data);
    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH

    /* Zero-initialised variables. */
    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        __bss_start__ = _sbss;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
        __bss_end__ = _ebss;
    } > RAM

    /* Heap starts after .bss (newlib's _sbrk uses `end`). */
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);

    ASSERT(ORIGIN(RAM) + LENGTH(RAM) - . >= _min_stack_and_heap, "Not enough RAM left for stack and heap")

    .ARM.attributes 0 : { *(.ARM.attributes) }
}
