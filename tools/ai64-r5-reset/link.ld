/* R5F view with ti,loczrama = 1: ATCM at 0x0 (32 KiB, code + vectors), BTCM at 0x41010000 (32 KiB, data/stack/mailbox). */
MEMORY
{
    ATCM (rx)  : ORIGIN = 0x00000000, LENGTH = 0x8000
    BTCM (rw)  : ORIGIN = 0x41010100, LENGTH = 0x7f00
}
ENTRY(_vectors)
SECTIONS
{
    .text : { KEEP(*(.vectors)) *(.text .text.*) *(.rodata .rodata.*) } > ATCM
    .data : { *(.data .data.*) } > BTCM AT > ATCM
    .bss (NOLOAD) : { *(.bss .bss.*) *(COMMON) } > BTCM
    /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) *(.comment) }
}
/* 0x100 bytes at the start of BTCM hold the debug mailbox (see main.rs), the stack grows down from the end. */
_stack_top = 0x41018000;
