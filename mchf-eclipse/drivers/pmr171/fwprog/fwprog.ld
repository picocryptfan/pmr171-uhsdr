/* The serial update's writer: ITCM for code, vectors and constants, DTCM for data, buffers and
   the stack. The first 4 KB of DTCM hold the handoff block (firmware/fwwriter/fw_handoff.h).
   tools/check-pmr171-layout.sh checks every section stays in these two. */
MEMORY
{
    itcm (rx)  : ORIGIN = 0x00000000, LENGTH = 64K
    dtcm (rw)  : ORIGIN = 0x20001000, LENGTH = 124K
}
ENTRY(fp_reset)
_estack = ORIGIN(dtcm) + LENGTH(dtcm);
SECTIONS
{
    .isr_vector : { KEEP(*(.isr_vector)) } > itcm
    .text : { *(.text*) . = ALIGN(4); } > itcm
    .rodata : { *(.rodata*) . = ALIGN(4); } > itcm   /* apart from .text: the layout check disassembles code only */
    .ARM.exidx : { *(.ARM.exidx*) } > itcm
    _sidata = LOADADDR(.data);
    .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > dtcm AT> itcm
    .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > dtcm
    _stack_room = _estack - _ebss;
    ASSERT(_stack_room >= 8192, "the writer's stack has under 8 KB")
    /DISCARD/ : { *(.ARM.attributes) *(.comment) *(.init) *(.fini) }
}
