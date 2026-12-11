OUTPUT_FORMAT ("elf32-littlearm", "elf32-bigarm", "elf32-littlearm")
/* Internal Memory Map*/
MEMORY
{
	/* PMR-171: the stock bootloader (sector 0) jumps to 0x08020000; the app may use
	   sectors 1-9 only. 10-13 hold the config store, 14-15 the unit's calibration.
	   rom: sectors 1-7 (bank 1), code and the rest. rom2: sectors 8-9 (bank 2), the large
	   read-only tables in .bank2_ro and the main-loop-only code in .bank2_text (below). */
	rom  (rx)  : ORIGIN = 0x08020000, LENGTH = 896k
	rom2 (rx)  : ORIGIN = 0x08100000, LENGTH = 256k
	ram  (rwx) : ORIGIN = 0x24000000, LENGTH = 512k
	sram1 (rw)  : ORIGIN = 0x30000000, LENGTH = 32k
	fxarena (rw) : ORIGIN = 0x30008000, LENGTH = 256k  /* SRAM1 from 32k, SRAM2, SRAM3: the mode arena alone */
}

_estack = ORIGIN(ram) + LENGTH(ram) -8;  /* -8 keeps older DF8OE bootloaders (before 2.0.2-HAL) happy */

SECTIONS
{
	.text :
	{
	    PROVIDE(_linker_isr_loc = .);
		KEEP(*(.isr_vector))
		KEEP(*(.pmr171_layout))
		*(.text*)
		
		KEEP(*(.init))
		KEEP(*(.fini))
		
		/* .ctors */
		*crtbegin.o(.ctors)
		*crtbegin?.o(.ctors)
		*(EXCLUDE_FILE(*crtend?.o *crtend.o) .ctors)
		*(SORT(.ctors.*))
		*(.ctors)
		
		/* .dtors */
		*crtbegin.o(.dtors)
		*crtbegin?.o(.dtors)
		*(EXCLUDE_FILE(*crtend?.o *crtend.o) .dtors)
		*(SORT(.dtors.*))
		*(.dtors)
		
		*(.rodata*)
		
		KEEP(*(.eh_fram e*))
	} > rom 
	
	.ARM.extab : 
	{
		*(.ARM.extab* .gnu.linkonce.armextab.*)
	} > rom 
	
	__exidx_start = .;
	.ARM.exidx :
	{
		*(.ARM.exidx* .gnu.linkonce.armexidx.*)
	} > rom 
	__exidx_end = .;
	__etext = .;

	/* Flash sectors 8-9 (bank 2): large read-only tables marked .bank2_ro (the JS8 word list,
	   firmware/js8/js8_tables.h JS8_BANK2), then main-loop-only code in .bank2_text
	   (firmware/include/bank2.h BANK2_CODE). Bank 2 also holds the stores (sectors 10-13,
	   not cacheable; 8-9 are cacheable and executable: MPU_Config); a bank-2 erase or program
	   stalls every read and fetch of bank 2 until it ends. Rule: data and code here are read
	   and run only from the main loop, never from an interrupt, and so never while the store
	   erases or programs, which also runs only in the main loop. tools/check-pmr171-layout.sh
	   check 5 fails a build with code here outside .bank2_text, a bank-2 read, bank-2 code or
	   a store write reachable from an interrupt handler, a bank-2 function's address taken off
	   tools/bank2-addr-allow.txt, bank-2 code on the store's path, or under 64 KB free in bank 1. */
	.bank2_ro :
	{
		KEEP(*(.bank2_ro.fwprog))   /* the serial update's writer: always carried, its caller or not (fwprog) */
		*(.bank2_ro*)
	} > rom2

	.bank2_text :
	{
		. = ALIGN(4);
		*(.bank2_text*)
		. = ALIGN(4);
	} > rom2
	
	/* _sidata is where the startup code copies .data from: .data's own load address in bank 1,
	   not the location counter, which after .bank2_ro points past the end of sector 8.
	   tools/check-pmr171-layout.sh check 6 checks it. */
	_sidata = LOADADDR(.data);



	
	.data :
	{
		__data_start__ = .;
		
		/* _sdata is used in coide startup code */
		_sdata = __data_start__;
		
		*(vtable)
		*(.data*)
		*(.ccm)
		
		. = ALIGN(4);
		/* preinit data */
		PROVIDE_HIDDEN (__preinit_array_start = .);
		KEEP(*(.preinit_array))
		PROVIDE_HIDDEN (__preinit_array_end = .);
		
		. = ALIGN(4);
		/* init data */
		PROVIDE_HIDDEN (__init_array_start = .);
		KEEP(*(SORT(.init_array.*)))
		KEEP(*(.init_array))
		PROVIDE_HIDDEN (__init_array_end = .);
		
		. = ALIGN(4);
		/* finit data */
		PROVIDE_HIDDEN (__fini_array_start = .);
		KEEP(*(SORT(.fini_array.*)))
		KEEP(*(.fini_array))
		PROVIDE_HIDDEN (__fini_array_end = .);
		
		KEEP(*(.jcr*))
		. = ALIGN(4);
		/* All data end */
		__data_end__ = .;
		
		/* _edata is used in coide startup code */
		_edata = __data_end__;
	} > ram AT > rom 
	
	.bss :
	{
		. = ALIGN(4);
		__bss_start__ = .;
		_sbss = __bss_start__;
		*(.bss*)
 		*(COMMON)
		. = ALIGN(4);
		__bss_end__ = .;
		_ebss = __bss_end__;
	} > ram 
		
	.heap (COPY):
	{
		__end__ = .;
		_end = __end__;
		end = __end__;
		*(.heap*)
		__HeapLimit = .;
	} > ram 

	
	/* .stack_dummy section doesn't contains any symbols. It is only
	* used for linker to calculate size of stack sections, and assign
	* values to stack symbols later */
	.co_stack (NOLOAD):
	{
		. = ALIGN(8);
		*(.co_stack .co_stack.*)
	} > ram 
	
	.dmamem (NOLOAD) : {
  		. = ALIGN(4);
  		_sdmamem = .;
  		*(.dmamem)
  		. = ALIGN(4);      
  		_edmamem = .;
	}>sram1

	/* PMR-171: the mode arena (firmware/arena), nothing else: tools/check-pmr171-layout.sh */
	.fxarena (NOLOAD) : {
		. = ALIGN(32);
		_sfxarena = .;
		*(.fxarena)
		_efxarena = .;
	}>fxarena
	

	
	/* Set stack top to end of ram , and stack limit move down by
	* size of stack_dummy section */
	__StackTop = ORIGIN(ram ) + LENGTH(ram );
	__StackLimit = __StackTop - SIZEOF(.co_stack);
	PROVIDE(__stack = __StackTop);
	
	/* Check if data + heap + stack exceeds ram  limit */
	ASSERT(__StackLimit >= __HeapLimit, "region ram  overflowed with stack")
	/* bank 2 holds the stores and is not cacheable; a bank-2 erase would stall code there */
	ASSERT(LOADADDR(.data) + SIZEOF(.data) <= 0x08100000, "the image runs into flash bank 2 (0x08100000)")
}
