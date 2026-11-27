/* PMR-171 boot test (-DPMR171_BOOT_TEST): the PMR-171 layout, plus the heartbeat
 * that SWD reads at a fixed address, the start of DTCM (0x20000000). NOLOAD: the
 * start-up code neither loads nor clears it; main writes every field. */
INCLUDE arm-gcc-link_h7_pmr171.ld

MEMORY
{
	dtcm (rw) : ORIGIN = 0x20000000, LENGTH = 128k
}

SECTIONS
{
	.pmr171_heartbeat 0x20000000 (NOLOAD) :
	{
		KEEP(*(.pmr171_heartbeat))
	} > dtcm
}
