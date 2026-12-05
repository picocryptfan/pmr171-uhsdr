/* SPDX-License-Identifier: GPL-3.0-or-later */
/* The writer's ITCM image (fwprog.bin, built by the Makefile from fwprog.elf), carried read-only in
   flash sectors 8-9 and copied to ITCM by Pmr171Update_Handoff. */
    .section .bank2_ro.fwprog, "a"
    .balign 32
    .global pmr171_fwprog_blob
    .global pmr171_fwprog_blob_end
pmr171_fwprog_blob:
    .incbin "drivers/pmr171/fwprog/fwprog.bin"
pmr171_fwprog_blob_end:
    .balign 4
