/* SPDX-License-Identifier: AGPL-3.0-or-later */

MEMORY
{
	RAM (rwx) : ORIGIN = 0x2001a000, LENGTH = 0x5ff0
}

ENTRY(ota_ram_reset)

SECTIONS
{
	.vectors ORIGIN(RAM) :
	{
		KEEP(*(.vectors))
	} > RAM

	.text :
	{
		*(.text.ota_ram_reset)
		*(.text*)
		*(.rodata*)
		. = ALIGN(4);
	} > RAM

	.data :
	{
		__data_start = .;
		*(.data*)
		__data_end = .;
		. = ALIGN(4);
	} > RAM

	.bss (NOLOAD) :
	{
		__bss_start = .;
		*(.bss*)
		*(COMMON)
		. = ALIGN(8);
		__bss_end = .;
	} > RAM

	__stack_top = ORIGIN(RAM) + LENGTH(RAM);
	__stack_bottom = __stack_top - 0x800;
	__handoff_start = __stack_bottom - 0x28;

	/* The stackless application trampoline fills this after copying the image. */
	.handoff __handoff_start (NOLOAD) :
	{
		. += 0x28;
		__handoff_end = .;
	} > RAM

	ASSERT(__handoff_start == 0x2001f7c8, "OTA RAM handoff address changed")
	ASSERT(__bss_end <= __handoff_start, "OTA RAM runtime overlaps its handoff mailbox")
	ASSERT(__handoff_end <= __stack_bottom, "OTA RAM handoff overlaps its stack")
	ASSERT(__data_end <= __handoff_start, "OTA RAM load image overlaps its handoff mailbox")

	/DISCARD/ :
	{
		*(.comment*)
		*(.note*)
		*(.ARM.attributes)
		*(.ARM.exidx*)
		*(.ARM.extab*)
	}
}
