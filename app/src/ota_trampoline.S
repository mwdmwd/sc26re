/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "ota_ram_layout.h"

	.syntax unified
	.thumb
	.section .text.copy_and_jump_to_updater,"ax",%progbits
	.balign 4
	.global copy_and_jump_to_updater
	.type copy_and_jump_to_updater, %function
	.thumb_func
/* r0 = source in flash, r1 = size in bytes (multiple of four), r2 = handoff. */
copy_and_jump_to_updater:
	cpsid	i
	dsb
	/* Disable the XIP application's execute-never MPU mapping for SRAM. */
	ldr	r3, =0xe000ed94		/* MPU_CTRL */
	movs	r12, #0
	str	r12, [r3]
	dsb
	isb

	/* Hold the handoff in registers while the copy overwrites Zephyr RAM. */
	ldmia	r2, {r4-r12}
	adds	r1, r0, r1
	ldr	r2, =OTA_RAM_BASE
.Lcopy_word:
	ldr	r3, [r0], #4
	str	r3, [r2], #4
	cmp	r0, r1
	blo	.Lcopy_word
	ldr	r2, =OTA_RAM_HANDOFF_ADDRESS
	stmia	r2!, {r4-r12}
	dsb

	/* Install the SRAM vectors and stack before entering the updater. */
	ldr	r2, =0xe000ed08		/* SCB_VTOR */
	ldr	r1, =OTA_RAM_BASE
	str	r1, [r2]
	dsb
	isb
	ldr	r2, =OTA_RAM_BASE
	ldr	r1, [r2]
	msr	msp, r1
	movs	r1, #0
	msr	control, r1
	isb
	ldr	r0, =OTA_RAM_HANDOFF_ADDRESS
	ldr	r3, [r2, #4]
	bx	r3
	.size copy_and_jump_to_updater, . - copy_and_jump_to_updater
