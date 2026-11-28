/* SPDX-License-Identifier: GPL-2.0-or-later */

	.section .text.entry, "ax", @progbits
	.option norvc
	.globl _start
_start:
	jal	ra, FLASH_EEPROM_CMD
	ebreak
