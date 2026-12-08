/* SPDX-License-Identifier: GPL-2.0-or-later */

	.section .text.entry, "ax", @progbits
	.option norvc
	.globl _start
_start:
	addi	sp, sp, -16
	sw	a1, 0(sp)
	.ifdef CH592
	jal	ra, ch592_isp
	.else
	jal	ra, FLASH_EEPROM_CMD
	.endif
	/* Synchronize instruction fetch after changing memory-mapped flash. */
	fence.i
	/* Return the first mapped word in a1 alongside the ISP status in a0. */
	lw	a1, 0(sp)
	lw	a1, 0(a1)
	addi	sp, sp, 16
	ebreak

	.ifdef CH592
ch592_isp:
	addi	sp, sp, -64
	sw	ra, 60(sp)
	mv	a4, sp
	jal	ra, ch592_flash_operation
	lw	a2, 0(sp)	/* Initial SPI status */
	lw	a3, 4(sp)	/* SPI status after WREN */
	lw	a4, 8(sp)	/* First status after the command */
	lw	a5, 12(sp)	/* Final SPI status */
	lw	a6, 16(sp)	/* ROM configuration readback */
	lw	a7, 20(sp)	/* Safe-access status at opcode and command end */
	lw	t0, 24(sp)	/* Clock configuration readback */
	lw	t1, 28(sp)	/* PLL safe-access status and flash timing readback */
	lw	t2, 32(sp)	/* SPI word before erase */
	lw	t3, 36(sp)	/* SPI word after erase */
	lw	t4, 40(sp)	/* First mapped mismatch address */
	lw	t5, 44(sp)	/* First mapped mismatch word */
	lw	t6, 48(sp)	/* SPI read results */
	lw	ra, 60(sp)
	addi	sp, sp, 64
	ret
	.endif
