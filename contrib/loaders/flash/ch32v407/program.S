/* SPDX-License-Identifier: GPL-2.0-or-later */

	.text
	.option norvc
	.globl _start
_start:
	j	program
done:
	ebreak

/*
 * a0: flash address (returns the first unfinished page)
 * a1: source in SRAM
 * a2: byte count, a positive multiple of 256
 * a3: unlocked FLASH_CTLR value with operation bits cleared
 * a4: returns the last FLASH_STATR value
 */
/* Return through ebreak on a stuck controller so OpenOCD restores registers. */
	.macro wait_clear mask
	li	a5, (1 << 20)
1:
	lw	a4, 0x0c(t0)
	andi	t3, a4, \mask
	beqz	t3, 2f
	addi	a5, a5, -1
	bnez	a5, 1b
	j	done
2:
	.endm

program:
	li	t0, 0x40022000
	li	t1, (1 << 16)		/* FTPG */
	or	t1, t1, a3
	li	t2, (1 << 21)		/* PGSTRT */
	or	t2, t2, t1
page:
	sw	t1, 0x10(t0)
	wait_clear 3		/* BSY | WRBSY */
	li	t4, 256
	add	t4, a0, t4
	mv	t5, a0
word:
	lw	t6, 0(a1)
	sw	t6, 0(t5)
	wait_clear 2		/* WRBSY */
	andi	t3, a4, 0x10		/* WRPRTERR */
	bnez	t3, done
	addi	a1, a1, 4
	addi	t5, t5, 4
	bne	t5, t4, word

	sw	t2, 0x10(t0)
	wait_clear 1		/* BSY */
	andi	t3, a4, 0x30		/* WRPRTERR | EOP */
	li	t6, 0x20		/* EOP */
	bne	t3, t6, done
	sw	t6, 0x0c(t0)		/* Clear EOP before the next page */
	sw	a3, 0x10(t0)
	mv	a0, t4
	addi	a2, a2, -256
	bnez	a2, page
	j	done
