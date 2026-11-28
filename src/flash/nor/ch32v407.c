// SPDX-License-Identifier: GPL-2.0-or-later

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "imp.h"
#include <helper/bits.h>
#include <helper/binarybuffer.h>
#include <target/algorithm.h>
#include <helper/time_support.h>

/* Register layout and operation sequences from the CH32V4x7 EVT. */
#define CH32V407_FLASH_BASE	0x08000000
#define CH32V407_CHIPID		0x1ffff704
#define CH32V407_KEYR		0x40022004
#define CH32V407_STATR		0x4002200c
#define CH32V407_CTLR		0x40022010
#define CH32V407_ADDR		0x40022014
#define CH32V407_OBR		0x4002201c
#define CH32V407_WPR		0x40022020
#define CH32V407_MODEKEYR	0x40022024

#define CH32V407_KEY1		0x45670123
#define CH32V407_KEY2		0xcdef89ab

#define CTLR_PG			BIT(0)
#define CTLR_PER		BIT(1)
#define CTLR_STRT		BIT(6)
#define CTLR_LOCK		BIT(7)
#define CTLR_FLOCK		BIT(15)
#define CTLR_PAGE_PG		BIT(16)
#define CTLR_BER32		BIT(18)
#define CTLR_PG_STRT		BIT(21)
#define CTLR_RSENACT		BIT(22)
#define CTLR_EHMOD		BIT(24)

#define CTLR_OPERATION_MASK	(CTLR_PG | CTLR_PER | CTLR_STRT | CTLR_PAGE_PG | \
				CTLR_BER32 | CTLR_PG_STRT)

/* FLASH_GetUserOptionByte() returns OBR >> 2, with RAM_CODE_MOD at bit 6. */
#define OBR_RAM_CODE_MOD	BIT(8)

#define STATR_BSY		BIT(0)
#define STATR_WR_BSY		BIT(1)
#define STATR_WRPRTERR		BIT(4)
#define STATR_EOP		BIT(5)
#define STATR_EHMODS		BIT(7)

#define SECTOR_SIZE		4096
#define BLOCK_SECTORS		8
#define PROGRAM_PAGE_SIZE	256
#define FLASH_TIMEOUT_MS	2000
#define LOADER_BUFFER_SIZE	(16 * 1024)
#define LOADER_EXIT_OFFSET	4

static const uint8_t ch32v407_program_code[] = {
#include "../../../contrib/loaders/flash/ch32v407/program.inc"
};

struct ch32v407_bank {
	uint32_t configured_size;
};

FLASH_BANK_COMMAND_HANDLER(ch32v407_flash_bank_command)
{
	if (CMD_ARGC != 6)
		return ERROR_COMMAND_SYNTAX_ERROR;

	if (bank->base != 0 && bank->base != CH32V407_FLASH_BASE) {
		LOG_ERROR("CH32V407 flash bank must start at 0 or 0x08000000");
		return ERROR_FLASH_BANK_INVALID;
	}

	struct ch32v407_bank *priv = malloc(sizeof(*priv));
	if (!priv)
		return ERROR_FAIL;

	priv->configured_size = bank->size;
	bank->driver_priv = priv;
	return ERROR_OK;
}

static int ch32v407_probe(struct flash_bank *bank)
{
	uint32_t id;
	int retval = target_read_u32(bank->target, CH32V407_CHIPID, &id);
	if (retval != ERROR_OK)
		return retval;

	uint32_t device_size;
	switch (id >> 16) {
	case 0x4670: /* VET */
	case 0x4671: /* WEU */
	case 0x4672: { /* RET */
		uint32_t obr;
		retval = target_read_u32(bank->target, CH32V407_OBR, &obr);
		if (retval != ERROR_OK)
			return retval;
		LOG_DEBUG("CH32V407 OBR=0x%08" PRIx32, obr);
		device_size = (obr & OBR_RAM_CODE_MOD ? 576 : 512) * 1024;
		break;
	}
	case 0x4676: /* KEU */
		device_size = 480 * 1024;
		break;
	default:
		LOG_ERROR("Unsupported CH32V407 chip ID 0x%08" PRIx32, id);
		return ERROR_FLASH_OPERATION_FAILED;
	}

	struct ch32v407_bank *priv = bank->driver_priv;
	uint32_t size = priv->configured_size ? priv->configured_size : device_size;
	if (size > device_size || size % SECTOR_SIZE) {
		LOG_ERROR("CH32V407 bank size must be a multiple of 4 KiB and at most %" PRIu32 " KiB",
			device_size / 1024);
		return ERROR_FLASH_BANK_INVALID;
	}

	unsigned int num_sectors = size / SECTOR_SIZE;
	struct flash_sector *sectors = alloc_block_array(0, SECTOR_SIZE, num_sectors);
	if (!sectors)
		return ERROR_FAIL;

	free(bank->sectors);
	bank->sectors = sectors;
	bank->num_sectors = num_sectors;
	bank->size = size;
	LOG_DEBUG("CH32V407 ID=0x%08" PRIx32 ", bank=" TARGET_ADDR_FMT
		", flash=%" PRIu32 " bytes, bank size=%" PRIu32 " bytes",
		id, bank->base, device_size, size);
	return ERROR_OK;
}

static int ch32v407_auto_probe(struct flash_bank *bank)
{
	return bank->sectors ? ERROR_OK : ch32v407_probe(bank);
}

/* Use the main flash window even when images are linked at address zero. */
static int ch32v407_read(struct flash_bank *bank, uint8_t *buffer,
		uint32_t offset, uint32_t count)
{
	LOG_DEBUG("CH32V407 read %" PRIu32 " bytes at 0x%08" PRIx32
		" (bank address " TARGET_ADDR_FMT ")", count,
		CH32V407_FLASH_BASE + offset, bank->base + offset);
	return target_read_buffer(bank->target, CH32V407_FLASH_BASE + offset, count, buffer);
}

static int ch32v407_verify(struct flash_bank *bank, const uint8_t *buffer,
		uint32_t offset, uint32_t count)
{
	struct flash_bank main_window = *bank;
	main_window.base = CH32V407_FLASH_BASE;
	return default_flash_verify(&main_window, buffer, offset, count);
}

static int ch32v407_blank_check(struct flash_bank *bank)
{
	struct flash_bank main_window = *bank;
	main_window.base = CH32V407_FLASH_BASE;
	return default_flash_blank_check(&main_window);
}

static int ch32v407_protect_check(struct flash_bank *bank)
{
	uint32_t wpr;
	int retval = target_read_u32(bank->target, CH32V407_WPR, &wpr);
	if (retval != ERROR_OK)
		return retval;

	LOG_DEBUG("CH32V407 WPR=0x%08" PRIx32, wpr);

	/* Bit 31 covers all sectors from sector 31 onward. */
	for (unsigned int i = 0; i < bank->num_sectors; i++)
		bank->sectors[i].is_protected = !(wpr & BIT(MIN(i, 31U)));

	return ERROR_OK;
}

static int ch32v407_wait(struct target *target, uint32_t busy_mask, uint32_t *status)
{
	int64_t deadline = timeval_ms() + FLASH_TIMEOUT_MS;

	do {
		int retval = target_read_u32(target, CH32V407_STATR, status);
		if (retval != ERROR_OK)
			return retval;
		if (!(*status & busy_mask))
			return ERROR_OK;
		alive_sleep(1);
	} while (timeval_ms() < deadline);

	LOG_ERROR("CH32V407 flash controller timed out (STATR=0x%08" PRIx32
		", waiting for mask 0x%08" PRIx32 " to clear)", *status, busy_mask);
	return ERROR_FLASH_OPERATION_FAILED;
}

static int ch32v407_check_status(struct target *target, uint32_t busy_mask,
		const char *operation, uint32_t addr, bool require_eop)
{
	uint32_t status;
	int retval = ch32v407_wait(target, busy_mask, &status);
	if (retval != ERROR_OK)
		return retval;

	if ((status & STATR_WRPRTERR) || (require_eop && !(status & STATR_EOP))) {
		LOG_ERROR("CH32V407 %s at 0x%08" PRIx32 ": %s (STATR=0x%08" PRIx32 ")",
			operation, addr, status & STATR_WRPRTERR ? "write protection error" :
			"controller did not signal completion", status);
		return ERROR_FLASH_OPERATION_FAILED;
	}

	if (require_eop) {
		LOG_DEBUG("CH32V407 %s at 0x%08" PRIx32 " completed (STATR=0x%08" PRIx32 ")",
			operation, addr, status);
		return target_write_u32(target, CH32V407_STATR, STATR_EOP);
	}
	return ERROR_OK;
}

static int ch32v407_unlock_key(struct target *target, uint32_t reg)
{
	int retval = target_write_u32(target, reg, CH32V407_KEY1);
	if (retval != ERROR_OK)
		return retval;
	return target_write_u32(target, reg, CH32V407_KEY2);
}

static int ch32v407_finish(struct target *target, uint32_t control, int retval)
{
	if (retval != ERROR_OK) {
		uint32_t status;
		if (ch32v407_wait(target, STATR_BSY | STATR_WR_BSY, &status) != ERROR_OK) {
			LOG_ERROR("Could not confirm CH32V407 flash is idle before relocking");
			return retval;
		}
	}

	int lock_result = target_write_u32(target, CH32V407_CTLR,
		(control & ~CTLR_OPERATION_MASK) | CTLR_LOCK | CTLR_FLOCK);
	if (lock_result != ERROR_OK)
		LOG_ERROR("Failed to relock CH32V407 flash controller");
	return retval == ERROR_OK ? lock_result : retval;
}

static int ch32v407_unlock(struct target *target, bool fast, uint32_t *control)
{
	uint32_t status;
	int retval = ch32v407_wait(target, STATR_BSY | STATR_WR_BSY, &status);
	if (retval != ERROR_OK)
		return retval;

	retval = target_write_u32(target, CH32V407_STATR, STATR_WRPRTERR | STATR_EOP);
	if (retval != ERROR_OK)
		return retval;

	retval = target_read_u32(target, CH32V407_CTLR, control);
	if (retval != ERROR_OK)
		return retval;

	uint32_t initial_control = *control;
	bool enhanced = (status & STATR_EHMODS) || (initial_control & CTLR_EHMOD);
	fast |= enhanced;
	LOG_DEBUG("CH32V407 unlock: fast=%d CTLR=0x%08" PRIx32 " STATR=0x%08" PRIx32,
		fast, initial_control, status);
	if (initial_control & CTLR_LOCK)
		retval = ch32v407_unlock_key(target, CH32V407_KEYR);
	if (retval == ERROR_OK && fast && (initial_control & CTLR_FLOCK))
		retval = ch32v407_unlock_key(target, CH32V407_MODEKEYR);
	if (retval == ERROR_OK)
		retval = target_read_u32(target, CH32V407_CTLR, control);
	if (retval != ERROR_OK)
		return ch32v407_finish(target, initial_control, retval);

	if (*control & (CTLR_LOCK | (fast ? CTLR_FLOCK : 0))) {
		LOG_ERROR("CH32V407 flash controller failed to unlock (CTLR=0x%08" PRIx32 ")", *control);
		return ch32v407_finish(target, initial_control, ERROR_FLASH_OPERATION_FAILED);
	}

	*control &= ~CTLR_OPERATION_MASK;
	if (enhanced) {
		LOG_DEBUG("CH32V407 exiting enhanced flash read mode");
		*control &= ~CTLR_EHMOD;
		retval = target_write_u32(target, CH32V407_CTLR, *control);
		if (retval == ERROR_OK)
			retval = target_write_u32(target, CH32V407_CTLR, *control | CTLR_RSENACT);
		if (retval == ERROR_OK)
			retval = ch32v407_wait(target, STATR_EHMODS, &status);
		if (retval != ERROR_OK)
			return ch32v407_finish(target, *control, retval);
	}
	LOG_DEBUG("CH32V407 operation CTLR=0x%08" PRIx32, *control);
	return ERROR_OK;
}

static int ch32v407_erase(struct flash_bank *bank, unsigned int first, unsigned int last)
{
	struct target *target = bank->target;
	if (target->state != TARGET_HALTED)
		return ERROR_TARGET_NOT_HALTED;
	if (first > last || last >= bank->num_sectors)
		return ERROR_FLASH_SECTOR_INVALID;

	uint32_t control;
	int retval = ch32v407_unlock(target, true, &control);
	if (retval != ERROR_OK)
		return retval;
	for (unsigned int i = first; retval == ERROR_OK && i <= last;) {
		bool block = i % BLOCK_SECTORS == 0 && last - i + 1 >= BLOCK_SECTORS;
		unsigned int count = block ? BLOCK_SECTORS : 1;
		uint32_t mode = control | (block ? CTLR_BER32 : CTLR_PER);
		uint32_t addr = CH32V407_FLASH_BASE + bank->sectors[i].offset;

		LOG_DEBUG("CH32V407 erase sectors %u-%u at 0x%08" PRIx32 " (CTLR=0x%08" PRIx32 ")",
			i, i + count - 1, addr, mode);
		retval = target_write_u32(target, CH32V407_CTLR, mode);
		if (retval == ERROR_OK)
			retval = target_write_u32(target, CH32V407_ADDR, addr);
		if (retval == ERROR_OK) {
			for (unsigned int j = i; j < i + count; j++)
				bank->sectors[j].is_erased = -1;
			retval = target_write_u32(target, CH32V407_CTLR, mode | CTLR_STRT);
		}
		if (retval == ERROR_OK)
			retval = ch32v407_check_status(target, STATR_BSY, block ? "32 KiB erase" : "4 KiB erase", addr, true);
		if (retval == ERROR_OK) {
			for (unsigned int j = i; j < i + count; j++)
				bank->sectors[j].is_erased = 1;
			retval = target_write_u32(target, CH32V407_CTLR, control);
		}
		i += count;
	}

	return ch32v407_finish(target, control, retval);
}

static int ch32v407_program_page(struct target *target, uint32_t control,
		uint32_t addr, const uint8_t *buffer)
{
	LOG_DEBUG("CH32V407 fast page at 0x%08" PRIx32 ", first word=0x%08" PRIx32,
		addr, target_buffer_get_u32(target, buffer));
	int retval = target_write_u32(target, CH32V407_CTLR, control | CTLR_PAGE_PG);
	if (retval == ERROR_OK)
		retval = ch32v407_check_status(target, STATR_BSY | STATR_WR_BSY, "page setup", addr, false);

	for (unsigned int i = 0; retval == ERROR_OK && i < PROGRAM_PAGE_SIZE; i += 4) {
		retval = target_write_memory(target, addr + i, 4, 1, buffer + i);
		if (retval == ERROR_OK)
			retval = ch32v407_check_status(target, STATR_WR_BSY, "page buffer load", addr + i, false);
	}

	if (retval == ERROR_OK)
		retval = target_write_u32(target, CH32V407_CTLR,
			control | CTLR_PAGE_PG | CTLR_PG_STRT);
	if (retval == ERROR_OK)
		retval = ch32v407_check_status(target, STATR_BSY, "fast page program", addr, true);
	if (retval == ERROR_OK)
		retval = target_write_u32(target, CH32V407_CTLR, control);
	return retval;
}

static int ch32v407_load_program(struct target *target, struct working_area **area,
		uint32_t *buffer_size)
{
	while (*buffer_size >= PROGRAM_PAGE_SIZE) {
		int retval = target_alloc_working_area_try(target,
			sizeof(ch32v407_program_code) + *buffer_size, area);
		if (retval == ERROR_OK)
			return target_write_buffer(target, (*area)->address,
				sizeof(ch32v407_program_code), ch32v407_program_code);
		if (retval != ERROR_TARGET_RESOURCE_NOT_AVAILABLE)
			return retval;
		*buffer_size = (*buffer_size / (2 * PROGRAM_PAGE_SIZE)) * PROGRAM_PAGE_SIZE;
	}

	LOG_DEBUG("CH32V407 has no SRAM work area for the loader, using direct page programming");
	return ERROR_OK;
}

static int ch32v407_program_pages(struct target *target, struct working_area *area,
		uint32_t control, uint32_t addr, const uint8_t *buffer, uint32_t count)
{
	target_addr_t data = area->address + sizeof(ch32v407_program_code);
	LOG_DEBUG("CH32V407 stage %" PRIu32 " bytes at " TARGET_ADDR_FMT
		" for fast programming at 0x%08" PRIx32, count, data, addr);
	int retval = target_write_memory(target, data, 4, count / 4, buffer);
	if (retval != ERROR_OK)
		return retval;

	const char * const names[] = {
		"a0", "a1", "a2", "a3", "a4", "a5", "t0", "t1", "t2", "t3", "t4", "t5", "t6",
	};
	const uint32_t args[] = { addr, data, count, control };
	struct reg_param regs[ARRAY_SIZE(names)];

	for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++) {
		enum param_direction dir = i == 0 ? PARAM_IN_OUT :
			(i < ARRAY_SIZE(args) ? PARAM_OUT : PARAM_IN);
		init_reg_param(&regs[i], names[i], 32, dir);
		if (i < ARRAY_SIZE(args))
			buf_set_u32(regs[i].value, 0, 32, args[i]);
	}

	retval = target_run_algorithm(target, 0, NULL, ARRAY_SIZE(regs), regs,
			area->address, area->address + LOADER_EXIT_OFFSET, FLASH_TIMEOUT_MS, NULL);
	if (retval == ERROR_OK) {
		uint32_t next_addr = buf_get_u32(regs[0].value, 0, 32);
		uint32_t status = buf_get_u32(regs[4].value, 0, 32);
		if (next_addr != addr + count) {
			const char *reason = "controller did not signal completion";
			if (status & STATR_WRPRTERR)
				reason = "write protection error";
			else if (status & (STATR_BSY | STATR_WR_BSY))
				reason = "controller stayed busy";
			LOG_ERROR("CH32V407 fast programming stopped at 0x%08" PRIx32
				": %s (STATR=0x%08" PRIx32 ")", next_addr, reason, status);
			retval = ERROR_FLASH_OPERATION_FAILED;
		} else {
			LOG_DEBUG("CH32V407 programmed %" PRIu32 " bytes (last STATR=0x%08" PRIx32 ")",
				count, status);
		}
	}

	for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++)
		destroy_reg_param(&regs[i]);
	return retval;
}

static int ch32v407_program_halfword(struct target *target, uint32_t addr,
		const uint8_t *buffer, unsigned int count)
{
	unsigned int start = addr & 1;
	uint8_t data[2];
	if (count != sizeof(data)) {
		int retval = target_read_memory(target, addr - start, 2, 1, data);
		if (retval != ERROR_OK)
			return retval;
	}
	memcpy(data + start, buffer, count);

	int retval = target_write_memory(target, addr - start, 2, 1, data);
	if (retval == ERROR_OK)
		retval = ch32v407_check_status(target, STATR_BSY, "halfword program", addr - start, true);
	return retval;
}

static int ch32v407_write(struct flash_bank *bank, const uint8_t *buffer,
		uint32_t offset, uint32_t count)
{
	struct target *target = bank->target;
	if (target->state != TARGET_HALTED)
		return ERROR_TARGET_NOT_HALTED;
	if (offset > bank->size || count > bank->size - offset)
		return ERROR_FLASH_DST_OUT_OF_BANK;
	if (!count)
		return ERROR_OK;

	LOG_DEBUG("CH32V407 program %" PRIu32 " bytes at 0x%08" PRIx32
		" (bank address " TARGET_ADDR_FMT ")", count,
		CH32V407_FLASH_BASE + offset, bank->base + offset);

	uint32_t prefix = (PROGRAM_PAGE_SIZE - offset % PROGRAM_PAGE_SIZE) % PROGRAM_PAGE_SIZE;
	bool fast = count >= prefix + PROGRAM_PAGE_SIZE;
	struct working_area *area = NULL;
	uint32_t buffer_size = 0;
	int retval;

	if (fast) {
		buffer_size = MIN(LOADER_BUFFER_SIZE,
			(count - prefix) / PROGRAM_PAGE_SIZE * PROGRAM_PAGE_SIZE);
		retval = ch32v407_load_program(target, &area, &buffer_size);
		if (retval != ERROR_OK)
			goto free_area;
	}

	uint32_t control;
	retval = ch32v407_unlock(target, fast, &control);
	if (retval != ERROR_OK)
		goto free_area;

	while (retval == ERROR_OK && count) {
		uint32_t addr = CH32V407_FLASH_BASE + offset;
		uint32_t chunk;
		bank->sectors[offset / SECTOR_SIZE].is_erased = -1;
		if (offset % PROGRAM_PAGE_SIZE == 0 && count >= PROGRAM_PAGE_SIZE) {
			if (area) {
				chunk = MIN(buffer_size, count / PROGRAM_PAGE_SIZE * PROGRAM_PAGE_SIZE);
				unsigned int last = (offset + chunk - 1) / SECTOR_SIZE;
				for (unsigned int i = offset / SECTOR_SIZE + 1; i <= last; i++)
					bank->sectors[i].is_erased = -1;
				retval = ch32v407_program_pages(target, area, control, addr, buffer, chunk);
			} else {
				chunk = PROGRAM_PAGE_SIZE;
				retval = ch32v407_program_page(target, control, addr, buffer);
			}
		} else {
			retval = target_write_u32(target, CH32V407_CTLR, control | CTLR_PG);
			chunk = MIN(count, PROGRAM_PAGE_SIZE - offset % PROGRAM_PAGE_SIZE);
			for (uint32_t i = 0; retval == ERROR_OK && i < chunk;) {
				unsigned int size = MIN(chunk - i, 2 - ((addr + i) & 1));
				retval = ch32v407_program_halfword(target, addr + i, buffer + i, size);
				i += size;
			}
			if (retval == ERROR_OK)
				retval = target_write_u32(target, CH32V407_CTLR, control);
		}
		offset += chunk;
		buffer += chunk;
		count -= chunk;
	}

	retval = ch32v407_finish(target, control, retval);

free_area:
	if (area) {
		int free_result = target_free_working_area(target, area);
		if (retval == ERROR_OK)
			retval = free_result;
	}
	return retval;
}

const struct flash_driver ch32v407_flash = {
	.name = "ch32v407",
	.usage = "flash bank <name> ch32v407 <base> <size> 0 0 <target>",
	.flash_bank_command = ch32v407_flash_bank_command,
	.erase = ch32v407_erase,
	.write = ch32v407_write,
	.read = ch32v407_read,
	.verify = ch32v407_verify,
	.probe = ch32v407_probe,
	.auto_probe = ch32v407_auto_probe,
	.erase_check = ch32v407_blank_check,
	.protect_check = ch32v407_protect_check,
	.free_driver_priv = default_flash_free_driver_priv,
};
