// SPDX-License-Identifier: GPL-2.0-or-later

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "imp.h"
#include <helper/align.h>
#include <helper/binarybuffer.h>
#include <target/algorithm.h>

#define CH58X_CHIP_ID		0x40001041
#define CH58X_ROM_CFG		0x40001044
#define CH58X_ROM_CODE_OFS	0x10
#define CH58X_FLASH_SIZE	0x70000
#define CH58X_SECTOR_SIZE	4096
#define CH58X_WRITE_SIZE	4
#define CH58X_BUFFER_SIZE	1024
#define CH58X_STACK_SIZE	256
#define CH58X_LOADER_EXIT	4

static const uint8_t ch58x_isp_code[] = {
#include "../../../contrib/loaders/flash/ch58x/ch58x_isp.inc"
};

enum ch58x_isp_command {
	CH58X_ISP_ERASE = 1,
	CH58X_ISP_WRITE = 2,
	CH58X_ISP_VERIFY = 3,
};

FLASH_BANK_COMMAND_HANDLER(ch58x_flash_bank_command)
{
	if (CMD_ARGC != 6 || bank->base != 0 ||
			(bank->size != 0 && bank->size != CH58X_FLASH_SIZE))
		return ERROR_COMMAND_SYNTAX_ERROR;

	return ERROR_OK;
}

static int ch58x_check_mapping(struct target *target)
{
	uint8_t config;
	int retval = target_read_u8(target, CH58X_ROM_CFG, &config);
	if (retval != ERROR_OK)
		return retval;

	if (config & CH58X_ROM_CODE_OFS) {
		LOG_ERROR("CH58x code flash is remapped");
		return ERROR_FLASH_OPERATION_FAILED;
	}
	return ERROR_OK;
}

static int ch58x_probe(struct flash_bank *bank)
{
	uint8_t chip_id;
	int retval = target_read_u8(bank->target, CH58X_CHIP_ID, &chip_id);
	if (retval != ERROR_OK)
		return retval;

	switch (chip_id) {
	case 0x90: /* CH585C */
	case 0x92: /* CH584 */
	case 0x93: /* CH585 */
		break;
	default:
		LOG_ERROR("Unsupported CH58x chip ID 0x%02" PRIx8, chip_id);
		return ERROR_FLASH_OPERATION_FAILED;
	}

	if (!bank->sectors) {
		bank->sectors = alloc_block_array(0, CH58X_SECTOR_SIZE,
				CH58X_FLASH_SIZE / CH58X_SECTOR_SIZE);
		if (!bank->sectors)
			return ERROR_FAIL;
	}

	bank->size = CH58X_FLASH_SIZE;
	bank->num_sectors = CH58X_FLASH_SIZE / CH58X_SECTOR_SIZE;
	return ERROR_OK;
}

static int ch58x_auto_probe(struct flash_bank *bank)
{
	return bank->sectors ? ERROR_OK : ch58x_probe(bank);
}

static int ch58x_load_isp(struct flash_bank *bank, struct working_area **area,
		target_addr_t *data_address)
{
	struct target *target = bank->target;
	if (target->state != TARGET_HALTED)
		return ERROR_TARGET_NOT_HALTED;

	int retval = ch58x_check_mapping(target);
	if (retval != ERROR_OK)
		return retval;

	size_t data_offset = ALIGN_UP(sizeof(ch58x_isp_code), 16);
	/*
	 * Align the code, data buffer and stack independently of the work
	 * area's starting address.
	 */
	retval = target_alloc_working_area(target,
			data_offset + CH58X_BUFFER_SIZE + CH58X_STACK_SIZE + 15, area);
	if (retval != ERROR_OK)
		return retval;

	target_addr_t entry = ALIGN_UP((*area)->address, 16);
	retval = target_write_buffer(target, entry, sizeof(ch58x_isp_code), ch58x_isp_code);
	if (retval != ERROR_OK) {
		target_free_working_area(target, *area);
		return retval;
	}

	*data_address = entry + data_offset;
	return ERROR_OK;
}

static int ch58x_run_isp(struct target *target, struct working_area *area,
		target_addr_t data_address, enum ch58x_isp_command command,
		uint32_t offset, uint32_t count)
{
	/*
	 * The archive preserves the callee-saved registers. OpenOCD restores
	 * caller-saved registers listed here after the breakpoint.
	 */
	const char * const names[] = {
		"a0", "a1", "a2", "a3", "sp", "ra", "a4", "a5", "a6",
	};
	const uint32_t args[] = {
		command, offset, command == CH58X_ISP_ERASE ? 0 : data_address,
		count, data_address + CH58X_BUFFER_SIZE + CH58X_STACK_SIZE,
	};
	struct reg_param regs[ARRAY_SIZE(names)];

	for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++) {
		enum param_direction dir = i == 0 ? PARAM_IN_OUT :
			(i < ARRAY_SIZE(args) ? PARAM_OUT : PARAM_IN);
		init_reg_param(&regs[i], names[i], 32, dir);
		if (i < ARRAY_SIZE(args))
			buf_set_u32(regs[i].value, 0, 32, args[i]);
	}

	target_addr_t entry = ALIGN_UP(area->address, 16);
	int retval = target_run_algorithm(target, 0, NULL, ARRAY_SIZE(regs), regs,
			entry, entry + CH58X_LOADER_EXIT, 2000, NULL);
	if (retval == ERROR_OK) {
		uint32_t status = buf_get_u32(regs[0].value, 0, 32);
		if (status) {
			LOG_ERROR("CH58x ISP command %u at 0x%08" PRIx32 " returned 0x%08" PRIx32,
					command, offset, status);
			retval = ERROR_FLASH_OPERATION_FAILED;
		}
	}

	for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++)
		destroy_reg_param(&regs[i]);
	return retval;
}

static int ch58x_erase(struct flash_bank *bank, unsigned int first, unsigned int last)
{
	if (first > last || last >= bank->num_sectors)
		return ERROR_FLASH_SECTOR_INVALID;

	struct working_area *area;
	target_addr_t data_address;
	int retval = ch58x_load_isp(bank, &area, &data_address);
	if (retval != ERROR_OK)
		return retval;

	for (unsigned int i = first; i <= last; i++) {
		struct flash_sector *sector = &bank->sectors[i];
		sector->is_erased = -1;
		retval = ch58x_run_isp(bank->target, area, data_address,
				CH58X_ISP_ERASE, sector->offset, sector->size);
		if (retval != ERROR_OK)
			break;
		sector->is_erased = 1;
		keep_alive();
	}

	target_free_working_area(bank->target, area);
	return retval;
}

static int ch58x_write(struct flash_bank *bank, const uint8_t *buffer,
		uint32_t offset, uint32_t count)
{
	if (offset > bank->size || count > bank->size - offset)
		return ERROR_FLASH_DST_OUT_OF_BANK;
	if (!count)
		return ERROR_OK;

	struct working_area *area;
	target_addr_t data_address;
	int retval = ch58x_load_isp(bank, &area, &data_address);
	if (retval != ERROR_OK)
		return retval;

	struct target *target = bank->target;
	while (count) {
		uint8_t data[CH58X_BUFFER_SIZE];
		uint32_t start = offset & ~(CH58X_WRITE_SIZE - 1);
		uint32_t prefix = offset - start;
		uint32_t chunk = MIN(count, CH58X_BUFFER_SIZE - prefix);
		uint32_t length = ALIGN_UP(prefix + chunk, CH58X_WRITE_SIZE);
		const uint8_t *source = buffer;

		/* Preserve bytes outside the requested range in partial words. */
		if (prefix || length != chunk) {
			retval = target_read_buffer(target, bank->base + start, length, data);
			if (retval != ERROR_OK)
				break;
			memcpy(data + prefix, buffer, chunk);
			source = data;
		}

		retval = target_write_buffer(target, data_address, length, source);
		if (retval != ERROR_OK)
			break;

		for (unsigned int i = start / CH58X_SECTOR_SIZE;
				i <= (start + length - 1) / CH58X_SECTOR_SIZE; i++)
			bank->sectors[i].is_erased = -1;

		retval = ch58x_run_isp(target, area, data_address, CH58X_ISP_WRITE, start, length);
		if (retval != ERROR_OK)
			break;
		retval = ch58x_run_isp(target, area, data_address, CH58X_ISP_VERIFY, start, length);
		if (retval != ERROR_OK)
			break;

		offset += chunk;
		buffer += chunk;
		count -= chunk;
		keep_alive();
	}

	target_free_working_area(target, area);
	return retval;
}

const struct flash_driver ch58x_flash = {
	.name = "ch58x",
	.usage = "flash bank name ch58x 0 size 0 0 target",
	.flash_bank_command = ch58x_flash_bank_command,
	.erase = ch58x_erase,
	.write = ch58x_write,
	.read = default_flash_read,
	.probe = ch58x_probe,
	.auto_probe = ch58x_auto_probe,
	.erase_check = default_flash_blank_check,
	.free_driver_priv = default_flash_free_driver_priv,
};
