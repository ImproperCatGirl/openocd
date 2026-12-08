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
#define CH58X_CFG_INFO		0x40001045
#define CH58X_ROM_CODE_OFS	0x10
#define CH58X_FLASH_SIZE	0x70000
#define CH58X_SECTOR_SIZE	4096
#define CH592_ERASE_BLOCK_SIZE	65536
#define CH58X_WRITE_SIZE	4
#define CH58X_BUFFER_SIZE	1024
#define CH58X_STACK_SIZE	256
#define CH58X_LOADER_EXIT	28

static const uint8_t ch58x_isp_code[] = {
#include "../../../contrib/loaders/flash/ch58x/ch58x_isp.inc"
};

static const uint8_t ch592_isp_code[] = {
#include "../../../contrib/loaders/flash/ch58x/ch592_isp.inc"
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

static int ch58x_check_mapping(struct flash_bank *bank)
{
	uint8_t config;
	int retval = target_read_u8(bank->target, CH58X_ROM_CFG, &config);
	if (retval != ERROR_OK)
		return retval;

	LOG_TARGET_DEBUG(bank->target, "%s ROM config 0x%02" PRIx8, bank->driver->name, config);
	if (LOG_LEVEL_IS(LOG_LVL_DEBUG) && bank->driver == &ch592_flash) {
		uint8_t info;
		if (target_read_u8(bank->target, CH58X_CFG_INFO, &info) == ERROR_OK)
			LOG_TARGET_DEBUG(bank->target, "CH592 config info 0x%02" PRIx8, info);
	}

	if (config & CH58X_ROM_CODE_OFS) {
		LOG_ERROR("%s code flash is remapped", bank->driver->name);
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

	/*
	 * CH584 and CH592 both report 0x92. The configured driver
	 * selects the SDK loader for the chip family.
	 */
	bool supported = chip_id == 0x92 ||
		(bank->driver == &ch58x_flash && (chip_id == 0x90 || chip_id == 0x93));

	if (!supported) {
		LOG_ERROR("Unsupported %s chip ID 0x%02" PRIx8, bank->driver->name, chip_id);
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

	int retval = ch58x_check_mapping(bank);
	if (retval != ERROR_OK)
		return retval;

	bool is_ch592 = bank->driver == &ch592_flash;
	const uint8_t *code = is_ch592 ? ch592_isp_code : ch58x_isp_code;
	size_t code_size = is_ch592 ? sizeof(ch592_isp_code) : sizeof(ch58x_isp_code);
	size_t data_offset = ALIGN_UP(code_size, 16);
	/*
	 * Align the code, data buffer and stack independently of the work
	 * area's starting address.
	 */
	retval = target_alloc_working_area(target,
			data_offset + CH58X_BUFFER_SIZE + CH58X_STACK_SIZE + 15, area);
	if (retval != ERROR_OK)
		return retval;

	target_addr_t entry = ALIGN_UP((*area)->address, 16);
	LOG_TARGET_DEBUG(target, "%s ISP loader at " TARGET_ADDR_FMT ", data at " TARGET_ADDR_FMT,
			bank->driver->name, entry, entry + data_offset);
	retval = target_write_buffer(target, entry, code_size, code);
	if (retval != ERROR_OK) {
		target_free_working_area(target, *area);
		return retval;
	}

	*data_address = entry + data_offset;
	return ERROR_OK;
}

static int ch58x_run_isp(struct flash_bank *bank, struct working_area *area,
		target_addr_t data_address, enum ch58x_isp_command command,
		uint32_t offset, uint32_t count)
{
	/* The CH592 C routine can clobber any caller-saved register. */
	const char * const names[] = {
		"a0", "a1", "a2", "a3", "sp", "ra", "a4", "a5", "a6",
		"a7", "t0", "t1", "t2", "t3", "t4", "t5", "t6",
	};
	const uint32_t args[] = {
		command, offset, command == CH58X_ISP_ERASE ? 0 : data_address,
		count, data_address + CH58X_BUFFER_SIZE + CH58X_STACK_SIZE,
	};
	struct reg_param regs[ARRAY_SIZE(names)];
	bool is_ch592 = bank->driver == &ch592_flash;
	unsigned int num_regs = is_ch592 ? ARRAY_SIZE(regs) : 9;

	for (unsigned int i = 0; i < num_regs; i++) {
		enum param_direction dir = i < (is_ch592 ? 4 : 2) ? PARAM_IN_OUT :
			(i < ARRAY_SIZE(args) ? PARAM_OUT : PARAM_IN);
		init_reg_param(&regs[i], names[i], 32, dir);
		if (i < ARRAY_SIZE(args))
			buf_set_u32(regs[i].value, 0, 32, args[i]);
	}

	target_addr_t entry = ALIGN_UP(area->address, 16);
	unsigned int timeout_ms = command == CH58X_ISP_ERASE &&
		count == CH592_ERASE_BLOCK_SIZE ? 5000 : 2000;
	int retval = target_run_algorithm(bank->target, 0, NULL, num_regs, regs,
			entry, entry + CH58X_LOADER_EXIT, timeout_ms, NULL);
	if (retval == ERROR_OK) {
		uint32_t status = buf_get_u32(regs[0].value, 0, 32);
		uint32_t mapped = buf_get_u32(regs[1].value, 0, 32);
		if (is_ch592 && command != CH58X_ISP_VERIFY &&
				(status || command == CH58X_ISP_ERASE)) {
			LOG_TARGET_INFO(bank->target, "CH592 flash trace: ROM_CFG=0x%02" PRIx32
					", initial=0x%02" PRIx32 ", after WREN=0x%02" PRIx32
					", after opcode=0x%02" PRIx32 ", final=0x%02" PRIx32,
					buf_get_u32(regs[8].value, 0, 32), buf_get_u32(regs[2].value, 0, 32),
					buf_get_u32(regs[3].value, 0, 32), buf_get_u32(regs[6].value, 0, 32),
					buf_get_u32(regs[7].value, 0, 32));
			uint32_t sys_clock = buf_get_u32(regs[10].value, 0, 32);
			uint32_t flash_clock = buf_get_u32(regs[11].value, 0, 32);
			if (flash_clock != UINT32_MAX)
				LOG_TARGET_INFO(bank->target, "CH592 clock probe: SYS_CLOCK=0x%08" PRIx32
						", FLASH_CFG=0x%02" PRIx32 ", PLL_CFG=0x%02" PRIx32
						", SAFE_ACCESS at PLL write=0x%02" PRIx32 " (active=%u)",
						sys_clock, flash_clock & 0xff, (flash_clock >> 8) & 0xff,
						(flash_clock >> 16) & 0xff, (flash_clock >> 19) & 1);
			uint32_t timing = buf_get_u32(regs[9].value, 0, 32);
			uint8_t at_opcode = timing & 0xff;
			uint8_t at_end = (timing >> 8) & 0xff;
			if (at_opcode != 0xff)
				LOG_TARGET_INFO(bank->target, "CH592 safe access before opcode: "
						"0x%02" PRIx8 " (active=%u, timer=%u)",
						at_opcode, (at_opcode >> 3) & 1, (at_opcode >> 4) & 7);
			if (at_end != 0xff)
				LOG_TARGET_INFO(bank->target, "CH592 safe access before ending SPI transaction: "
						"0x%02" PRIx8 " (active=%u, timer=%u), ROM_CFG after end=0x%02" PRIx32,
						at_end, (at_end >> 3) & 1, (at_end >> 4) & 7,
						(timing >> 16) & 0xff);
			uint32_t spi_reads = buf_get_u32(regs[16].value, 0, 32);
			if ((spi_reads & 0xffff) != 0xffff)
				LOG_TARGET_INFO(bank->target, "CH592 SPI word at 0x%08" PRIx32
						": before erase 0x%08" PRIx32 " (result %u)"
						", after erase 0x%08" PRIx32 " (result %u, 255 = skipped)",
						offset, buf_get_u32(regs[12].value, 0, 32), spi_reads & 0xff,
						buf_get_u32(regs[13].value, 0, 32), (spi_reads >> 8) & 0xff);
		}

		if (is_ch592 && status == 6)
			LOG_TARGET_ERROR(bank->target, "CH592 first mapped mismatch at 0x%08" PRIx32
					": read 0x%08" PRIx32, buf_get_u32(regs[14].value, 0, 32),
					buf_get_u32(regs[15].value, 0, 32));

		LOG_TARGET_DEBUG(bank->target, "%s ISP command %u at 0x%08" PRIx32
				", length %" PRIu32 ", status 0x%08" PRIx32 ", running-hart read 0x%08" PRIx32,
				bank->driver->name, command, offset, count, status, mapped);
		if (status) {
			static const char * const errors[] = {
				[1] = "controller busy timeout",
				[2] = "ROM write-enable bits did not latch",
				[3] = "flash busy timeout",
				[4] = "flash write-enable latch did not set",
				[5] = "erase or program opcode did not consume write-enable",
				[6] = "mapped readback mismatch",
				[7] = "invalid offset or length",
			};
			if (is_ch592 && status < ARRAY_SIZE(errors))
				LOG_TARGET_ERROR(bank->target, "CH592 command %u at 0x%08" PRIx32 ": %s",
						command, offset, errors[status]);
			else
				LOG_TARGET_ERROR(bank->target, "%s ISP command %u at 0x%08" PRIx32
						" returned 0x%08" PRIx32, bank->driver->name, command, offset, status);
			retval = ERROR_FLASH_OPERATION_FAILED;
		}
	}

	for (unsigned int i = 0; i < num_regs; i++)
		destroy_reg_param(&regs[i]);
	return retval;
}

static void ch58x_log_mapped_word(struct flash_bank *bank, uint32_t offset, uint32_t expected)
{
	if (!LOG_LEVEL_IS(LOG_LVL_DEBUG))
		return;

	uint32_t actual;
	int retval = target_read_u32(bank->target, bank->base + offset, &actual);
	if (retval == ERROR_OK)
		LOG_TARGET_DEBUG(bank->target, "%s mapped word at 0x%08" PRIx32
				" is 0x%08" PRIx32 ", expected 0x%08" PRIx32,
				bank->driver->name, offset, actual, expected);
	else
		LOG_TARGET_DEBUG(bank->target, "%s mapped read at 0x%08" PRIx32 " failed (%d)",
				bank->driver->name, offset, retval);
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

	for (unsigned int i = first; i <= last; ) {
		struct flash_sector *sector = &bank->sectors[i];
		unsigned int sectors = 1;
		const unsigned int block_sectors = CH592_ERASE_BLOCK_SIZE / CH58X_SECTOR_SIZE;
		if (bank->driver == &ch592_flash && !(sector->offset % CH592_ERASE_BLOCK_SIZE) &&
				last - i + 1 >= block_sectors) {
			sectors = block_sectors;
			LOG_TARGET_INFO(bank->target, "CH592 erasing 64 KiB at 0x%08" PRIx32
					" (ISP opcode 0xd8)", sector->offset);
		}
		for (unsigned int j = 0; j < sectors; j++)
			sector[j].is_erased = -1;
		retval = ch58x_run_isp(bank, area, data_address,
				CH58X_ISP_ERASE, sector->offset, sector->size * sectors);
		ch58x_log_mapped_word(bank, sector->offset, UINT32_MAX);
		if (retval != ERROR_OK)
			break;
		for (unsigned int j = 0; j < sectors; j++)
			sector[j].is_erased = 1;
		i += sectors;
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

		uint32_t expected = target_buffer_get_u32(target, source);
		retval = ch58x_run_isp(bank, area, data_address, CH58X_ISP_WRITE, start, length);
		if (retval != ERROR_OK)
			break;
		retval = ch58x_run_isp(bank, area, data_address, CH58X_ISP_VERIFY, start, length);
		ch58x_log_mapped_word(bank, start, expected);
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

const struct flash_driver ch592_flash = {
	.name = "ch592",
	.usage = "flash bank name ch592 0 size 0 0 target",
	.flash_bank_command = ch58x_flash_bank_command,
	.erase = ch58x_erase,
	.write = ch58x_write,
	.read = default_flash_read,
	.probe = ch58x_probe,
	.auto_probe = ch58x_auto_probe,
	.erase_check = default_flash_blank_check,
	.free_driver_priv = default_flash_free_driver_priv,
};
