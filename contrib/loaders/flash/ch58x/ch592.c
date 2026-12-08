// SPDX-License-Identifier: GPL-2.0-or-later

#include <stdint.h>

/* System registers from CH592DS1 and controller transactions traced in
 * WCH's flash_op583 loader. The manual omits the controller bit definitions.
 */
#define REG8(address) (*(volatile uint8_t *)(address))
#define REG32(address) (*(volatile uint32_t *)(address))
#define SYS_CLOCK REG32(0x40001008)
#define SAFE_ACCESS REG8(0x40001040)
#define ROM_CFG REG8(0x40001044)
#define PLL_CFG REG8(0x4000104b)
#define FLASH_WORD REG32(0x40001800)
#define FLASH_BYTE REG8(0x40001804)
#define FLASH_CTRL REG8(0x40001806)
#define FLASH_CFG REG8(0x40001807)
#define CHIP_VARIANT REG8(0x0007f010)

#define SYS_CLOCK_MODE_DIV 0xdf
#define SYS_CLOCK_PLL_60MHZ 0x00140048
#define PLL_FLASH_DRIVE 0x80

#define ROM_CFG_MASK 0xf0
#define ROM_WRITE_ENABLE 0xe0
#define CTRL_BUSY 0x80
#define CTRL_TRANSFER 0x05
#define CTRL_SHIFT_WORD 0x15
#define STATUS_BUSY 0x01
#define STATUS_WEL 0x02
#define STATUS_PROTECT 0x7c

#define SPI_PROGRAM 0x02
#define SPI_READ_STATUS 0x05
#define SPI_WRITE_ENABLE 0x06
#define SPI_FAST_READ 0x0b
#define SPI_ERASE_SECTOR 0x20
#define SPI_ERASE_BLOCK 0xd8
#define SPI_EXIT_CONTINUOUS_READ 0xff

#define SECTOR_SIZE 4096
#define BLOCK_SIZE 65536
#define PAGE_SIZE 256
#define POLL_LIMIT 0x80000

enum command {
	ERASE = 1,
	PROGRAM,
	VERIFY,
};

enum result {
	OK,
	CONTROLLER_TIMEOUT,
	WRITE_GATES_REJECTED,
	FLASH_BUSY_TIMEOUT,
	WRITE_ENABLE_REJECTED,
	COMMAND_IGNORED,
	READBACK_MISMATCH,
	INVALID_REQUEST,
};

struct trace {
	uint32_t initial_status;
	uint32_t write_enable_status;
	uint32_t command_status;
	uint32_t final_status;
	uint32_t rom_cfg;
	uint32_t safe_timing;
	uint32_t sys_clock;
	uint32_t flash_clock;
	uint32_t spi_before;
	uint32_t spi_after;
	uint32_t mismatch_offset;
	uint32_t mismatch_word;
	uint32_t spi_read_results;
};

static inline __attribute__((always_inline)) void safe_access_unlock(void)
{
	/* Match the SDK's fenced safe-access sequence. */
	__asm__ volatile ("fence.i" ::: "memory");
	SAFE_ACCESS = 0x57;
	SAFE_ACCESS = 0xa8;
	__asm__ volatile ("fence.i" ::: "memory");
}

static void set_rom_cfg(uint8_t cfg)
{
	safe_access_unlock();
	ROM_CFG = cfg;
}

static void set_sys_clock(uint32_t clock)
{
	safe_access_unlock();
	SYS_CLOCK = clock;
	__asm__ volatile ("nop; nop; nop; nop" ::: "memory");
	SAFE_ACCESS = 0;
}

static int controller_wait(void)
{
	for (unsigned int i = 0; i < POLL_LIMIT; i++)
		if (!(FLASH_CTRL & CTRL_BUSY))
			return OK;
	return CONTROLLER_TIMEOUT;
}

static void spi_select(void)
{
	FLASH_CTRL = 0;
	FLASH_CTRL = CTRL_TRANSFER;
	__asm__ volatile ("nop; nop");
}

static void spi_begin(uint8_t opcode)
{
	spi_select();
	FLASH_BYTE = opcode;
}

static int spi_end(void)
{
	int result = controller_wait();
	FLASH_CTRL = 0;
	return result;
}

static int spi_send(uint8_t value)
{
	int result = controller_wait();
	if (!result)
		FLASH_BYTE = value;
	return result;
}

static int spi_status(uint32_t *status)
{
	spi_begin(SPI_READ_STATUS);
	int result = controller_wait();
	if (!result) {
		/* The controller's first read discards the command phase. */
		(void)FLASH_BYTE;
		result = controller_wait();
	}
	if (!result)
		*status = FLASH_BYTE;
	int end_result = spi_end();
	return result ? result : end_result;
}

static int wait_flash(uint32_t *status)
{
	for (unsigned int i = 0; i < POLL_LIMIT; i++) {
		int result = spi_status(status);
		if (result || !(*status & STATUS_BUSY))
			return result;
	}
	return FLASH_BUSY_TIMEOUT;
}

static int write_enable(uint32_t *status)
{
	spi_begin(SPI_WRITE_ENABLE);
	int result = spi_end();
	if (!result)
		result = spi_status(status);
	if (!result && !(*status & STATUS_WEL))
		return WRITE_ENABLE_REJECTED;
	return result;
}

static void try_clear_protection(void)
{
	uint32_t status;
	if (write_enable(&status))
		return;
	/* Match WCH's status-register write and leave the requested operation
	 * to report whether the flash accepts erase or program.
	 */
	spi_begin(0x01);
	int result = spi_send(0);
	if (!result)
		spi_send(2);
	if (!spi_end())
		wait_flash(&status);
}

static int spi_address(uint8_t opcode, uint32_t offset, struct trace *trace)
{
	spi_select();
	safe_access_unlock();
	uint8_t safe = SAFE_ACCESS;
	FLASH_BYTE = opcode;
	trace->safe_timing = 0xffffff00 | safe;
	int result = spi_send(offset >> 16);
	if (!result)
		result = spi_send(offset >> 8);
	if (!result)
		result = spi_send(offset);
	return result;
}

static int complete_command(struct trace *trace)
{
	int result = controller_wait();
	safe_access_unlock();
	uint8_t safe = SAFE_ACCESS;
	FLASH_CTRL = 0;
	trace->safe_timing = (trace->safe_timing & 0xff) |
		((uint32_t)safe << 8) | ((uint32_t)ROM_CFG << 16);
	if (!result)
		result = spi_status(&trace->command_status);
	if (result)
		return result;
	trace->final_status = trace->command_status;
	if (trace->command_status & STATUS_BUSY)
		result = wait_flash(&trace->final_status);
	if (!result && (trace->final_status & STATUS_WEL))
		result = COMMAND_IGNORED;
	return result;
}

static int spi_read_word(uint32_t offset, uint32_t *word)
{
	/* Match the 0x0b path in flash_op583, including its two dummy writes. */
	spi_begin(SPI_FAST_READ);
	int result = spi_send(offset >> 16);
	if (!result)
		result = spi_send(offset >> 8);
	if (!result)
		result = spi_send(offset);
	if (!result)
		result = spi_send(0);
	if (!result)
		result = spi_send(0);
	for (unsigned int i = 0; !result && i < 4; i++) {
		result = controller_wait();
		if (!result)
			(void)FLASH_BYTE;
	}
	if (!result)
		*word = FLASH_WORD;
	int end_result = spi_end();
	return result ? result : end_result;
}

static int program(uint32_t offset, const uint32_t *data, uint32_t count,
		struct trace *trace)
{
	while (count) {
		int result = write_enable(&trace->write_enable_status);
		if (result)
			return result;
		result = spi_address(SPI_PROGRAM, offset, trace);
		while (!result && count) {
			result = controller_wait();
			if (result)
				break;
			FLASH_WORD = *data++;
			for (unsigned int i = 0; i < 4; i++) {
				result = controller_wait();
				if (result)
					break;
				FLASH_CTRL = CTRL_SHIFT_WORD;
			}
			offset += 4;
			count -= 4;
			if (!(offset & (PAGE_SIZE - 1)))
				break;
		}
		if (result)
			return result;
		result = complete_command(trace);
		if (result)
			return result;
	}
	return OK;
}

static int mapped_check(uint32_t offset, const uint32_t *expected, uint32_t count,
		struct trace *trace)
{
	const volatile uint32_t *flash = (const volatile uint32_t *)offset;
	for (uint32_t i = 0; i < count / 4; i++) {
		uint32_t actual = flash[i];
		if (actual != (expected ? expected[i] : UINT32_MAX)) {
			trace->mismatch_offset = offset + i * 4;
			trace->mismatch_word = actual;
			return READBACK_MISMATCH;
		}
	}
	return OK;
}

int ch592_flash_operation(unsigned int command, uint32_t offset,
		const uint32_t *data, uint32_t count, struct trace *trace)
{
	trace->initial_status = UINT32_MAX;
	trace->write_enable_status = UINT32_MAX;
	trace->command_status = UINT32_MAX;
	trace->final_status = UINT32_MAX;
	trace->rom_cfg = ROM_CFG;
	trace->safe_timing = UINT32_MAX;
	trace->sys_clock = UINT32_MAX;
	trace->flash_clock = UINT32_MAX;
	trace->spi_before = UINT32_MAX;
	trace->spi_after = UINT32_MAX;
	trace->mismatch_offset = UINT32_MAX;
	trace->mismatch_word = UINT32_MAX;
	trace->spi_read_results = UINT32_MAX;

	if (!count || (offset & 3) || (count & 3) ||
			offset >= 0x70000 || count > 0x70000 - offset)
		return INVALID_REQUEST;
	if (command == VERIFY)
		return mapped_check(offset, data, count, trace);
	if (command != PROGRAM && (command != ERASE ||
			(count != SECTOR_SIZE && count != BLOCK_SIZE) || (offset & (count - 1))))
		return INVALID_REQUEST;

	uint8_t saved_cfg = ROM_CFG & ROM_CFG_MASK;
	uint32_t saved_clock = SYS_CLOCK;
	uint8_t saved_pll = PLL_CFG;
	uint8_t saved_flash_cfg = FLASH_CFG;
	uint8_t flash_cfg = CHIP_VARIANT == 9 ? 0x53 : 0x52;
	set_rom_cfg(saved_cfg | ROM_WRITE_ENABLE);
	trace->rom_cfg = ROM_CFG;

	int result = WRITE_GATES_REJECTED;
	if ((trace->rom_cfg & ROM_WRITE_ENABLE) != ROM_WRITE_ENABLE)
		goto restore_rom;

	/* Follow SetSysClock(CLK_SOURCE_PLL_60MHz) while executing in SRAM. */
	safe_access_unlock();
	PLL_CFG = saved_pll & ~0x20;
	SAFE_ACCESS = 0;
	set_sys_clock((saved_clock & ~SYS_CLOCK_MODE_DIV) | SYS_CLOCK_PLL_60MHZ);
	trace->sys_clock = SYS_CLOCK;
	if ((trace->sys_clock & SYS_CLOCK_MODE_DIV) == (SYS_CLOCK_PLL_60MHZ & SYS_CLOCK_MODE_DIV)) {
		safe_access_unlock();
		FLASH_CFG = flash_cfg;
		SAFE_ACCESS = 0;
	}
	safe_access_unlock();
	uint8_t pll_safe = SAFE_ACCESS;
	PLL_CFG = (saved_pll & ~0x20) | PLL_FLASH_DRIVE;
	uint8_t pll_readback = PLL_CFG;
	SAFE_ACCESS = 0;
	/* The manual specifies bit 7 as read-as-zero, so log its readback. */
	trace->flash_clock = ((uint32_t)pll_safe << 16) |
		((uint32_t)pll_readback << 8) | FLASH_CFG;

	FLASH_CTRL = 4;
	/* Exit continuous-read mode with two bytes under one selection. */
	spi_begin(SPI_EXIT_CONTINUOUS_READ);
	result = spi_send(SPI_EXIT_CONTINUOUS_READ);
	int end_result = spi_end();
	if (!result)
		result = end_result;
	if (!result)
		result = wait_flash(&trace->initial_status);
	if (result)
		goto restore;
	if (trace->initial_status & STATUS_PROTECT)
		try_clear_protection();

	if (command == ERASE) {
		int read_result = spi_read_word(offset, &trace->spi_before);
		trace->spi_read_results = 0xffffff00 | read_result;
		result = write_enable(&trace->write_enable_status);
		if (!result)
			result = spi_address(count == BLOCK_SIZE ? SPI_ERASE_BLOCK : SPI_ERASE_SECTOR,
					offset, trace);
		if (!result)
			result = complete_command(trace);
		if (!result) {
			read_result = spi_read_word(offset, &trace->spi_after);
			trace->spi_read_results = (trace->spi_read_results & 0xff) |
				((uint32_t)read_result << 8);
		}
	} else {
		result = program(offset, data, count, trace);
	}

restore:
	FLASH_CTRL = 0;
	set_sys_clock(saved_clock);
	safe_access_unlock();
	FLASH_CFG = saved_flash_cfg;
	SAFE_ACCESS = 0;
	safe_access_unlock();
	PLL_CFG = saved_pll;
	SAFE_ACCESS = 0;
restore_rom:
	set_rom_cfg(saved_cfg);
	SAFE_ACCESS = 0;
	__asm__ volatile ("fence.i" ::: "memory");
	if (!result && command == ERASE)
		result = mapped_check(offset, 0, count, trace);
	return result;
}
