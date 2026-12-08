# SPDX-License-Identifier: GPL-2.0-or-later

CROSS_COMPILE ?= riscv-none-elf-
ISP585 ?= libISP585.a
BIN2C = ../../../../src/helper/bin2char.sh

.DEFAULT_GOAL := ch58x_isp.inc

ch58x_isp.inc: sdk_archive = $(ISP585)
ch58x_isp.inc: sdk_name = libISP585.a
ch58x_isp.inc: $(ISP585)

ch592_isp.inc: loader_asflags = --defsym CH592=1
ch592_isp.inc: entry.S loader.ld ch592.c $(BIN2C)
	set -e; tmpdir=$$(mktemp -d); trap 'rm -rf "$$tmpdir"' EXIT; \
	$(CROSS_COMPILE)as -march=rv32imac_zifencei -mabi=ilp32 $(loader_asflags) -o "$$tmpdir/entry.o" entry.S; \
	$(CROSS_COMPILE)gcc -march=rv32imac_zifencei -mabi=ilp32 -Os -Wall -Wextra -Werror \
		-ffreestanding -fno-delete-null-pointer-checks -fno-pic -msmall-data-limit=0 \
		-c -o "$$tmpdir/ch592.o" ch592.c; \
	$(CROSS_COMPILE)ld -m elf32lriscv --no-relax --gc-sections -T loader.ld \
		-o "$$tmpdir/isp.elf" "$$tmpdir/entry.o" "$$tmpdir/ch592.o"; \
	$(CROSS_COMPILE)objcopy -j .text -O binary "$$tmpdir/isp.elf" "$$tmpdir/isp.bin"; \
	sh $(BIN2C) < "$$tmpdir/isp.bin" > "$$tmpdir/isp.inc"; \
	mv "$$tmpdir/isp.inc" "$@"

ch58x_isp.inc: entry.S loader.ld $(BIN2C)
	set -e; tmpdir=$$(mktemp -d); trap 'rm -rf "$$tmpdir"' EXIT; \
	$(CROSS_COMPILE)as -march=rv32imac_zifencei -mabi=ilp32 $(loader_asflags) -o "$$tmpdir/entry.o" entry.S; \
	$(CROSS_COMPILE)ld -m elf32lriscv --no-relax --gc-sections -T loader.ld \
		-o "$$tmpdir/isp.elf" "$$tmpdir/entry.o" "$(sdk_archive)"; \
	$(CROSS_COMPILE)objcopy -j .text -O binary "$$tmpdir/isp.elf" "$$tmpdir/isp.bin"; \
	{ echo '/* Linked from WCH EVT $(sdk_name). */'; \
	  sh $(BIN2C) < "$$tmpdir/isp.bin"; } > "$$tmpdir/isp.inc"; \
	mv "$$tmpdir/isp.inc" "$@"
