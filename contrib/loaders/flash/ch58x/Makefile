# SPDX-License-Identifier: GPL-2.0-or-later

CROSS_COMPILE ?= riscv-none-elf-
ISP585 ?= libISP585.a
BIN2C = ../../../../src/helper/bin2char.sh

ch58x_isp.inc: entry.S loader.ld $(ISP585) $(BIN2C)
	set -e; tmpdir=$$(mktemp -d); trap 'rm -rf "$$tmpdir"' EXIT; \
	$(CROSS_COMPILE)as -march=rv32imac -mabi=ilp32 -o "$$tmpdir/entry.o" entry.S; \
	$(CROSS_COMPILE)ld -m elf32lriscv --no-relax --gc-sections -T loader.ld \
		-o "$$tmpdir/isp.elf" "$$tmpdir/entry.o" "$(ISP585)"; \
	$(CROSS_COMPILE)objcopy -j .text -O binary "$$tmpdir/isp.elf" "$$tmpdir/isp.bin"; \
	{ echo '/* Linked from WCH CH585 EVT libISP585.a (ISP585.h V1.1, 2025.05). */'; \
	  sh $(BIN2C) < "$$tmpdir/isp.bin"; } > "$$tmpdir/isp.inc"; \
	mv "$$tmpdir/isp.inc" "$@"
