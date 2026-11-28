# SPDX-License-Identifier: GPL-2.0-or-later

CROSS_COMPILE ?= riscv-none-elf-
BIN2C = ../../../../src/helper/bin2char.sh

program.inc: program.S $(BIN2C)
	set -e; tmpdir=$$(mktemp -d); trap 'rm -rf "$$tmpdir"' EXIT; \
	$(CROSS_COMPILE)as -march=rv32i -mabi=ilp32 -o "$$tmpdir/program.o" program.S; \
	$(CROSS_COMPILE)ld -m elf32lriscv --no-relax -Ttext=0 -o "$$tmpdir/program.elf" "$$tmpdir/program.o"; \
	$(CROSS_COMPILE)objcopy -j .text -O binary "$$tmpdir/program.elf" "$$tmpdir/program.bin"; \
	sh $(BIN2C) < "$$tmpdir/program.bin" > "$$tmpdir/program.inc"; \
	mv "$$tmpdir/program.inc" "$@"
