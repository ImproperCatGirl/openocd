/* SPDX-License-Identifier: GPL-2.0-or-later */

ENTRY(_start)
SECTIONS
{
	.text 0 : {
		KEEP(*(.text.entry))
		*(.highcode .highcode.*)
		*(.text .text.*)
	}
}
