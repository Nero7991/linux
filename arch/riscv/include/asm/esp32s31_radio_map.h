/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Identity (virtual == physical) supervisor megapages for the ESP32-S31 radio.
 *
 * Espressif's radio libraries and the mask ROM code they call address
 * peripherals, internal SRAM and the ROM by absolute physical address, and
 * some of that code runs in interrupt handlers, on whatever page table the
 * interrupted task uses. So the leaves live in init_mm (arch/riscv/mm/init.c),
 * are copied into every new page table (asm/pgalloc.h), and their address
 * ranges are refused for user mappings (arch_mmap_check, also applied to the
 * address mm picks in mm/mmap.c).
 */
#ifndef _ASM_RISCV_ESP32S31_RADIO_MAP_H
#define _ASM_RISCV_ESP32S31_RADIO_MAP_H

#ifdef CONFIG_ESP32S31_RADIO

#include <linux/errno.h>
#include <linux/sizes.h>

#define S31_RADIO_WINDOW_SIZE	SZ_4M	/* one Sv32 megapage each */
#define S31_RADIO_WINDOWS					\
	{							\
		0x20000000UL,	/* modem, HP peripherals */	\
		0x20400000UL,	/* clocks, PMU, eFuse */	\
		0x20800000UL,	/* LP peripherals, TSENS */	\
		0x2c000000UL,	/* cache registers */		\
		0x2f000000UL,	/* internal SRAM */		\
		0x2f800000UL,	/* mask ROM */			\
	}
#define S31_RADIO_WINDOW_COUNT	6

static inline int s31_radio_mmap_check(unsigned long addr, unsigned long len)
{
	static const unsigned long base[S31_RADIO_WINDOW_COUNT] = S31_RADIO_WINDOWS;
	int i;

	if (!len)
		return 0;
	for (i = 0; i < S31_RADIO_WINDOW_COUNT; i++)
		if (addr < base[i] + S31_RADIO_WINDOW_SIZE &&
		    (addr >= base[i] || len > base[i] - addr))
			return -ENOMEM;
	return 0;
}

/*
 * mm calls this with the caller's address (a hint unless MAP_FIXED) before
 * searching, and again with the address it settled on.
 */
#define arch_mmap_check(addr, len, flags)	s31_radio_mmap_check(addr, len)

#endif /* CONFIG_ESP32S31_RADIO */
#endif
