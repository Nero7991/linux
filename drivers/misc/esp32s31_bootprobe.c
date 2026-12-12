// SPDX-License-Identifier: GPL-2.0
/*
 * Debug only: print the clock/flash/PSRAM/cache setup the boot chain left
 * behind and time a few primitive workloads, to explain slow boots.
 */
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/string.h>
#include <linux/vmalloc.h>

struct probe_reg { u32 addr; const char *name; };

static const struct probe_reg probe_regs[] __initconst = {
	{ 0x20587000, "soc_clk_sel" },
	{ 0x20587004, "cpu_freq_ctrl0" },
	{ 0x20587008, "mem_freq_ctrl0" },
	{ 0x2058700c, "sys_freq_ctrl0" },
	{ 0x20587010, "apb_freq_ctrl0" },
	{ 0x20587014, "root_clk_ctrl0" },
	{ 0x20587064, "flash_ctrl0" },
	{ 0x20587068, "psram_ctrl0" },
	{ 0x20587174, "ana_pll_ctrl0" },
	{ 0x2070104c, "lp_cpll_div" },
	{ 0x20701054, "lp_mspi_div" },
	{ 0x20500008, "spi0_ctrl" },
	{ 0x20500010, "spi0_ctrl2" },
	{ 0x20500014, "spi0_clock" },
	{ 0x20500018, "spi0_user" },
	{ 0x2050001c, "spi0_user1" },
	{ 0x20500020, "spi0_user2" },
	{ 0x2050003c, "spi0_cache_fctrl" },
	{ 0x20502050, "psram_sram_clk" },
	{ 0x20503014, "psram_spi1_clock" },
	{ 0x2c000000, "l1_icache_ctrl" },
	{ 0x2c000004, "l1_dcache_ctrl" },
};

static noinline u32 probe_spin(u32 n)
{
	asm volatile("1: addi %0, %0, -1\n bnez %0, 1b" : "+r"(n));
	return n;
}

static int __init esp32s31_bootprobe(void)
{
	const size_t sz = 1024 * 1024;
	const u32 iters = 4000000;
	void __iomem *p;
	u8 *buf, *flash;
	u64 t0, t1;
	u32 sum = 0;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(probe_regs); i++) {
		p = ioremap(probe_regs[i].addr & PAGE_MASK, PAGE_SIZE);
		if (!p)
			continue;
		pr_info("bootprobe: reg %08x %-18s = %08x\n", probe_regs[i].addr,
			probe_regs[i].name,
			readl(p + (probe_regs[i].addr & ~PAGE_MASK)));
		iounmap(p);
	}

	t0 = ktime_get_ns();
	probe_spin(iters);
	t1 = ktime_get_ns();
	pr_info("bootprobe: spin %u iters (2 insns each) in %llu us\n", iters,
		div_u64(t1 - t0, 1000));

	buf = vmalloc(2 * sz);
	if (buf) {
		t0 = ktime_get_ns();
		memset(buf, 0x5a, 2 * sz);
		t1 = ktime_get_ns();
		pr_info("bootprobe: psram memset 2 MiB in %llu us\n", div_u64(t1 - t0, 1000));
		t0 = ktime_get_ns();
		memcpy(buf, buf + sz, sz);
		t1 = ktime_get_ns();
		pr_info("bootprobe: psram memcpy 1 MiB in %llu us\n", div_u64(t1 - t0, 1000));
		t0 = ktime_get_ns();
		for (i = 0; i < 2 * sz; i += 4)
			sum += *(u32 *)(buf + i);
		t1 = ktime_get_ns();
		pr_info("bootprobe: psram read 2 MiB in %llu us (sum %08x)\n",
			div_u64(t1 - t0, 1000), sum);
		t0 = ktime_get_ns();
		for (i = 0; i < 64 * 1024; i += 4)
			sum += *(u32 *)(buf + i);
		t1 = ktime_get_ns();
		pr_info("bootprobe: psram re-read 64 KiB (cache warm?) in %llu us\n",
			div_u64(t1 - t0, 1000));
		vfree(buf);
	}

	/* Rootfs slot: flash 0x900000, mapped at 0x40800000. Read 1 MiB at +2 MiB. */
	flash = memremap(0x40a00000, sz, MEMREMAP_WB);
	if (flash) {
		sum = 0;
		t0 = ktime_get_ns();
		for (i = 0; i < sz; i += 4)
			sum += *(u32 *)(flash + i);
		t1 = ktime_get_ns();
		pr_info("bootprobe: flash read 1 MiB in %llu us (sum %08x)\n",
			div_u64(t1 - t0, 1000), sum);
		memunmap(flash);
	} else {
		pr_info("bootprobe: flash memremap failed\n");
	}
	return 0;
}
late_initcall(esp32s31_bootprobe);
