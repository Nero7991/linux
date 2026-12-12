// SPDX-License-Identifier: GPL-2.0
/*
 * Non-coherent DMA cache maintenance for Espressif ESP32-S31.
 *
 * The S31 has no Zicbom and its external-memory (flash/PSRAM) L1 D-cache is
 * not coherent with bus masters such as the EMAC. CPU-issued CMO isn't
 * possible from S-mode, so cache maintenance is delegated to OpenSBI (M-mode)
 * via a vendor SBI ecall that calls the chip ROM's Cache_WriteBack_Addr /
 * Cache_Invalidate_Addr helpers, plugged into the RISC-V non-standard
 * cache-ops hooks so arch_sync_dma_for_{device,cpu}() keep streaming DMA
 * buffers coherent for any device marked "dma-noncoherent" in the DT.
 *
 * Copyright (C) 2026, Espressif Systems (Shanghai) CO LTD
 */

#define pr_fmt(fmt) "esp32s31-cache: " fmt

#include <linux/cacheflush.h>
#include <linux/init.h>
#include <linux/printk.h>
#include <asm/dma-noncoherent.h>
#include <asm/sbi.h>
#include <linux/ktime.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/mm.h>
#include <linux/gfp.h>
#include <linux/highmem.h>
#include <asm/tlbflush.h>

/* DEBUG: per-function call counts and accumulated time of the cache ecalls. */
static u64 s31_dbg_calls[8], s31_dbg_ns[8];
static inline void s31_dbg_acct(unsigned long func, u64 t0)
{
	if (func < 8) {
		s31_dbg_calls[func]++;
		s31_dbg_ns[func] += ktime_get_ns() - t0;
	}
}

/* Vendor ecall funcids — must match platform.c::s31_vendor_ext_provider. */
#define S31_SBI_CACHE_WBACK		0
#define S31_SBI_CACHE_INVAL		1
#define S31_SBI_CACHE_WBACK_INVAL	2
#define S31_SBI_ICACHE_SYNC		3
#define S31_SBI_ICACHE_SYNC_RANGE	4

/* The vendor extension ID is derived from mvendorid, matching OpenSBI's
 * sbi_ecall_vendor_id(). Cached on first use (one SBI call).
 */
static unsigned long esp32s31_cache_extid(void)
{
	static unsigned long extid;

	if (unlikely(!extid))
		extid = SBI_EXT_VENDOR_START +
			(sbi_get_mvendorid() &
			 (SBI_EXT_VENDOR_END - SBI_EXT_VENDOR_START));
	return extid;
}

static void esp32s31_cache_op(unsigned long func, phys_addr_t paddr, size_t size)
{
	u64 t0 = ktime_get_ns();

	sbi_ecall(esp32s31_cache_extid(), func, (unsigned long)paddr,
		  (unsigned long)size, 0, 0, 0, 0);
	s31_dbg_acct(func, t0);
}

/*
 * I-cache sync for local_flush_icache_all(): fence.i cannot reach this chip's
 * SoC-external, split, non-coherent ICache/DCache (there is no cache inside the
 * CPU IP), so making CPU-written code visible to instruction fetch is delegated
 * to OpenSBI (whole-cache writeback-D + invalidate-I). If OpenSBI predates the
 * funcid it returns -ENOTSUPP and this is a no-op.
 */
void esp32s31_flush_icache(void)
{
	u64 t0 = ktime_get_ns();

	sbi_ecall(esp32s31_cache_extid(), S31_SBI_ICACHE_SYNC, 0, 0, 0, 0, 0, 0);
	s31_dbg_acct(S31_SBI_ICACHE_SYNC, t0);
}

/*
 * Range variant: sync only the lines backing one exec page (flash-XIP or PSRAM,
 * phys == cache vaddr). flush_icache_pte() drives this per exec page, so the
 * flash XIP cramfs (CPython) pays a small per-page op instead of a whole-cache
 * flush per fault.
 */
void esp32s31_flush_icache_range(phys_addr_t paddr, size_t size)
{
	esp32s31_cache_op(S31_SBI_ICACHE_SYNC_RANGE, paddr, size);
}

static void esp32s31_dma_cache_wback(phys_addr_t paddr, size_t size)
{
	esp32s31_cache_op(S31_SBI_CACHE_WBACK, paddr, size);
}

static void esp32s31_dma_cache_inv(phys_addr_t paddr, size_t size)
{
	esp32s31_cache_op(S31_SBI_CACHE_INVAL, paddr, size);
}

static void esp32s31_dma_cache_wback_inv(phys_addr_t paddr, size_t size)
{
	esp32s31_cache_op(S31_SBI_CACHE_WBACK_INVAL, paddr, size);
}

static const struct riscv_nonstd_cache_ops esp32s31_cmo_ops __initconst = {
	.wback		= &esp32s31_dma_cache_wback,
	.inv		= &esp32s31_dma_cache_inv,
	.wback_inv	= &esp32s31_dma_cache_wback_inv,
};

static int __init esp32s31_cache_init(void)
{
	struct sbiret ret;

	/* Probe the cache ecall with a REAL (non-zero) writeback over mapped
	 * PSRAM, so this actually exercises the M-mode ROM Cache_WriteBack_Addr
	 * call. A zero-size probe is a no-op and would hide an M-mode PMP/ROM
	 * fault until the first real DMA sync.
	 */
	ret = sbi_ecall(esp32s31_cache_extid(), S31_SBI_CACHE_WBACK,
			0x50000000UL, 64, 0, 0, 0, 0);
	if (ret.error) {
		pr_err("cache SBI ecall unavailable (err %ld); DMA will be incoherent\n",
		       ret.error);
		return -ENODEV;
	}

	riscv_noncoherent_register_cache_ops(&esp32s31_cmo_ops);
	riscv_noncoherent_supported();
	pr_info("DMA cache ops registered via vendor SBI ecall\n");
	return 0;
}
arch_initcall(esp32s31_cache_init);

/* DEBUG: /proc/s31cache shows the counters; boot-time primitive timings. */
static int s31_dbg_show(struct seq_file *m, void *v)
{
	static const char * const n[] = { "wback", "inval", "wback_inval",
					  "icache_sync_all", "icache_sync_range" };
	int i;

	for (i = 0; i < 5; i++)
		seq_printf(m, "%-18s calls %llu total_us %llu\n", n[i],
			   s31_dbg_calls[i], div_u64(s31_dbg_ns[i], 1000));
	return 0;
}

#define S31_T(name, n, body) do { \
	u64 t0 = ktime_get_ns(); int i; \
	for (i = 0; i < (n); i++) { body; } \
	pr_info("probe: %-28s %6u ns/op\n", name, \
		(unsigned int)div_u64(ktime_get_ns() - t0, (n))); \
} while (0)

static int __init s31_dbg_init(void)
{
	struct page *pg = alloc_page(GFP_KERNEL);
	void *va = page_address(pg);

	proc_create_single("s31cache", 0444, NULL, s31_dbg_show);
	S31_T("sbi ecall (get spec version)", 1000, sbi_ecall(SBI_EXT_BASE, SBI_EXT_BASE_GET_SPEC_VERSION, 0, 0, 0, 0, 0, 0));
	S31_T("local_flush_tlb_all", 1000, local_flush_tlb_all());
	S31_T("local_flush_tlb_page", 1000, local_flush_tlb_page((unsigned long)va));
	S31_T("icache_sync_range 4K", 200, esp32s31_flush_icache_range(page_to_phys(pg), PAGE_SIZE));
	S31_T("icache_sync_all", 20, esp32s31_flush_icache());
	S31_T("fence.i", 1000, asm volatile ("fence.i" ::: "memory"));
	S31_T("clear_page", 200, clear_page(va));
	S31_T("alloc_page+free", 1000, { struct page *p = alloc_page(GFP_KERNEL); __free_page(p); });
	S31_T("kmalloc(128)+kfree", 1000, { void *p = kmalloc(128, GFP_KERNEL); kfree(p); });
	S31_T("ktime_get_ns", 1000, ktime_get_ns());
	__free_page(pg);
	memset(s31_dbg_calls, 0, sizeof(s31_dbg_calls));
	memset(s31_dbg_ns, 0, sizeof(s31_dbg_ns));
	return 0;
}
late_initcall(s31_dbg_init);
