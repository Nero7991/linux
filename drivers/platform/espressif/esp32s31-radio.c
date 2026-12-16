// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-S31 radio bring-up, stage 1a: run the PHY library initialisation
 * (register_chipv7_phy from Espressif's libphy.a) from a kernel thread.
 *
 * EXPERIMENT. Everything is driven by hand through /proc/s31radio:
 *
 *   cat /proc/s31radio          register dump, same line format as the
 *                               ESP-IDF reference captures
 *   echo "r ADDR [N]"  > ...    read N words at a physical address
 *   echo "w ADDR VAL"  > ...    write one word
 *   echo "clk [nopmu] [noswitch] [nowifipwr]" > ...
 *                               modem clock setup ESP-IDF does before PHY init
 *   echo "ver"         > ...    print the PHY library version string
 *   echo "phy [MODE] [kstack|kmstack] [kmcal] [xN] [fresh]" > ...
 *                               run register_chipv7_phy (MODE 2 = full cal),
 *                               N times; stack and calibration data are
 *                               kmalloc memory (PSRAM), "kstack" runs it on
 *                               the thread stack (internal SRAM is the
 *                               radio heap's now: "sram" is refused);
 *                               "fresh" restores the payload's memory before
 *                               each call so that every call calibrates
 *   cat /proc/s31radio_cal      calibration data of the last run
 *   echo "mem [reset]" > ...    the radio heap in internal SRAM: blocks, use
 *                               by internal and ordinary requests, peaks, and
 *                               the library call sites it could not serve
 *   echo "cfg sramres N" > ...  ordinary requests leave N bytes of the radio
 *                               heap to internal ones (0: they do not)
 *   echo "ftest"       > ...    execute one F instruction, report sstatus.FS
 *   echo "pc"          > ...    program counter and stack pointer of both
 *                               cores from the SoC bus monitor (works while
 *                               a core is stuck inside the PHY call)
 *   A "cpu0" or "cpu1" word in any command picks the CPU it runs on
 *   (default cpu1, so the console CPU survives a hang).
 *
 * Each command runs in its own kernel thread that adopts init_mm, where
 * arch/riscv/mm/init.c placed identity mappings for the peripheral, internal
 * SRAM and mask ROM ranges the payload and the ROM address directly.
 * Results go to the kernel log.
 */
#define pr_fmt(fmt) "s31radio: " fmt

#include <linux/completion.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/mm_types.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <asm/csr.h>

#include "esp32s31-radio.h"

/* Register blocks, physical == virtual inside a command thread. */
#define HP_SYS_CLKRST		0x20587000
#define HP_MODEM_CONF		(HP_SYS_CLKRST + 0x1e0)
#define PMU			0x20704000
#define PMU_HP_ACTIVE_ICG_MODEM	(PMU + 0x014)
#define PMU_HP_ACTIVE_SYSCLK	(PMU + 0x030)
#define PMU_IMM_SLEEP_SYSCLK	(PMU + 0x0f8)
#define PMU_IMM_MODEM_ICG	(PMU + 0x104)
#define PMU_CLK_STATE0		(PMU + 0x1c8)
#define MODEM_SYSCON		0x20109c00
#define MODEM_LPCON		0x2010f000
#define I2C_ANA_MST		0x2010f800
#define ROM_BASE		0x2f800000
#define BUS_MONITOR		0x2d002000	/* not identity mapped: ioremap */
#define BM_CORE1		0x88
#define BM_RCD_EN		0x44
#define BM_RCD_PC		0x48
#define BM_RCD_SP		0x4c
#define BM_LASTPC		0x60
#define BM_DEBUG_MODE		0x64
#define BM_LOCKUP0		0x68	/* cause, tval, iaddr, priv; then a second set */

/*
 * The stage 1a "phy" command used to run on a stack and with calibration
 * data in internal SRAM at 0x2f070000..0x2f07a000. That range belongs to the
 * radio heap now (esp32s31-radio-osal.c); the command uses kmalloc memory.
 */
#define S31R_CAL_SIZE		1904	/* sizeof(esp_phy_calibration_data_t) */
#define S31R_KM_STACK_SIZE	(32 * 1024)

/* Entry points of the payload object (ILP32F code, integer arguments only). */
int register_chipv7_phy(const void *init_data, void *cal_data, int mode);
char *get_phy_version_str(void);

/* Writable state of the payload (tools/radio-payload/sections.lds). */
extern char s31r_payload_data_start[], s31r_payload_data_end[];
extern char s31r_payload_bss_start[], s31r_payload_bss_end[];

/*
 * PHY init data for ESP32-S31, the values ESP-IDF 2ef4b3a9 passes
 * (components/esp_phy/esp32s31/phy_init_data.c with default configuration),
 * captured on the board with tools/idf-phy-ref.
 */
static const u8 s31r_phy_init_data[128] = {
	0x01, 0x00, 0x50, 0x50, 0x50, 0x50, 0x4c, 0x48,
	0x50, 0x50, 0x4c, 0x48, 0x40, 0x3c, 0x3c, 0x3c,
	0x4c, 0x4c, 0x48, 0x44,
	[127] = 0x51,
};

static u8 s31r_last_cal[S31R_CAL_SIZE];

static inline u32 rd(u32 addr)
{
	return readl((void __iomem *)(unsigned long)addr);
}

static inline void wr(u32 addr, u32 val)
{
	writel(val, (void __iomem *)(unsigned long)addr);
}

/* ---- SoC bus monitor: live PC/SP of each core ---- */

static void __iomem *s31r_bm;
static void __iomem *s31r_busmon_ctrl;

static void s31r_pc_record_enable(void)
{
	/* Bus monitor clocks for both cores, then RECORDEN | PDEBUGEN. */
	writel(readl(s31r_busmon_ctrl) | BIT(0) | BIT(4), s31r_busmon_ctrl);
	writel(3, s31r_bm + BM_RCD_EN);
	writel(3, s31r_bm + BM_CORE1 + BM_RCD_EN);
}

static void s31r_pc_show(void)
{
	int cpu, i;

	s31r_pc_record_enable();
	for (cpu = 0; cpu < 2; cpu++) {
		void __iomem *b = s31r_bm + cpu * BM_CORE1;

		for (i = 0; i < 3; i++)
			pr_info("pc: core%d pc=%08x sp=%08x\n", cpu,
				readl(b + BM_RCD_PC), readl(b + BM_RCD_SP));
		pr_info("pc: core%d lastpc_before_exc=%08x debug_mode=%08x\n", cpu,
			readl(b + BM_LASTPC), readl(b + BM_DEBUG_MODE));
		for (i = 0; i < 2; i++)
			pr_info("pc: core%d lockup%d cause=%08x tval=%08x iaddr=%08x priv=%08x\n",
				cpu, i, readl(b + BM_LOCKUP0 + 16 * i),
				readl(b + BM_LOCKUP0 + 16 * i + 4),
				readl(b + BM_LOCKUP0 + 16 * i + 8),
				readl(b + BM_LOCKUP0 + 16 * i + 12));
	}
}

/*
 * ---- watchdog: where is the CPU if the call does not come back ----
 *
 * Runs on the other CPU and reads the stuck core through the bus monitor: a
 * core that stops taking interrupts cannot report on itself.
 */

static struct hrtimer s31r_wd;
static int s31r_wd_cpu;
static int s31r_wd_left;

static enum hrtimer_restart s31r_wd_fn(struct hrtimer *t)
{
	void __iomem *b = s31r_bm + s31r_wd_cpu * BM_CORE1;

	if (s31r_wd_left <= 0)
		return HRTIMER_NORESTART;
	s31r_wd_left--;
	pr_info("wd: core%d pc=%08x sp=%08x pc=%08x lastpc_before_exc=%08x\n",
		s31r_wd_cpu, readl(b + BM_RCD_PC), readl(b + BM_RCD_SP),
		readl(b + BM_RCD_PC), readl(b + BM_LASTPC));
	pr_info("wd: core%d last traps: cause=%08x tval=%08x iaddr=%08x priv=%x | cause=%08x tval=%08x iaddr=%08x priv=%x\n",
		s31r_wd_cpu, readl(b + BM_LOCKUP0), readl(b + BM_LOCKUP0 + 4),
		readl(b + BM_LOCKUP0 + 8), readl(b + BM_LOCKUP0 + 12),
		readl(b + BM_LOCKUP0 + 16), readl(b + BM_LOCKUP0 + 20),
		readl(b + BM_LOCKUP0 + 24), readl(b + BM_LOCKUP0 + 28));
	hrtimer_forward_now(t, ms_to_ktime(500));
	return HRTIMER_RESTART;
}

/*
 * ---- start over: put the payload's memory back as it was at boot ----
 *
 * register_chipv7_phy only calibrates on its first call. To exercise the full
 * path repeatedly, restore the payload's .data, clear its .bss and restore the
 * two ROM PHY pointers in internal SRAM (rom_phyFuns, phy_param_rom).
 * Hardware state is not reset.
 */

#define ROM_PHY_VARS		0x2f07fc3c

static void *s31r_data_snap;
static u32 s31r_rom_vars_snap[2];
static bool s31r_rom_vars_valid;

static void s31r_payload_fresh(void)
{
	if (!s31r_rom_vars_valid) {
		s31r_rom_vars_snap[0] = rd(ROM_PHY_VARS);
		s31r_rom_vars_snap[1] = rd(ROM_PHY_VARS + 4);
		s31r_rom_vars_valid = true;
		return;		/* first use: memory is still pristine */
	}
	memcpy(s31r_payload_data_start, s31r_data_snap,
	       s31r_payload_data_end - s31r_payload_data_start);
	memset(s31r_payload_bss_start, 0, s31r_payload_bss_end - s31r_payload_bss_start);
	wr(ROM_PHY_VARS, s31r_rom_vars_snap[0]);
	wr(ROM_PHY_VARS + 4, s31r_rom_vars_snap[1]);
}

/* ---- commands ---- */

/*
 * What ESP-IDF's esp_phy_common_clock_enable() + phy_module_enable() leave
 * behind (modem_clock.c, modem/port/esp32s31/modem_clock_impl.c), taken from
 * the register difference between app_main and the register_chipv7_phy call
 * (docs/radio/ref in the board repository), plus the one PMU setting that
 * ESP-IDF's pmu_init() makes at boot and our boot chain does not: the modem
 * clock gating code of the active state.
 */
/*
 * The two PMU settings ESP-IDF's pmu_init() makes at boot and our boot chain
 * does not (stage 1a): without them the modem clock gates stay shut and the
 * first baseband register access hangs the CPU.
 */
static void s31r_pmu_prep(bool pmu, bool icg_switch)
{
	u32 v;

	/*
	 * Both latches are checked in PMU_CLK_STATE0 first. The switch update
	 * strobe toggles the latched state: written a second time it turns the
	 * switch off again (seen on the board: 91580002 -> 91480002).
	 */
	if (pmu && ((rd(PMU_CLK_STATE0) >> 21) & 3) != 2) {
		/* PMU_HP_ACTIVE_DIG_ICG_MODEM_CODE = 2 (active), then latch it. */
		v = rd(PMU_HP_ACTIVE_ICG_MODEM);
		wr(PMU_HP_ACTIVE_ICG_MODEM, (v & 0x3fffffff) | 0x80000000);
		wr(PMU_IMM_MODEM_ICG, BIT(31));
	}
	if (pmu && icg_switch && !(rd(PMU_CLK_STATE0) & BIT(20))) {
		/*
		 * PMU_HP_ACTIVE_ICG_SYS_CLOCK_EN, latched by UPDATE_DIG_ICG_SWITCH.
		 * Without it the modem clock gates ignore the code above and the
		 * first baseband register access hangs the CPU.
		 */
		wr(PMU_HP_ACTIVE_SYSCLK, rd(PMU_HP_ACTIVE_SYSCLK) | BIT(27));
		wr(PMU_IMM_SLEEP_SYSCLK, BIT(28));
	}
	if (pmu && (rd(PMU_CLK_STATE0) & 0x00700000) != 0x00500000)
		pr_warn("pmu: clk_state0=%08x, modem clock gating is not in the expected state\n",
			rd(PMU_CLK_STATE0));
}

static void s31r_clk_show(const char *what)
{
	pr_info("%s: modem_conf=%08x syscon clk_conf=%08x clk_conf1=%08x power_st=%08x\n", what,
		rd(HP_MODEM_CONF), rd(MODEM_SYSCON + 0x04), rd(MODEM_SYSCON + 0x14),
		rd(MODEM_SYSCON + 0x0c));
	pr_info("%s: lpcon coex_lp=%08x wifi_lp=%08x clk_conf=%08x power_st=%08x pmu icg_modem=%08x clk_state0=%08x\n",
		what, rd(MODEM_LPCON + 0x08), rd(MODEM_LPCON + 0x0c),
		rd(MODEM_LPCON + 0x18), rd(MODEM_LPCON + 0x20),
		rd(PMU_HP_ACTIVE_ICG_MODEM), rd(PMU_CLK_STATE0));
}

static void s31r_modem_clk(const char *opt)
{
	bool wifipwr = !strstr(opt, "nowifipwr");
	u32 v;

	s31r_pmu_prep(!strstr(opt, "nopmu"), !strstr(opt, "noswitch"));

	/* Clock domain gating maps: ungated in the active and modem states. */
	wr(MODEM_SYSCON + 0x0c, 0x64646400);
	wr(MODEM_LPCON + 0x20, 0x66660000);

	/* Modem root clock: XTAL -> PLL_F160M, both gates off while switching. */
	v = rd(HP_MODEM_CONF);
	v |= BIT(0) | BIT(2);		/* apb clk, modem clk */
	v &= ~BIT(1);			/* out of reset */
	v &= ~(BIT(4) | BIT(5));
	wr(HP_MODEM_CONF, v);
	v |= BIT(3) | BIT(4);
	wr(HP_MODEM_CONF, v);

	/* Analog I2C master clock, and the Wi-Fi power clock ESP-IDF has on. */
	wr(MODEM_LPCON + 0x18, rd(MODEM_LPCON + 0x18) | BIT(2) | (wifipwr ? BIT(0) : 0));

	/* Baseband reset pulse, then the PHY and calibration clock gates. */
	v = rd(MODEM_SYSCON + 0x10);
	wr(MODEM_SYSCON + 0x10, v | BIT(8));
	wr(MODEM_SYSCON + 0x10, v & ~BIT(8));
	wr(MODEM_SYSCON + 0x04, rd(MODEM_SYSCON + 0x04) | BIT(28));
	wr(MODEM_SYSCON + 0x14, 0x003be5ff);

	pr_info("clk: modem_conf=%08x syscon clk_conf=%08x clk_conf1=%08x power_st=%08x\n",
		rd(HP_MODEM_CONF), rd(MODEM_SYSCON + 0x04), rd(MODEM_SYSCON + 0x14),
		rd(MODEM_SYSCON + 0x0c));
	pr_info("clk: lpcon clk_conf=%08x power_st=%08x pmu icg_modem=%08x clk_state0=%08x\n",
		rd(MODEM_LPCON + 0x18), rd(MODEM_LPCON + 0x20),
		rd(PMU_HP_ACTIVE_ICG_MODEM), rd(PMU_CLK_STATE0));
}

static int s31r_phy(char *args)
{
	enum { ST_THREAD, ST_KMALLOC } st = ST_KMALLOC;
	bool kmcal = true, fresh = false;
	void *km_stack = NULL, *km_cal = NULL, *cal, *stack_top = NULL;
	int mode = 2, ret, repeat = 1, i, j, nonzero;
	unsigned long status, status_after;
	char *tok;
	ktime_t t0, t1;

	while ((tok = strsep(&args, " \t\n")) != NULL) {
		if (!*tok)
			continue;
		if (!strcmp(tok, "kstack"))
			st = ST_THREAD;
		else if (!strcmp(tok, "kmstack"))
			st = ST_KMALLOC;
		else if (!strcmp(tok, "kmcal"))
			kmcal = true;
		else if (!strcmp(tok, "sram"))
			return -EBUSY;	/* the range is the radio heap's now */
		else if (!strcmp(tok, "fresh"))
			fresh = true;
		else if (!strncmp(tok, "cpu", 3))
			continue;
		else if (tok[0] == 'x' && !kstrtoint(tok + 1, 0, &repeat))
			continue;
		else if (kstrtoint(tok, 0, &mode))
			return -EINVAL;
	}

	if (kmcal) {
		km_cal = kzalloc(S31R_CAL_SIZE, GFP_KERNEL);
		if (!km_cal)
			return -ENOMEM;
		cal = km_cal;
	} else {
		return -EINVAL;
	}
	if (st == ST_KMALLOC) {
		km_stack = kmalloc(S31R_KM_STACK_SIZE, GFP_KERNEL);
		if (!km_stack) {
			kfree(km_cal);
			return -ENOMEM;
		}
		stack_top = km_stack + S31R_KM_STACK_SIZE;
	}

	pr_info("phy: rom words %08x %08x, version %s\n", rd(ROM_BASE + 0x10),
		rd(ROM_BASE + 0x14), get_phy_version_str());
	pr_info("phy: calling register_chipv7_phy(init=%p cal=%p mode=%d) stack=%s cpu%d\n",
		s31r_phy_init_data, cal, mode,
		st == ST_THREAD ? "thread" : "kmalloc",
		raw_smp_processor_id());


	/* The first call of a boot always records the ROM pointers. */
	if (!s31r_rom_vars_valid)
		s31r_payload_fresh();

	for (i = 0; i < repeat; i++) {
		if (i)
			memset(cal, 0, S31R_CAL_SIZE);
		if (fresh)
			s31r_payload_fresh();

		/* ROM code may use F registers; nothing else in this kernel does. */
		csr_set(CSR_SSTATUS, SR_FS_INITIAL);
		status = csr_read(CSR_SSTATUS);
		t0 = ktime_get();
		if (stack_top)
			ret = s31r_call_on_stack(register_chipv7_phy,
						 (long)s31r_phy_init_data, (long)cal, mode,
						 stack_top);
		else
			ret = register_chipv7_phy(s31r_phy_init_data, cal, mode);
		t1 = ktime_get();
		status_after = csr_read(CSR_SSTATUS);
		csr_clear(CSR_SSTATUS, SR_FS);

		s31r_wd_left = 0;
		memcpy(s31r_last_cal, cal, S31R_CAL_SIZE);
		nonzero = 0;
		for (j = 12; j < S31R_CAL_SIZE; j++)
			nonzero += !!((u8 *)cal)[j];

		/* Bytes 4..11 of the calibration data hold the MAC address: not logged. */
		pr_info("phy: #%d register_chipv7_phy returned %d after %lld us (sstatus before %08lx after %08lx)\n",
			i + 1, ret, ktime_us_delta(t1, t0), status, status_after);
		pr_info("phy: #%d cal[0..3]=%*ph cal[12..27]=%*ph nonzero=%d crc32(cal[12..])=%08x\n",
			i + 1, 4, cal, 16, cal + 12, nonzero,
			crc32_le(~0, cal + 12, S31R_CAL_SIZE - 12));
		if (i == 0 || i == repeat - 1)
			pr_info("phy: after: ana_pll_ctrl0=%08x rf_pwc=%08x wifi_bb_cfg=%08x i2c_ana_mst[0]=%08x\n",
				rd(HP_SYS_CLKRST + 0x174), rd(PMU + 0x184),
				rd(MODEM_SYSCON + 0x18), rd(I2C_ANA_MST));
	}

	kfree(km_stack);
	kfree(km_cal);
	return 0;
}

/*
 * ---- stage 2: Wi-Fi ----
 *
 *   echo "phyen"                 > ...  ESP-IDF's complete esp_phy_enable()
 *   echo "wifi init [srxN] [drxN]" > ...  coex + esp_wifi_init_internal
 *   echo "wifi start"            > ...  station mode, esp_wifi_start, wait
 *                                        for WIFI_EVENT_STA_START
 *   echo "wifi scan [xN]"        > ...  blocking scan, print the results
 *   echo "wifi stop"             > ...  esp_wifi_stop
 *   echo "wifi stat"             > ...  heap, tasks, interrupts, timers
 *   echo "wifi all"              > ...  init, start, scan
 *   echo "loglevel N"            > ...  library log level (default 3, info)
 *
 * Stage 3 (esp32s31-radio-cfg80211.c) registers wlan0; "ip link set wlan0 up"
 * does init and start, "down" does stop. While wlan0 is up only "wifi scan"
 * and "wifi stat" are accepted here.
 *   echo "cfg synth 1|0"         > ...  cfg80211 scans report BSS entries
 *                                        synthesised from the scan records
 *                                        instead of the received frames
 *   echo "cfg verbose 1|0"       > ...  one line per BSS (no names) per scan
 *   echo "cfg psk <key>"         > ...  WPA2 passphrase (8 to 63 characters) or
 *                                       PSK (64 hex digits) for the next
 *                                       connect; never logged; "cfg psk"
 *                                       alone forgets it
 *   echo "wpa selftest"          > ...  supplicant self-test (test vectors)
 *
 * For telling a transmitter problem from a link problem (while wlan0 is up):
 *   echo "wifi txstat diag"      > ...  where the library's transmit exchanges
 *                                       failed, the rate its rate control stood
 *                                       at per frame, receive counters
 *   echo "caldata"               > ...  the PHY calibration data of this boot
 *   echo "anareg"                > ...  the analog registers the PHY sets up
 *   echo "anaw BLOCK HOST REG VAL" > ... write one of them
 *   echo "cfg xtalduty N"        > ...  crystal duty setting for 2421 to 2459
 *                                       MHz (0: the PHY's calibration)
 *   echo "cfg near 0|1"          > ...  transmit power cap close to the access
 *                                       point (on by default)
 */

/* CPU clock the boot chain sets (CPLL, 320 MHz); the ROM delay loop needs it. */
#define S31R_CPU_MHZ		320
#define WIFI_EVENT_SCAN_DONE	S31R_EVENT_SCAN_DONE
#define WIFI_EVENT_STA_START	S31R_EVENT_STA_START
#define WIFI_EVENT_STA_STOP	S31R_EVENT_STA_STOP
#define S31R_MAX_AP		32

/* What has been done to the Wi-Fi library so far; changed under s31r_lock. */
bool s31r_wifi_inited, s31r_wifi_started;

static const char *s31r_authmode(u8 m)
{
	static const char * const n[] = {
		"open", "wep", "wpa", "wpa2", "wpa/wpa2", "enterprise", "wpa3",
		"wpa2/wpa3", "wapi", "owe",
	};

	return m < ARRAY_SIZE(n) ? n[m] : "other";
}

static int s31r_wifi_init(int srx, int drx)
{
	int r;

	s31r_pmu_prep(true, true);
	pr_info("wifi: s_ticks_per_us (rom) %u, free sram %u\n", rd(0x2f07fa2c),
		(u32)s31k_free_heap());
	r = s31w_init(S31R_CPU_MHZ, srx, drx);
	pr_info("wifi: init returned %d (0x%x)\n", r, r);
	if (!r)
		s31r_wifi_inited = true;
	s31r_clk_show("wifi init");
	s31k_stat();
	return r ? -EIO : 0;
}

static int s31r_wifi_start(void)
{
	int r;

	s31k_event_clear(WIFI_EVENT_STA_START);
	r = s31w_start();
	pr_info("wifi: start returned %d (0x%x)\n", r, r);
	if (r)
		return -EIO;
	r = s31k_wait_event(WIFI_EVENT_STA_START, 5000);
	pr_info("wifi: WIFI_EVENT_STA_START %s\n", r ? "NOT seen within 5 s" : "received");
	if (!r)
		s31r_wifi_started = true;
	s31r_clk_show("wifi start");
	s31k_stat();
	return r;
}

static int s31r_wifi_scan(void)
{
	struct s31w_ap *ap;
	int count = 0, r, n, i;
	ktime_t t0 = ktime_get();

	s31k_event_clear(WIFI_EVENT_SCAN_DONE);
	r = s31w_scan(&count);
	pr_info("wifi: scan returned %d (0x%x) after %lld ms, %d access points\n", r, r,
		ktime_ms_delta(ktime_get(), t0), count);
	if (r)
		return -EIO;
	ap = kcalloc(S31R_MAX_AP, sizeof(*ap), GFP_KERNEL);
	if (!ap)
		return -ENOMEM;
	n = s31w_scan_get(ap, S31R_MAX_AP);
	if (n < 0) {
		pr_info("wifi: reading the scan records failed: 0x%x\n", -n);
		kfree(ap);
		return -EIO;
	}
	/* Network names and addresses are deliberately not printed. */
	for (i = 0; i < n; i++)
		pr_info("wifi: ap %2d: channel %2u rssi %4d auth %s 11%s%s%s%s ssid_len %u\n",
			i + 1, ap[i].channel, ap[i].rssi, s31r_authmode(ap[i].authmode),
			ap[i].phy_11b ? "b" : "", ap[i].phy_11g ? "g" : "",
			ap[i].phy_11n ? "n" : "", ap[i].phy_11ax ? "ax" : "", ap[i].ssid_len);
	pr_info("wifi: scan done, %d records\n", n);
	kfree(ap);
	s31k_stat();
	return 0;
}

static int s31r_wifi_stop(void)
{
	int r, ev;

	s31k_event_clear(WIFI_EVENT_STA_STOP);
	r = s31w_stop();
	pr_info("wifi: stop returned %d (0x%x)\n", r, r);
	if (r)
		return -EIO;
	ev = s31k_wait_event(WIFI_EVENT_STA_STOP, 5000);
	pr_info("wifi: WIFI_EVENT_STA_STOP %s\n", ev ? "NOT seen within 5 s" : "received");
	s31r_wifi_started = false;
	return 0;
}

/* For the cfg80211 driver: bring the library to "started", or stop it. */
int s31r_wifi_up(void)
{
	int r = 0;

	if (!s31r_wifi_inited)
		r = s31r_wifi_init(0, 0);
	if (!r && !s31r_wifi_started)
		r = s31r_wifi_start();
	return r;
}

int s31r_wifi_down(void)
{
	return s31r_wifi_started ? s31r_wifi_stop() : 0;
}

static int s31r_wifi(char *args)
{
	int srx = 0, drx = 0, repeat = 1, r;
	char *tok, *sub = NULL, *arg2 = NULL;

	while ((tok = strsep(&args, " \t\n")) != NULL) {
		if (!*tok || !strncmp(tok, "cpu", 3))
			continue;
		if (!strncmp(tok, "srx", 3) && !kstrtoint(tok + 3, 0, &srx))
			continue;
		if (!strncmp(tok, "drx", 3) && !kstrtoint(tok + 3, 0, &drx))
			continue;
		if (tok[0] == 'x' && !kstrtoint(tok + 1, 0, &repeat))
			continue;
		if (!sub)
			sub = tok;
		else if (!arg2)
			arg2 = tok;
	}
	if (!sub)
		return -EINVAL;
	/* While wlan0 is up the interface owns init, start and stop. */
	if (s31c_is_up() && strcmp(sub, "scan") && strcmp(sub, "stat") &&
	    strcmp(sub, "txstat") && strcmp(sub, "dump"))
		return -EBUSY;
	if (!strcmp(sub, "txstat") || !strcmp(sub, "dump")) {
		/*
		 * "wifi txstat on|off|get|diag": the library's transmit
		 * statistics for best effort traffic ("diag": where the
		 * exchanges fail, and receive counters by frame format, in
		 * the log). "wifi dump N": the library prints
		 * its own counters (N: 1 buffers, 2 rx/tx, 4 hardware, 8
		 * diagnostics, 16 power save).
		 */
		u32 st[16] = { };

		if (!s31r_wifi_started || !arg2)
			return -EINVAL;
		if (sub[0] == 'd') {
			if (kstrtoint(arg2, 0, &r))
				return -EINVAL;
			r = s31w_statis_dump(r);
			pr_info("wifi: esp_wifi_statis_dump %d\n", r);
			return r ? -EIO : 0;
		}
		if (strcmp(arg2, "get")) {
			r = s31w_txstat(!strcmp(arg2, "diag") ? 3 : !strcmp(arg2, "on"), st);
			pr_info("wifi: tx statistics %s: %d\n", arg2, r);
			return r ? -EIO : 0;
		}
		r = s31w_txstat(2, st);
		pr_info("wifi: txstat (%d): enable %u complete %u success %u, edca retries %u, collisions %u, timeouts %u, failures %u, no memory %u, error a0 %u\n",
			r, st[0], st[1], st[2], st[3], st[4], st[5], st[13], st[12], st[14]);
		pr_info("wifi: txstat: acks %u, block acks %u (frames acknowledged in them %u, widest %u), round trip us min %u max %u total %u (mean %u)\n",
			st[6], st[7], st[8], st[15], st[9], st[10], st[11],
			st[1] ? st[11] / st[1] : 0);
		return r ? -EIO : 0;
	}
	if (!strcmp(sub, "init"))
		return s31r_wifi_init(srx, drx);
	if (!strcmp(sub, "start"))
		return s31r_wifi_start();
	if (!strcmp(sub, "scan")) {
		for (r = 0; !r && repeat-- > 0; )
			r = s31r_wifi_scan();
		return r;
	}
	if (!strcmp(sub, "stop"))
		return s31r_wifi_stop();
	if (!strcmp(sub, "stat")) {
		s31r_clk_show("wifi stat");
		s31k_stat();
		s31c_stat();
		return 0;
	}
	if (!strcmp(sub, "all")) {
		r = s31r_wifi_inited ? 0 : s31r_wifi_init(srx, drx);
		if (!r && !s31r_wifi_started)
			r = s31r_wifi_start();
		if (!r)
			r = s31r_wifi_scan();
		return r;
	}
	return -EINVAL;
}

/* ------------------------------------------------- stage 6a: Bluetooth */

/*
 * The Bluetooth controller of the payload, driven with raw HCI from
 * /proc/s31radio. No hci_dev yet: commands are built here and the
 * controller's answers are printed. Device addresses are never printed.
 *
 *   bt init      esp_bt_controller_init()
 *   bt enable    esp_bt_controller_enable(), registers the receive callback
 *   bt test      HCI Reset, Read Local Version Information, Read BD_ADDR
 *   bt scan [s]  passive LE scan (receive only) for s seconds, default 5:
 *                event masks, LE Set Scan Parameters (passive), scan enable,
 *                wait, scan disable; prints report and advertiser counts
 *   bt hci <hex bytes>   one H4 packet as given, type byte first
 *   bt stat, bt all (init, enable, test)
 *   bt lp 0|1    the rescue of a missed wake target off, on (s31b_lp_show)
 *   bt register  register hci0 now (only needed with
 *                CONFIG_ESP32S31_RADIO_BT_HCI_DEFER)
 *
 * Stage 6b (esp32s31-radio-hci.c) registers hci0 with the kernel's Bluetooth
 * core. While hci0 is up, only "bt stat" is accepted here.
 *   bt disable force   known not to work, see s31b_exec()
 */
#define S31B_MAX_ADV	256

static DECLARE_COMPLETION(s31b_cmd_done);
static u16 s31b_want_opcode;
static u8 s31b_cmd_status;
static bool s31b_verbose_events = true;
static unsigned long s31b_events, s31b_adv_reports, s31b_adv_packets, s31b_dropped;
static int s31b_rssi_min, s31b_rssi_max;
static u64 s31b_adv_key[S31B_MAX_ADV];
static unsigned int s31b_adv_count, s31b_adv_public;

static void s31b_scan_reset(void)
{
	s31b_adv_reports = 0;
	s31b_adv_packets = 0;
	s31b_adv_count = 0;
	s31b_adv_public = 0;
	s31b_rssi_min = 127;
	s31b_rssi_max = -128;
}

/* LE Advertising Report, one report per event (what this controller sends). */
static void s31b_adv_report(const u8 *p, u32 len)
{
	unsigned int i;
	u64 key = 0;
	s8 rssi;

	s31b_adv_packets++;
	s31b_adv_reports += p[4];
	if (p[4] != 1 || len < 15 || len != 15u + p[13])
		return;
	rssi = (s8)p[len - 1];
	if (rssi != 127) {
		s31b_rssi_min = min_t(int, s31b_rssi_min, rssi);
		s31b_rssi_max = max_t(int, s31b_rssi_max, rssi);
	}
	for (i = 0; i < 7; i++)
		key = key << 8 | p[6 + i];	/* address type, address */
	key |= 1ULL << 63;
	for (i = 0; i < s31b_adv_count; i++)
		if (s31b_adv_key[i] == key)
			return;
	if (s31b_adv_count < S31B_MAX_ADV) {
		s31b_adv_key[s31b_adv_count++] = key;
		if (p[6] == 0)
			s31b_adv_public++;
	}
}

/* Called by the payload from the controller task. */
void s31k_bt_rx(const u8 *p, u32 len)
{
	char line[3 * 40 + 1];
	u16 opcode = 0;
	bool bdaddr;
	u32 i, n;

	s31b_events++;
	/* Stage 6b: while hci0 is open every packet belongs to the HCI core. */
	if (s31h_rx(p, len))
		return;
	if (len < 3 || p[0] != 0x04) {
		s31b_dropped++;
		pr_info("bt: rx type %02x len %u (not an event)\n", len ? p[0] : 0, len);
		return;
	}
	if (p[1] == 0x3e && len >= 5 && p[3] == 0x02) {
		s31b_adv_report(p, len);
		return;
	}
	if (p[1] == 0x0e && len >= 7)		/* Command Complete */
		opcode = p[4] | p[5] << 8;
	else if (p[1] == 0x0f && len >= 7)	/* Command Status */
		opcode = p[5] | p[6] << 8;
	/* Read BD_ADDR answer: status, then the six address bytes. */
	bdaddr = p[1] == 0x0e && opcode == 0x1009;
	if (s31b_verbose_events) {
		n = min_t(u32, len, 40);
		for (i = 0; i < n; i++) {
			if (bdaddr && i >= 7)
				sprintf(line + 3 * i, " xx");
			else
				sprintf(line + 3 * i, " %02x", p[i]);
		}
		pr_info("bt: event len %u:%s%s\n", len, line, len > n ? " ..." : "");
	}
	if (opcode && opcode == s31b_want_opcode) {
		s31b_cmd_status = p[1] == 0x0e ? p[6] : p[3];
		complete(&s31b_cmd_done);
	}
}

static int s31b_cmd_opt(const char *name, u16 opcode, const u8 *params, u8 plen, bool quiet)
{
	bool verbose = s31b_verbose_events;
	u8 buf[4 + 64];
	ktime_t t0;
	int r;

	if (plen > 64)
		return -EINVAL;
	buf[0] = 0x01;
	buf[1] = opcode & 0xff;
	buf[2] = opcode >> 8;
	buf[3] = plen;
	if (plen)
		memcpy(buf + 4, params, plen);
	reinit_completion(&s31b_cmd_done);
	s31b_want_opcode = opcode;
	s31b_cmd_status = 0xff;
	if (quiet)
		s31b_verbose_events = false;
	t0 = ktime_get();
	r = s31b_hci_send(buf, 4 + plen);
	if (r) {
		s31b_verbose_events = verbose;
		pr_info("bt: %s (opcode 0x%04x): send failed 0x%x\n", name, opcode, r);
		return -EIO;
	}
	r = wait_for_completion_timeout(&s31b_cmd_done, 2 * HZ) ? 0 : -ETIMEDOUT;
	s31b_want_opcode = 0;
	s31b_verbose_events = verbose;
	if (r) {
		pr_info("bt: %s (opcode 0x%04x): NO ANSWER within 2 s\n", name, opcode);
		return r;
	}
	if (!quiet || s31b_cmd_status)
		pr_info("bt: %s (opcode 0x%04x): answered after %lld us, status 0x%02x\n", name,
			opcode, ktime_us_delta(ktime_get(), t0), s31b_cmd_status);
	return s31b_cmd_status ? -EIO : 0;
}

static int s31b_cmd(const char *name, u16 opcode, const u8 *params, u8 plen)
{
	return s31b_cmd_opt(name, opcode, params, plen, false);
}

static int s31b_do_init(void)
{
	ktime_t t0;
	int r;

	s31r_pmu_prep(true, true);
	pr_info("bt: s_ticks_per_us (rom) %u, free sram %u\n", rd(0x2f07fa2c),
		(u32)s31k_free_heap());
	t0 = ktime_get();
	r = s31b_init(S31R_CPU_MHZ);
	pr_info("bt: esp_bt_controller_init returned %d (0x%x) after %lld us, status %d\n", r, r,
		ktime_us_delta(ktime_get(), t0), s31b_status());
	s31r_clk_show("bt init");
	s31k_stat();
	return r ? -EIO : 0;
}

static int s31b_do_enable(void)
{
	ktime_t t0 = ktime_get();
	int r = s31b_enable();

	pr_info("bt: esp_bt_controller_enable returned %d (0x%x) after %lld us, status %d\n", r, r,
		ktime_us_delta(ktime_get(), t0), s31b_status());
	s31r_clk_show("bt enable");
	s31k_stat();
	return r ? -EIO : 0;
}

/*
 * For the HCI device (esp32s31-radio-hci.c). Both are called from a radio
 * task with s31r_lock held.
 */
int s31b_bringup(void)
{
	int r = s31b_status() >= 1 ? 0 : s31b_do_init();

	if (!r && s31b_status() < 2)
		r = s31b_do_enable();
	return r;
}

/* HCI Reset through the raw path: stops scanning, back to standby. */
int s31b_reset_quiet(void)
{
	if (s31b_status() < 2)
		return 0;
	return s31b_cmd_opt("reset (hci0 closed)", 0x0c03, NULL, 0, true);
}

static int s31b_test(void)
{
	int r;

	r = s31b_cmd("reset", 0x0c03, NULL, 0);
	if (!r)
		r = s31b_cmd("read local version", 0x1001, NULL, 0);
	if (!r)
		r = s31b_cmd("read bd_addr", 0x1009, NULL, 0);
	return r;
}

static int s31b_scan(unsigned int secs)
{
	/* LE Set Scan Parameters: passive, interval and window 100 ms, public, accept all. */
	static const u8 params[] = { 0x00, 0xa0, 0x00, 0xa0, 0x00, 0x00, 0x00 };
	static const u8 on[] = { 0x01, 0x00 }, off[] = { 0x00, 0x00 };
	/*
	 * After a reset the event mask leaves LE Meta events (bit 61) off, so
	 * no advertising report would reach the host. What a host sets first.
	 */
	static const u8 evmask[] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x3f };
	static const u8 le_evmask[] = { 0x1f, 0, 0, 0, 0, 0, 0, 0 };
	unsigned long n;
	int r;

	s31b_scan_reset();
	r = s31b_cmd("set event mask", 0x0c01, evmask, sizeof(evmask));
	if (!r)
		r = s31b_cmd("le set event mask", 0x2001, le_evmask, sizeof(le_evmask));
	if (!r)
		r = s31b_cmd("le set scan parameters (passive)", 0x200b, params,
			     sizeof(params));
	if (!r)
		r = s31b_cmd("le set scan enable 1", 0x200c, on, sizeof(on));
	if (r)
		return r;
	msleep(secs * 1000);
	r = s31b_cmd("le set scan enable 0", 0x200c, off, sizeof(off));
	msleep(100);
	n = s31b_adv_reports;
	msleep(1000);
	pr_info("bt: advertising reports in the second after the scan was disabled: %lu\n",
		s31b_adv_reports - n);
	if (s31b_adv_reports)
		pr_info("bt: passive scan %u s: %lu advertising reports in %lu events, %u advertisers (%u public, %u random), rssi %d to %d dBm\n",
			secs, s31b_adv_reports, s31b_adv_packets, s31b_adv_count, s31b_adv_public,
			s31b_adv_count - s31b_adv_public, s31b_rssi_min, s31b_rssi_max);
	else
		pr_info("bt: passive scan %u s: no advertising report\n", secs);
	s31k_stat();
	return r;
}

/*
 * The controller's wake from sleep. When the host starts something while the
 * controller sleeps, the library writes "counter + 2" as the target of the
 * modem's low-power timer and waits for it with no time limit. A target that
 * the 100 kHz counter has passed by then is only reached when the 24-bit
 * counter has wrapped, 168 s later, with the controller task spinning on the
 * radio CPU. The payload watches that wait, counts a missed target and
 * writes it again ("rescue"); "bt lp 0" switches the rescue off.
 */
static void s31b_lp_show(void)
{
	u32 st[S31B_LP_STAT_WORDS] = { };
	u32 *d = st + 8;

	s31b_lp_stat(st);
	pr_info("bt: lp timer: wake waits %u, targets missed %u, rescued %u in %u tries, not rescued %u, rescue %s; last miss: target %06x counter %06x\n",
		st[0], st[1], st[2], st[3], st[4], st[7] ? "on" : "off", st[5], st[6]);
	if (!d[22])
		return;
	/* A payload built with BT_LP_DEBUG=1. */
	pr_info("bt: lp timer: debug: target rewritten %u; counter ticks from its read to after the write 0:%u 1:%u 2:%u more:%u odd:%u, of the missed ones 0:%u 1:%u 2:%u more:%u\n",
		d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8], d[9]);
	pr_info("bt: lp timer: debug: us between the critical section enters <1:%u <2:%u <4:%u <8:%u <16:%u more:%u, of the missed ones <1:%u <2:%u <4:%u <8:%u <16:%u more:%u (%u time counts per us)\n",
		d[10], d[11], d[12], d[13], d[14], d[15], d[16], d[17], d[18], d[19], d[20],
		d[21], d[22]);
}

static int s31b_exec(char *args)
{
	char *sub = args ? strsep(&args, " \t\n") : NULL;
	u8 pkt[68];
	u32 n = 0, v;
	char *tok;
	int r;

	if (!sub || !*sub)
		return -EINVAL;
	if (!strcmp(sub, "register"))
		return s31h_register();
	if (!strcmp(sub, "lp")) {
		tok = args ? strsep(&args, " \t\n") : NULL;
		if (!tok || kstrtou32(tok, 0, &v))
			return -EINVAL;
		s31b_lp_ctl(v);
		s31b_lp_show();
		return 0;
	}
	/* While hci0 is up the controller belongs to the HCI core. */
	if (s31h_running() && strcmp(sub, "stat")) {
		pr_info("bt: hci0 is up, raw commands are refused\n");
		return -EBUSY;
	}
	if (!strcmp(sub, "init"))
		return s31b_do_init();
	if (!strcmp(sub, "enable"))
		return s31b_do_enable();
	if (!strcmp(sub, "test"))
		return s31b_test();
	if (!strcmp(sub, "all")) {
		r = s31b_status() >= 1 ? 0 : s31b_do_init();
		if (!r && s31b_status() < 2)
			r = s31b_do_enable();
		if (!r)
			r = s31b_test();
		return r;
	}
	if (!strcmp(sub, "scan")) {
		v = 5;
		tok = args ? strsep(&args, " \t\n") : NULL;
		if (tok && *tok && (kstrtou32(tok, 0, &v) || v < 1 || v > 30))
			return -EINVAL;
		return s31b_scan(v);
	}
	if (!strcmp(sub, "hci")) {
		while (args && (tok = strsep(&args, " \t\n")) != NULL) {
			if (!*tok)
				continue;
			if (n == sizeof(pkt) || kstrtou32(tok, 16, &v) || v > 0xff)
				return -EINVAL;
			pkt[n++] = v;
		}
		if (n < 4 || pkt[0] != 0x01 || pkt[3] != n - 4)
			return -EINVAL;
		return s31b_cmd("hci", pkt[1] | pkt[2] << 8, pkt + 4, pkt[3]);
	}
	if (!strcmp(sub, "disable")) {
		/*
		 * esp_bt_controller_disable() deletes the controller task and
		 * then its event queue. Deleting another task is not implemented
		 * in the OS layer: the task stays blocked on a freed queue, and a
		 * later enable cannot hook the MAC interrupts again (seen: HCI
		 * commands answer, a scan reports nothing). Reboot instead.
		 */
		tok = args ? strsep(&args, " \t\n") : NULL;
		if (!tok || strcmp(tok, "force")) {
			pr_info("bt: disable is not supported yet (needs task deletion); reboot instead\n");
			return -EOPNOTSUPP;
		}
		r = s31b_disable();
		pr_info("bt: esp_bt_controller_disable returned %d (0x%x), status %d\n", r, r,
			s31b_status());
		s31r_clk_show("bt disable");
		return r ? -EIO : 0;
	}
	if (!strcmp(sub, "stat")) {
		pr_info("bt: controller status %d, events %lu, not events %lu\n", s31b_status(),
			s31b_events, s31b_dropped);
		s31h_stat();
		s31b_lp_show();
		s31r_clk_show("bt stat");
		s31k_stat();
		return 0;
	}
	return -EINVAL;
}

static int s31r_exec(char *line)
{
	char *cmd = strsep(&line, " \t\n");
	u32 addr, val, n = 1, i;
	char *a, *b;

	if (!cmd || !*cmd)
		return -EINVAL;

	if (!strcmp(cmd, "r")) {
		a = strsep(&line, " \t\n");
		b = strsep(&line, " \t\n");
		if (!a || kstrtou32(a, 16, &addr))
			return -EINVAL;
		if (b && *b && kstrtou32(b, 0, &n))
			return -EINVAL;
		addr &= ~3;
		for (i = 0; i < n && i < 64; i++)
			pr_info("r %08x %08x\n", addr + 4 * i, rd(addr + 4 * i));
		return 0;
	}
	if (!strcmp(cmd, "w")) {
		a = strsep(&line, " \t\n");
		b = strsep(&line, " \t\n");
		if (!a || !b || kstrtou32(a, 16, &addr) || kstrtou32(b, 16, &val))
			return -EINVAL;
		addr &= ~3;
		wr(addr, val);
		pr_info("w %08x %08x readback %08x\n", addr, val, rd(addr));
		return 0;
	}
	if (!strcmp(cmd, "clk")) {
		s31r_modem_clk(line ? line : "");
		return 0;
	}
	if (!strcmp(cmd, "ver")) {
		pr_info("phy_version %s\n", get_phy_version_str());
		return 0;
	}
	if (!strcmp(cmd, "anareg")) {
		/*
		 * The analog registers the PHY library configures (its
		 * internal I2C master), 32 per block, for comparing boots.
		 */
		static u8 reg[16 * 32], blk[16];
		int nb;

		if (!s31r_wifi_started)
			return -EINVAL;
		nb = s31w_i2cdump(reg, blk);
		for (i = 0; i < nb; i++)
			pr_info("anareg block %3u: %*ph\n", blk[i], 32, reg + 32 * i);
		return 0;
	}
	if (!strcmp(cmd, "anaw")) {
		/* "anaw <block> <host> <register> <value>": write one of them. A probe. */
		int v[4];

		if (!s31r_wifi_started)
			return -EINVAL;
		for (i = 0; i < 4; i++) {
			a = strsep(&line, " \t\n");
			if (!a || kstrtoint(a, 0, &v[i]) || v[i] < 0 || v[i] > 255)
				return -EINVAL;
		}
		pr_info("anaw block %d host %d register %d: wrote 0x%02x, reads 0x%02x\n",
			v[0], v[1], v[2], v[3], s31w_i2cwrite(v[0], v[1], v[2], v[3]));
		return 0;
	}
	if (!strcmp(cmd, "caldata")) {
		/*
		 * The calibration data of the last PHY start, as ESP-IDF would
		 * store it (a full calibration runs at every start here). The
		 * address in bytes 4 to 9 is not printed.
		 */
		static u8 cal[1904];
		u32 count = 0;
		int len = s31w_caldata(cal, sizeof(cal), &count);

		memset(cal + 4, 0, min(len, 10) > 4 ? min(len, 10) - 4 : 0);
		pr_info("caldata: %d bytes, stored %u times, crc32 %08x\n", len, count,
			crc32_le(~0, cal, len));
		print_hex_dump(KERN_INFO, "s31radio: caldata ", DUMP_PREFIX_OFFSET, 32, 1,
			       cal, len, false);
		return 0;
	}
	if (!strcmp(cmd, "phy"))
		return s31r_phy(line);
	if (!strcmp(cmd, "wifi"))
		return s31r_wifi(line);
	if (!strcmp(cmd, "bt"))
		return s31b_exec(line);
	if (!strcmp(cmd, "phyen")) {
		ktime_t t0;

		s31r_pmu_prep(true, true);
		pr_info("phyen: s_ticks_per_us (rom) %u\n", rd(0x2f07fa2c));
		t0 = ktime_get();
		s31w_phy_enable(S31R_CPU_MHZ);
		pr_info("phyen: esp_phy_enable returned after %lld us\n",
			ktime_us_delta(ktime_get(), t0));
		s31r_clk_show("phyen");
		pr_info("phyen: after: ana_pll_ctrl0=%08x rf_pwc=%08x wifi_bb_cfg=%08x i2c_ana_mst[0]=%08x\n",
			rd(HP_SYS_CLKRST + 0x174), rd(PMU + 0x184),
			rd(MODEM_SYSCON + 0x18), rd(I2C_ANA_MST));
		return 0;
	}
	if (!strcmp(cmd, "phydis")) {
		s31w_phy_disable();
		s31r_clk_show("phydis");
		return 0;
	}
	if (!strcmp(cmd, "wpa")) {
		/*
		 * "wpa selftest": published vectors through the supplicant's
		 * crypto and a made-up WPA2-PSK handshake through its state
		 * machine, in the payload; nothing reaches the radio.
		 */
		u32 out[3] = { };
		int r;

		a = strsep(&line, " \t\n");
		if (!a || strcmp(a, "selftest"))
			return -EINVAL;
		if (!s31c_idle())
			return -EBUSY;
		r = s31w_selftest(out);
		pr_info("wpa: selftest: %u checks, %u failed, PMK derivation %u ms\n", out[0],
			out[1], out[2] / 1000);
		return r ? -EIO : 0;
	}
	if (!strcmp(cmd, "cfg")) {
		/* "cfg synth 1": cfg80211 scans report synthesised records only. */
		a = strsep(&line, " \t\n");
		if (a && !strcmp(a, "psk")) {
			/*
			 * "cfg psk <passphrase or 64 hex digits>": the key for the
			 * next connect; the rest of the line, spaces included.
			 * "cfg psk" alone forgets it. Never logged.
			 */
			size_t n = line ? strcspn(line, "\n") : 0;
			int r = s31c_set_key(line, n);

			if (line)
				memzero_explicit(line, n);
			return r;
		}
		b = strsep(&line, " \t\n");
		if (!a || !b || kstrtou32(b, 0, &val))
			return -EINVAL;
		if (!strcmp(a, "sramres"))
			return s31k_mem_set(a, val);
		return s31c_set(a, val);
	}
	if (!strcmp(cmd, "mem")) {
		/* "mem": the radio heap by kind of request; "mem reset" also clears peaks. */
		a = strsep(&line, " \t\n");
		s31k_mem_show(a && !strcmp(a, "reset"));
		return 0;
	}
	if (!strcmp(cmd, "loglevel")) {
		a = strsep(&line, " \t\n");
		if (!a || kstrtoint(a, 0, &s31k_loglevel))
			return -EINVAL;
		return 0;
	}
	if (!strcmp(cmd, "ftest")) {
		/*
		 * Does this core have F, and does it track sstatus.FS? Executes
		 * fmv.w.x ft0, zero with FS = Initial. An illegal instruction
		 * oops here means no usable F extension in S-mode.
		 */
		unsigned long before, after;

		csr_set(CSR_SSTATUS, SR_FS_INITIAL);
		before = csr_read(CSR_SSTATUS);
		asm volatile(".word 0xf0000053");
		after = csr_read(CSR_SSTATUS);
		csr_clear(CSR_SSTATUS, SR_FS);
		pr_info("ftest: fmv.w.x executed, sstatus before %08lx after %08lx (FS %lu -> %lu)\n",
			before, after, (before >> 13) & 3, (after >> 13) & 3);
		return 0;
	}
	return -EINVAL;
}

struct s31r_cmd {
	char line[96];
	struct completion done;
	int ret;
};

static long s31r_exec_fn(void *arg)
{
	struct s31r_cmd *c = arg;

	return s31r_exec(c->line);
}

/*
 * Runs as a radio task (F registers on and switched) on a 32 KiB stack. No
 * kthread_use_mm(&init_mm) any more: every page table has the identity
 * windows now.
 */
static int s31r_thread(void *arg)
{
	struct s31r_cmd *c = arg;
	long ret = 0;
	int err;

	err = s31k_run(s31r_exec_fn, c, &ret);
	c->ret = err ? err : ret;
	complete(&c->done);
	return 0;
}

DEFINE_MUTEX(s31r_lock);

static ssize_t s31r_write(struct file *f, const char __user *ubuf, size_t len, loff_t *off)
{
	struct task_struct *t;
	struct s31r_cmd *c;
	int ret, cpu = 1;

	if (len == 0 || len >= sizeof(c->line))
		return -EINVAL;
	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	if (copy_from_user(c->line, ubuf, len)) {
		kfree(c);
		return -EFAULT;
	}
	init_completion(&c->done);

	if (!strncmp(c->line, "pc", 2)) {
		/* No identity mapping needed, and must not depend on a stuck CPU. */
		s31r_pc_show();
		kfree(c);
		return len;
	}
	if (strstr(c->line, "cpu0"))
		cpu = 0;
	if (!cpu_online(cpu))
		cpu = raw_smp_processor_id();
	/*
	 * Move the writer (the shell) to the other CPU for good. If the
	 * command hangs its CPU, timers armed there never fire, including
	 * the timeout below.
	 */
	if (cpu_online(!cpu))
		set_cpus_allowed_ptr(current, cpumask_of(!cpu));

	mutex_lock(&s31r_lock);
	if (!strncmp(c->line, "phy ", 4) || !strcmp(c->line, "phy\n")) {
		/* Armed here so that it runs on the writer's CPU, not the PHY one. */
		s31r_pc_record_enable();
		s31r_wd_cpu = cpu;
		s31r_wd_left = 6;
		hrtimer_start(&s31r_wd, ms_to_ktime(500), HRTIMER_MODE_REL_PINNED);
	}
	t = kthread_create(s31r_thread, c, "s31radio");
	if (!IS_ERR(t)) {
		kthread_bind(t, cpu);
		wake_up_process(t);
	}
	if (IS_ERR(t)) {
		ret = PTR_ERR(t);
		kfree_sensitive(c);
	} else if (!wait_for_completion_timeout(&c->done, 45 * HZ)) {
		/* The thread faulted or hangs. It still owns c: leak it. */
		pr_err("command did not finish\n");
		s31r_pc_show();
		s31k_stat();
		ret = -ETIMEDOUT;
	} else {
		ret = c->ret;
		/* The line may have held a passphrase ("cfg psk"). */
		kfree_sensitive(c);
	}
	mutex_unlock(&s31r_lock);
	return ret ? ret : len;
}

/* Dump for comparison with the ESP-IDF captures. Runs in the reader's mm. */
static const struct {
	const char *name;
	u32 base, len;
} s31r_blocks[] = {
	{ "hp_sys_clkrst", 0x20587000, 0x200 },
	{ "hp_alive_sys",  0x20589000, 0x040 },
	{ "lp_aon_clkrst", 0x20701000, 0x060 },
	{ "pmu",           0x20704000, 0x220 },
	{ "modem_syscon",  0x20109c00, 0x040 },
	{ "modem_lpcon",   0x2010f000, 0x05c },
	{ "i2c_ana_mst",   0x2010f800, 0x040 },
};

static int s31r_show(struct seq_file *m, void *v)
{
	bool i2c_clk = false;
	u32 off, val;
	int b;

	for (b = 0; b < ARRAY_SIZE(s31r_blocks); b++) {
		u32 base = s31r_blocks[b].base;
		void __iomem *p;

		/* The analog I2C master is only readable with its clock on. */
		if (base == I2C_ANA_MST && !i2c_clk)
			continue;
		p = ioremap(base & PAGE_MASK, PAGE_SIZE);
		if (!p)
			continue;
		for (off = 0; off < s31r_blocks[b].len; off += 4) {
			val = readl(p + (base & ~PAGE_MASK) + off);
			if (base == MODEM_LPCON && off == 0x18)
				i2c_clk = val & BIT(2);
			seq_printf(m, "REG linux %s %08x %08x\n", s31r_blocks[b].name,
				   base + off, val);
		}
		iounmap(p);
	}
	return 0;
}

/* Calibration data of the last PHY run, MAC address bytes blanked. */
static int s31r_cal_show(struct seq_file *m, void *v)
{
	u8 line[16];
	int i, j;

	for (i = 0; i < S31R_CAL_SIZE; i += 16) {
		memcpy(line, s31r_last_cal + i, 16);
		for (j = 0; j < 16; j++)
			if (i + j >= 4 && i + j < 12)
				line[j] = 0;
		seq_printf(m, "CALOUT %04x %*ph\n", i, 16, line);
	}
	return 0;
}

static int s31r_open(struct inode *inode, struct file *file)
{
	return single_open(file, s31r_show, NULL);
}

static const struct proc_ops s31r_proc_ops = {
	.proc_open	= s31r_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
	.proc_write	= s31r_write,
};

static int __init s31r_init(void)
{
	hrtimer_setup(&s31r_wd, s31r_wd_fn, CLOCK_MONOTONIC, HRTIMER_MODE_REL_PINNED);
	s31r_bm = ioremap(BUS_MONITOR, 0x1000);
	s31r_busmon_ctrl = ioremap(HP_SYS_CLKRST, 0x1000) + 0x48;
	if (!proc_create("s31radio", 0600, NULL, &s31r_proc_ops))
		return -ENOMEM;
	proc_create_single("s31radio_cal", 0400, NULL, s31r_cal_show);
	if (s31k_init())
		pr_err("OS layer init failed\n");
	s31r_data_snap = kmemdup(s31r_payload_data_start,
				 s31r_payload_data_end - s31r_payload_data_start, GFP_KERNEL);
	if (s31c_init())
		pr_err("cfg80211 registration failed\n");
	if (s31h_init())
		pr_err("Bluetooth HCI device setup failed\n");
	return 0;
}
late_initcall(s31r_init);
