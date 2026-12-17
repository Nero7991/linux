// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-S31 cpuidle driver: an idle state in which the CPU clock of the hart
 * pair drops from 320 MHz (CPLL) to 40 MHz (crystal) or 80 MHz (CPLL / 4).
 *
 * The CPU clock is one mux for both harts (HP_SYS_CLKRST SOC_CLK_SEL and the
 * CPU, MEM, SYS and APB dividers), so the low clock is a state of the pair:
 *
 *   state 0 "WFI":  wfi, nothing else (what the kernel did without cpuidle).
 *   state 1 "WFI-LOWCLK": wfi; the last hart to enter it while the other hart
 *          is in it as well switches the clock down, the first hart to wake
 *          switches it back up before it returns. Disabled by default
 *          (CPUIDLE_FLAG_OFF): enable it per CPU in
 *          /sys/devices/system/cpu/cpuN/cpuidle/state1/disable, or for both
 *          with "on" in /proc/s31idle.
 *
 * This is ESP-IDF's scheme for dual-core frequency scaling (the last core to
 * release its "rtos" PM lock in the idle hook switches down, the first ISR
 * switches up; components/esp_pm/pm_impl.c) and its register sequence
 * (rtc_clk_cpu_freq_to_xtal() and rtc_clk_cpu_freq_to_cpll_mhz() in
 * components/esp_hw_support/port/esp32s31/rtc_clk.c): dividers first, then the
 * source, then SOC_CLK_UPDATE, which latches all of them and clears itself.
 *
 * Nothing else runs while the clock is low: the switching hart is between its
 * switch and wfi, the other is in wfi. So the ROM's ticks-per-microsecond
 * constant that the radio libraries' delay loops use stays at 320 and no
 * interrupt handler ever runs at the low clock. Peripheral function clocks in
 * use (UART0, I2C0, systimer) come from the crystal; the USB Serial/JTAG PHY
 * from the BBPLL; the PSRAM from the MPLL (125 MHz, within ESP-IDF's rule
 * cpu * 4 >= psram for a CPU at or below 80 MHz); the flash from the BBPLL.
 *
 * /proc/s31idle: counters, the clock registers, and commands:
 *   on | off            enable or disable state 1 on every CPU
 *   target 40 | 80      the low clock (only while state 1 is disabled)
 *   inhibit 1 | 0       hold or release one inhibit (state 1 then behaves as
 *                       state 0); esp32s31_idlefreq_inhibit() is the same for
 *                       drivers
 *   selftest            stop the other hart, time a loop at the high and at the
 *                       low clock: the ratio proves that the clock changes
 *   reset               clear the counters
 */

#define pr_fmt(fmt) "s31idle: " fmt

#include <linux/context_tracking.h>
#include <linux/cpu.h>
#include <linux/cpuidle.h>
#include <linux/cpumask.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/proc_fs.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/soc/espressif/esp32s31-idle.h>
#include <linux/spinlock.h>
#include <linux/stop_machine.h>
#include <linux/uaccess.h>
#include <asm/cpuidle.h>

#define HP_SYS_CLKRST_BASE	0x20587000
#define HP_SYS_CLKRST_SIZE	0x18
#define SOC_CLK_SEL		0x00	/* [1:0] 0 XTAL, 1 CPLL, 2 RC_FAST, 3 PLL_F240M */
#define CPU_FREQ_CTRL0		0x04	/* [7:0] div-1, [10:8] num, [13:11] den */
#define MEM_FREQ_CTRL0		0x08	/* [0] div-1 */
#define SYS_FREQ_CTRL0		0x0c	/* [7:0] div-1 */
#define APB_FREQ_CTRL0		0x10	/* [7:0] div-1 */
#define ROOT_CLK_CTRL0		0x14	/* [0] SOC_CLK_UPDATE, clears itself */
#define SOC_CLK_UPDATE		BIT(0)
#define DIV_FIELD		0x3fffU	/* div, numerator, denominator */
#define NREG			5

/* Register order of a configuration; the source register is written last. */
static const u16 reg_off[NREG] = {
	CPU_FREQ_CTRL0, MEM_FREQ_CTRL0, SYS_FREQ_CTRL0, APB_FREQ_CTRL0, SOC_CLK_SEL,
};
static const char *const reg_name[NREG] = {
	"cpu_freq_ctrl0", "mem_freq_ctrl0", "sys_freq_ctrl0", "apb_freq_ctrl0", "soc_clk_sel",
};

/* Bounded wait for SOC_CLK_UPDATE; the SPL allows 10^6 reads. */
#define UPDATE_POLLS		100000

/* Governor parameters of state 1; not measured yet (see the prep record). */
#define LOW_EXIT_US		20
#define LOW_RESIDENCY_US	2000

static void __iomem *clk_base;
static u32 hi_cfg[NREG], lo_cfg[NREG];
static unsigned int low_mhz = 40;

static DEFINE_RAW_SPINLOCK(pair_lock);
static unsigned int n_in_low;	/* harts inside state 1 */
static bool clk_low;		/* the pair clock is low now */
static bool broken;		/* SOC_CLK_UPDATE did not clear: feature off */
static atomic_t inhibit_count = ATOMIC_INIT(0);

/* Counters, all under pair_lock. */
static struct {
	u64 enter[NR_CPUS];	/* state 1 entries per CPU */
	u64 last_in;		/* entries that found the other hart in state 1 */
	u64 inhibited;		/* of those, skipped because of an inhibit */
	u64 down;		/* switches down */
	u64 up;			/* switches up */
	u64 up_by[NR_CPUS];	/* which hart switched up */
	u64 low_ns;		/* time with the clock low */
	u64 down_ns_sum, up_ns_sum, down_ns_max, up_ns_max;
	u64 polls_max;		/* longest wait for SOC_CLK_UPDATE, in reads */
	u64 t_low;		/* sched_clock at the last switch down */
	u32 low_readback[NREG];	/* registers read back after the last switch down */
} st;

/* Write one configuration and latch it. Caller holds pair_lock, IRQs off. */
static bool apply_cfg(const u32 *cfg)
{
	unsigned int i, n;

	for (i = 0; i < NREG; i++)
		writel_relaxed(cfg[i], clk_base + reg_off[i]);
	writel(readl(clk_base + ROOT_CLK_CTRL0) | SOC_CLK_UPDATE, clk_base + ROOT_CLK_CTRL0);
	for (n = 0; n < UPDATE_POLLS; n++)
		if (!(readl(clk_base + ROOT_CLK_CTRL0) & SOC_CLK_UPDATE))
			break;
	if (n > st.polls_max)
		st.polls_max = n;
	return n < UPDATE_POLLS;
}

static void switch_down(void)
{
	u64 t0 = sched_clock(), t1;
	unsigned int i;

	if (!apply_cfg(lo_cfg)) {
		/* Leave the hardware as it was found and stop using the state. */
		apply_cfg(hi_cfg);
		broken = true;
		return;
	}
	t1 = sched_clock();
	for (i = 0; i < NREG; i++)
		st.low_readback[i] = readl_relaxed(clk_base + reg_off[i]);
	clk_low = true;
	st.down++;
	st.down_ns_sum += t1 - t0;
	st.down_ns_max = max(st.down_ns_max, t1 - t0);
	st.t_low = t1;
}

static void switch_up(int cpu)
{
	u64 t0 = sched_clock(), t1;

	if (!apply_cfg(hi_cfg))
		broken = true;
	t1 = sched_clock();
	clk_low = false;
	st.up++;
	st.up_by[cpu]++;
	st.up_ns_sum += t1 - t0;
	st.up_ns_max = max(st.up_ns_max, t1 - t0);
	st.low_ns += t0 - st.t_low;
}

static __cpuidle int s31_enter_wfi(struct cpuidle_device *dev,
				   struct cpuidle_driver *drv, int idx)
{
	cpu_do_idle();
	return idx;
}

/* The RCU-idle part of state 1: only wfi. */
static noinstr void s31_wfi_rcu_idle(void)
{
	ct_cpuidle_enter();
	cpu_do_idle();
	ct_cpuidle_exit();
}

static int s31_enter_lowclk(struct cpuidle_device *dev,
			    struct cpuidle_driver *drv, int idx)
{
	int cpu = dev->cpu;

	raw_spin_lock(&pair_lock);
	n_in_low++;
	st.enter[cpu]++;
	if (n_in_low == num_online_cpus() && !clk_low && !broken) {
		st.last_in++;
		if (atomic_read(&inhibit_count))
			st.inhibited++;
		else
			switch_down();
	}
	raw_spin_unlock(&pair_lock);

	s31_wfi_rcu_idle();

	raw_spin_lock(&pair_lock);
	n_in_low--;
	if (clk_low)
		switch_up(cpu);
	raw_spin_unlock(&pair_lock);
	return idx;
}

static struct cpuidle_driver s31_idle_driver = {
	.name = "esp32s31_idle",
	.owner = THIS_MODULE,
	.states = {
		{
			.enter = s31_enter_wfi,
			.exit_latency = 1,
			.target_residency = 1,
			.name = "WFI",
			.desc = "wfi",
		},
		{
			.enter = s31_enter_lowclk,
			.exit_latency = LOW_EXIT_US,
			.target_residency = LOW_RESIDENCY_US,
			.flags = CPUIDLE_FLAG_OFF | CPUIDLE_FLAG_RCU_IDLE,
			.name = "WFI-LOWCLK",
			.desc = "wfi, pair clock low",
		},
	},
	.state_count = 2,
	.safe_state_index = 0,
};

/**
 * esp32s31_idlefreq_inhibit() - keep the pair clock high while held
 * @on: true takes one inhibit, false releases one
 *
 * For drivers with deadlines shorter than the switch, e.g. the radio while its
 * library holds its PM lock. Callable from any context.
 */
void esp32s31_idlefreq_inhibit(bool on)
{
	if (on)
		atomic_inc(&inhibit_count);
	else
		WARN_ON_ONCE(atomic_dec_return(&inhibit_count) < 0);
}
EXPORT_SYMBOL_GPL(esp32s31_idlefreq_inhibit);

static void build_cfgs(unsigned int mhz)
{
	unsigned int i;

	for (i = 0; i < NREG; i++)
		lo_cfg[i] = hi_cfg[i];
	if (mhz == 80) {
		/* CPLL / 4: CPU 80, MEM 80, SYS 80, APB 40 (rtc_clk.c, case 80). */
		lo_cfg[0] = (hi_cfg[0] & ~DIV_FIELD) | 3;
		lo_cfg[1] = hi_cfg[1] & ~1U;
		lo_cfg[2] = hi_cfg[2] & ~DIV_FIELD;
		lo_cfg[3] = (hi_cfg[3] & ~DIV_FIELD) | 1;
		lo_cfg[4] = (hi_cfg[4] & ~3U) | 1;
	} else {
		/* Crystal / 1: CPU, MEM, SYS, APB all 40 (rtc_clk_cpu_freq_to_xtal). */
		lo_cfg[0] = hi_cfg[0] & ~DIV_FIELD;
		lo_cfg[1] = hi_cfg[1] & ~1U;
		lo_cfg[2] = hi_cfg[2] & ~DIV_FIELD;
		lo_cfg[3] = hi_cfg[3] & ~DIV_FIELD;
		lo_cfg[4] = hi_cfg[4] & ~3U;
	}
	low_mhz = mhz;
}

/* --- self test: the other hart parked by stop_machine --- */

static u64 timed_loop(void)
{
	u64 t0 = sched_clock();
	unsigned int i;

	for (i = 0; i < 200000; i++)
		barrier();
	return sched_clock() - t0;
}

static u64 selftest_ns[2];
static bool selftest_ok;

static int selftest_fn(void *unused)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&pair_lock, flags);
	selftest_ns[0] = timed_loop();
	selftest_ok = apply_cfg(lo_cfg);
	if (selftest_ok)
		selftest_ns[1] = timed_loop();
	if (!apply_cfg(hi_cfg))
		selftest_ok = false;
	raw_spin_unlock_irqrestore(&pair_lock, flags);
	return 0;
}

/* --- /proc/s31idle --- */

static const char *src_name(u32 sel)
{
	static const char *const n[] = { "XTAL", "CPLL", "RC_FAST", "PLL_F240M" };

	return n[sel & 3];
}

static void show_cfg(struct seq_file *m, const char *what, const u32 *cfg)
{
	/* Integer dividers only. SYS divides CPU_CLK, APB divides SYS_CLK, MEM
	 * divides CPU_CLK (rtc_clk_apb_freq_get(), clk_tree_ll.h). */
	static const unsigned int root_khz[] = { 40000, 320000, 20000, 240000 };
	unsigned int cpu = root_khz[cfg[4] & 3] / ((cfg[0] & 0xff) + 1);
	unsigned int mem = cpu / ((cfg[1] & 1) + 1);
	unsigned int sys = cpu / ((cfg[2] & 0xff) + 1);
	unsigned int apb = sys / ((cfg[3] & 0xff) + 1);
	unsigned int i;

	seq_printf(m, "%-9s", what);
	for (i = 0; i < NREG; i++)
		seq_printf(m, " %s=%08x", reg_name[i], cfg[i]);
	seq_printf(m, "  [%s, CPU %u MEM %u SYS %u APB %u kHz]\n", src_name(cfg[4]),
		   cpu, mem, sys, apb);
}

static int s31idle_show(struct seq_file *m, void *v)
{
	u32 now[NREG];
	unsigned long flags;
	unsigned int i, cpu;
	typeof(st) s;
	bool low, brk;

	raw_spin_lock_irqsave(&pair_lock, flags);
	s = st;
	low = clk_low;
	brk = broken;
	for (i = 0; i < NREG; i++)
		now[i] = readl_relaxed(clk_base + reg_off[i]);
	raw_spin_unlock_irqrestore(&pair_lock, flags);

	seq_printf(m, "target_mhz %u  broken %d  inhibit %d  clk_low_now %d\n",
		   low_mhz, brk, atomic_read(&inhibit_count), low);
	for_each_possible_cpu(cpu) {
		struct cpuidle_device *dev = per_cpu(cpuidle_devices, cpu);

		seq_printf(m, "cpu%u state1_disable %s  state1_entries %llu\n", cpu,
			   dev ? (dev->states_usage[1].disable ? "yes" : "no") : "-",
			   s.enter[cpu]);
	}
	seq_printf(m, "last_in %llu  inhibited %llu  down %llu  up %llu",
		   s.last_in, s.inhibited, s.down, s.up);
	for_each_possible_cpu(cpu)
		seq_printf(m, "  up_by_cpu%u %llu", cpu, s.up_by[cpu]);
	seq_printf(m, "\nlow_time_us %llu\n", div_u64(s.low_ns, 1000));
	/* sched_clock is the 16 MHz systimer: 62.5 ns per tick */
	seq_printf(m, "switch_down_ns avg %llu max %llu  switch_up_ns avg %llu max %llu  (systimer ticks: x16/1000)\n",
		   s.down ? div64_u64(s.down_ns_sum, s.down) : 0, s.down_ns_max,
		   s.up ? div64_u64(s.up_ns_sum, s.up) : 0, s.up_ns_max);
	seq_printf(m, "update_polls_max %llu\n", s.polls_max);
	show_cfg(m, "now", now);
	show_cfg(m, "high", hi_cfg);
	show_cfg(m, "low", lo_cfg);
	if (s.down)
		show_cfg(m, "readback", s.low_readback);
	if (selftest_ns[0])
		seq_printf(m, "selftest ok %d  loop_ns high %llu low %llu\n",
			   selftest_ok, selftest_ns[0], selftest_ns[1]);
	return 0;
}

static int s31idle_open(struct inode *inode, struct file *file)
{
	return single_open(file, s31idle_show, NULL);
}

static void set_state1(bool on)
{
	unsigned int cpu;

	cpus_read_lock();
	cpuidle_pause_and_lock();
	for_each_possible_cpu(cpu) {
		struct cpuidle_device *dev = per_cpu(cpuidle_devices, cpu);

		if (!dev)
			continue;
		if (on)
			dev->states_usage[1].disable &= ~CPUIDLE_STATE_DISABLED_BY_USER;
		else
			dev->states_usage[1].disable |= CPUIDLE_STATE_DISABLED_BY_USER;
	}
	cpuidle_resume_and_unlock();
	cpus_read_unlock();
}

static bool state1_in_use(void)
{
	unsigned int cpu;

	for_each_possible_cpu(cpu) {
		struct cpuidle_device *dev = per_cpu(cpuidle_devices, cpu);

		if (dev && !dev->states_usage[1].disable)
			return true;
	}
	return false;
}

static ssize_t s31idle_write(struct file *file, const char __user *ubuf,
			     size_t len, loff_t *ppos)
{
	char buf[32];
	unsigned int v;
	unsigned long flags;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	strim(buf);

	if (!strcmp(buf, "on")) {
		if (broken)
			return -EIO;
		set_state1(true);
	} else if (!strcmp(buf, "off")) {
		set_state1(false);
	} else if (sscanf(buf, "target %u", &v) == 1) {
		if (v != 40 && v != 80)
			return -EINVAL;
		if (state1_in_use())
			return -EBUSY;
		raw_spin_lock_irqsave(&pair_lock, flags);
		build_cfgs(v);
		raw_spin_unlock_irqrestore(&pair_lock, flags);
	} else if (sscanf(buf, "inhibit %u", &v) == 1) {
		esp32s31_idlefreq_inhibit(v);
	} else if (!strcmp(buf, "selftest")) {
		if (state1_in_use() || broken)
			return -EBUSY;
		stop_machine(selftest_fn, NULL, cpumask_of(raw_smp_processor_id()));
		pr_info("selftest ok %d, loop at high clock %llu ns, at %u MHz %llu ns\n",
			selftest_ok, selftest_ns[0], low_mhz, selftest_ns[1]);
		if (!selftest_ok)
			broken = true;
	} else if (!strcmp(buf, "reset")) {
		raw_spin_lock_irqsave(&pair_lock, flags);
		memset(&st, 0, sizeof(st));
		raw_spin_unlock_irqrestore(&pair_lock, flags);
	} else {
		return -EINVAL;
	}
	return len;
}

static const struct proc_ops s31idle_ops = {
	.proc_open = s31idle_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
	.proc_write = s31idle_write,
};

static int __init s31_idle_init(void)
{
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("esp,esp32s31"))
		return -ENODEV;

	clk_base = ioremap(HP_SYS_CLKRST_BASE, HP_SYS_CLKRST_SIZE);
	if (!clk_base)
		return -ENOMEM;

	for (i = 0; i < NREG; i++)
		hi_cfg[i] = readl(clk_base + reg_off[i]);
	/* Only the boot chain's configuration is known: CPLL, CPU divider 1. */
	if ((hi_cfg[4] & 3) != 1 || (hi_cfg[0] & DIV_FIELD) != 0) {
		pr_warn("CPU clock is not CPLL / 1 (sel %08x, cpu %08x): state 1 not offered\n",
			hi_cfg[4], hi_cfg[0]);
		s31_idle_driver.state_count = 1;
	}
	build_cfgs(low_mhz);

	ret = cpuidle_register(&s31_idle_driver, NULL);
	if (ret) {
		pr_err("cpuidle_register: %d\n", ret);
		iounmap(clk_base);
		return ret;
	}
	proc_create("s31idle", 0600, NULL, &s31idle_ops);
	pr_info("%d states, low clock %u MHz, state 1 off until enabled\n",
		s31_idle_driver.state_count, low_mhz);
	return 0;
}
device_initcall(s31_idle_init);
