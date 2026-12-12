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
 *   echo "clk [nopmu]" > ...    modem clock setup ESP-IDF does before PHY init
 *   echo "ver"         > ...    print the PHY library version string
 *   echo "phy [MODE] [kstack|kmstack] [kmcal]" > ...
 *                               run register_chipv7_phy (MODE 2 = full cal)
 *
 * Each command runs in its own kernel thread that adopts init_mm, where
 * arch/riscv/mm/init.c placed identity mappings for the peripheral, internal
 * SRAM and mask ROM ranges the payload and the ROM address directly.
 * Results go to the kernel log.
 */
#define pr_fmt(fmt) "s31radio: " fmt

#include <linux/completion.h>
#include <linux/crc32.h>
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
#include <asm/irq_regs.h>
#include <asm/ptrace.h>

/* Register blocks, physical == virtual inside a command thread. */
#define HP_SYS_CLKRST		0x20587000
#define HP_MODEM_CONF		(HP_SYS_CLKRST + 0x1e0)
#define PMU			0x20704000
#define PMU_HP_ACTIVE_ICG_MODEM	(PMU + 0x014)
#define PMU_IMM_MODEM_ICG	(PMU + 0x104)
#define PMU_CLK_STATE0		(PMU + 0x1c8)
#define MODEM_SYSCON		0x20109c00
#define MODEM_LPCON		0x2010f000
#define I2C_ANA_MST		0x2010f800
#define ROM_BASE		0x2f800000

/*
 * Internal SRAM that nothing else uses today: OpenSBI ends at 0x2f024000,
 * the DMA pool covers 0x2f030000..0x2f070000, the ROM keeps its stack at
 * 0x2f07afb0..0x2f07cfb0 and its data above 0x2f07fc3c.
 */
#define S31R_SRAM_CAL		0x2f070000
#define S31R_SRAM_STACK_LO	0x2f072000
#define S31R_SRAM_STACK_HI	0x2f07a000

#define S31R_CAL_SIZE		1904	/* sizeof(esp_phy_calibration_data_t) */
#define S31R_KM_STACK_SIZE	(32 * 1024)

/* Entry points of the payload object (ILP32F code, integer arguments only). */
int register_chipv7_phy(const void *init_data, void *cal_data, int mode);
char *get_phy_version_str(void);

long s31r_call_on_stack(void *fn, long a0, long a1, long a2, void *stack_top);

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

static inline u32 rd(u32 addr)
{
	return readl((void __iomem *)(unsigned long)addr);
}

static inline void wr(u32 addr, u32 val)
{
	writel(val, (void __iomem *)(unsigned long)addr);
}

/* ---- glue the payload imports ---- */

int s31r_phy_printf(const char *fmt, ...)
{
	char buf[200];
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = vscnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r'))
		buf[--n] = 0;
	pr_info("phy: %s\n", buf);
	return n;
}

int s31r_sprintf(char *out, const char *fmt, ...)
{
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = vsprintf(out, fmt, ap);
	va_end(ap);
	return n;
}

/* soc_xtal_freq_t: the value is the frequency in MHz. */
int s31r_xtal_freq_get(void)
{
	return 40;
}

/* ---- watchdog: where is the CPU if the call does not come back ---- */

static struct hrtimer s31r_wd;
static struct task_struct *s31r_wd_task;
static int s31r_wd_left;

static enum hrtimer_restart s31r_wd_fn(struct hrtimer *t)
{
	struct pt_regs *regs = get_irq_regs();

	if (s31r_wd_left <= 0)
		return HRTIMER_NORESTART;
	s31r_wd_left--;
	if (regs && current == s31r_wd_task)
		pr_info("wd: still in call, epc=%08lx ra=%08lx sp=%08lx status=%08lx\n",
			regs->epc, regs->ra, regs->sp, regs->status);
	else
		pr_info("wd: cpu%d runs %s\n", smp_processor_id(), current->comm);
	hrtimer_forward_now(t, ms_to_ktime(500));
	return HRTIMER_RESTART;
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
static void s31r_modem_clk(bool pmu)
{
	u32 v;

	if (pmu) {
		/* PMU_HP_ACTIVE_DIG_ICG_MODEM_CODE = 2 (active), then latch it. */
		v = rd(PMU_HP_ACTIVE_ICG_MODEM);
		wr(PMU_HP_ACTIVE_ICG_MODEM, (v & 0x3fffffff) | 0x80000000);
		wr(PMU_IMM_MODEM_ICG, BIT(31));
	}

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

	/* Analog I2C master clock. */
	wr(MODEM_LPCON + 0x18, rd(MODEM_LPCON + 0x18) | BIT(2));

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
	enum { ST_SRAM, ST_THREAD, ST_KMALLOC } st = ST_SRAM;
	bool kmcal = false;
	void *km_stack = NULL, *km_cal = NULL, *cal, *stack_top = NULL;
	int mode = 2, ret;
	unsigned long status;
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
		else if (kstrtoint(tok, 0, &mode))
			return -EINVAL;
	}

	if (kmcal) {
		km_cal = kzalloc(S31R_CAL_SIZE, GFP_KERNEL);
		if (!km_cal)
			return -ENOMEM;
		cal = km_cal;
	} else {
		cal = (void *)S31R_SRAM_CAL;
		memset(cal, 0, S31R_CAL_SIZE);
	}
	if (st == ST_KMALLOC) {
		km_stack = kmalloc(S31R_KM_STACK_SIZE, GFP_KERNEL);
		if (!km_stack) {
			kfree(km_cal);
			return -ENOMEM;
		}
		stack_top = km_stack + S31R_KM_STACK_SIZE;
	} else if (st == ST_SRAM) {
		stack_top = (void *)S31R_SRAM_STACK_HI;
	}

	pr_info("phy: rom words %08x %08x, version %s\n", rd(ROM_BASE + 0x10),
		rd(ROM_BASE + 0x14), get_phy_version_str());
	pr_info("phy: calling register_chipv7_phy(init=%p cal=%p mode=%d) stack=%s cpu%d\n",
		s31r_phy_init_data, cal, mode,
		st == ST_SRAM ? "sram" : st == ST_THREAD ? "thread" : "kmalloc",
		raw_smp_processor_id());

	s31r_wd_task = current;
	s31r_wd_left = 6;
	hrtimer_start(&s31r_wd, ms_to_ktime(500), HRTIMER_MODE_REL_PINNED);

	/* ROM code may use F registers; nothing else in this kernel does. */
	csr_set(CSR_SSTATUS, SR_FS_INITIAL);
	status = csr_read(CSR_SSTATUS);
	t0 = ktime_get();
	if (stack_top)
		ret = s31r_call_on_stack(register_chipv7_phy, (long)s31r_phy_init_data,
					 (long)cal, mode, stack_top);
	else
		ret = register_chipv7_phy(s31r_phy_init_data, cal, mode);
	t1 = ktime_get();
	csr_clear(CSR_SSTATUS, SR_FS);

	s31r_wd_left = 0;
	hrtimer_cancel(&s31r_wd);

	/* Bytes 4..11 of the calibration data hold the MAC address: not logged. */
	pr_info("phy: register_chipv7_phy returned %d after %lld us (sstatus in call %08lx)\n",
		ret, ktime_us_delta(t1, t0), status);
	pr_info("phy: cal[0..3]=%*ph cal[12..27]=%*ph crc32(cal[12..])=%08x\n",
		4, cal, 16, cal + 12, crc32_le(~0, cal + 12, S31R_CAL_SIZE - 12));
	pr_info("phy: after: ana_pll_ctrl0=%08x rf_pwc=%08x wifi_bb_cfg=%08x i2c_ana_mst[0]=%08x\n",
		rd(HP_SYS_CLKRST + 0x174), rd(PMU + 0x184), rd(MODEM_SYSCON + 0x18),
		rd(I2C_ANA_MST));

	kfree(km_stack);
	kfree(km_cal);
	return 0;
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
		s31r_modem_clk(!(line && strstr(line, "nopmu")));
		return 0;
	}
	if (!strcmp(cmd, "ver")) {
		pr_info("phy_version %s\n", get_phy_version_str());
		return 0;
	}
	if (!strcmp(cmd, "phy"))
		return s31r_phy(line);
	return -EINVAL;
}

struct s31r_cmd {
	char line[96];
	struct completion done;
	int ret;
};

static int s31r_thread(void *arg)
{
	struct s31r_cmd *c = arg;

	kthread_use_mm(&init_mm);
	c->ret = s31r_exec(c->line);
	kthread_unuse_mm(&init_mm);
	complete(&c->done);
	return 0;
}

static DEFINE_MUTEX(s31r_lock);

static ssize_t s31r_write(struct file *f, const char __user *ubuf, size_t len, loff_t *off)
{
	struct task_struct *t;
	struct s31r_cmd *c;
	int ret;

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

	mutex_lock(&s31r_lock);
	t = kthread_run(s31r_thread, c, "s31radio");
	if (IS_ERR(t)) {
		ret = PTR_ERR(t);
		kfree(c);
	} else if (!wait_for_completion_timeout(&c->done, 15 * HZ)) {
		/* The thread faulted or hangs. It still owns c: leak it. */
		pr_err("command did not finish\n");
		ret = -ETIMEDOUT;
	} else {
		ret = c->ret;
		kfree(c);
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
	if (!proc_create("s31radio", 0600, NULL, &s31r_proc_ops))
		return -ENOMEM;
	return 0;
}
late_initcall(s31r_init);
