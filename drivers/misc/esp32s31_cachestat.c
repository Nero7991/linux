// SPDX-License-Identifier: GPL-2.0
/* DEBUG: expose the SoC L1 cache hit/miss counters as /proc/s31cachestat (write clears). */
#include <linux/init.h>
#include <linux/io.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>

static void __iomem *cs_base;
static const struct { const char *n; u32 hit, miss; } cs_bus[] = {
	{ "ibus0 (cpu0 insn)", 0x184, 0x188 }, { "ibus1 (cpu1 insn)", 0x194, 0x198 },
	{ "dbus0 (cpu0 data)", 0x1c4, 0x1c8 }, { "dbus1 (cpu1 data)", 0x1d8, 0x1dc },
};
static int cs_show(struct seq_file *m, void *v)
{
	int i;
	for (i = 0; i < ARRAY_SIZE(cs_bus); i++)
		seq_printf(m, "%-18s hit %10u miss %10u\n", cs_bus[i].n,
			   readl(cs_base + cs_bus[i].hit), readl(cs_base + cs_bus[i].miss));
	seq_printf(m, "date %08x ctrl %08x clkgate %08x l1_icache_ctrl %08x\n",
		   readl(cs_base + 0x3fc), readl(cs_base + 0x180),
		   readl(cs_base + 0x3d4), readl(cs_base + 0x0));
	return 0;
}
static int cs_open(struct inode *i, struct file *f) { return single_open(f, cs_show, NULL); }
static ssize_t cs_write(struct file *f, const char __user *b, size_t n, loff_t *o)
{
	writel(0x00ff00ff, cs_base + 0x180);	/* clear + enable all buses */
	writel(0x000000ff, cs_base + 0x180);
	return n;
}
static const struct proc_ops cs_ops = {
	.proc_open = cs_open, .proc_read = seq_read, .proc_lseek = seq_lseek,
	.proc_release = single_release, .proc_write = cs_write,
};
static int __init cs_init(void)
{
	cs_base = ioremap(0x2c000000, 0x1000);
	if (!cs_base)
		return -ENOMEM;
	writel(1, cs_base + 0x3d4);	/* force register clock on */
	writel(0x00ff00ff, cs_base + 0x180);
	writel(0x000000ff, cs_base + 0x180);
	proc_create("s31cachestat", 0644, NULL, &cs_ops);
	return 0;
}
late_initcall(cs_init);
