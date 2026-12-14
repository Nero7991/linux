// SPDX-License-Identifier: GPL-2.0
/*
 * ESP32-S31: commands to the SPI flash through OpenSBI, stage 0 (read only).
 *
 * The flash is read through the cache all the time (the root filesystem is a
 * cramfs in the mapped window). Commands to the flash chip go through a second
 * controller on the same pins and must not overlap a cache read, so they run in
 * OpenSBI, from internal SRAM, with the caches suspended. This file does the
 * part that needs the kernel: it holds the other hart inside OpenSBI for the
 * length of one operation, keeps interrupts off on this hart meanwhile, and
 * measures both.
 *
 * Stage 0 has two operations, and neither changes the flash: "info" reads the
 * JEDEC ID and the three status registers, "read" reads up to 64 bytes inside
 * the storage window and compares them with what the cache shows at the same
 * place. The point is to prove the machinery (cross call into a held hart,
 * stall, cache suspend and resume under a running system) before an erase or
 * program command exists anywhere. /proc/s31flash runs them and shows the
 * counters.
 *
 * If OpenSBI has no flash functions (an older boot chain) the driver says so
 * once and does nothing.
 */

#define pr_fmt(fmt) "s31flash: " fmt

#include <linux/cpu.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/sched/signal.h>
#include <linux/seq_file.h>
#include <linux/smp.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <asm/sbi.h>

/* Function ids of the vendor extension; OpenSBI's flash.h has the same. */
#define S31_SBI_FLASH_CAPS		0x10
#define S31_SBI_FLASH_PREPARE		0x11
#define S31_SBI_FLASH_PARK		0x12
#define S31_SBI_FLASH_PARK_STATUS	0x13
#define S31_SBI_FLASH_RELEASE		0x14
#define S31_SBI_FLASH_INFO		0x15
#define S31_SBI_FLASH_READ		0x16
#define S31_SBI_FLASH_RESULT		0x17

#define S31_FLASH_CAP_INFO		BIT(0)
#define S31_FLASH_CAP_READ		BIT(1)
#define S31_FLASH_CAP_WRITE		BIT(2)

#define S31_FLASH_CHUNK			64

/* Result words of an operation. */
#define RES_SEQ			0
#define RES_FUNC		1
#define RES_STEP		2
#define RES_FLAGS		3
#define RES_JEDEC		4
#define RES_SR1			5
#define RES_SR2			6
#define RES_SR3			7
#define RES_SPI1		8	/* 12 words */
#define RES_SPI0_BEFORE		20	/* 6 words */
#define RES_SPI0_AFTER		26
#define RES_MHCR		32
#define RES_STALL_REG		33
#define RES_STALLED_ST		34
#define RES_AUTOLOAD		35	/* 3 words */
#define RES_CYC			38	/* 7 words, see s31flash_cyc_name */
#define RES_CYC_COUNT		7
#define RES_SPI1_DIFF		45
#define RES_DATA_LEN		46
#define RES_DATA		48	/* 16 words */
#define RES_WORDS		64

#define FLAG_PEER_STALLED	BIT(0)
#define FLAG_PEER_STOPPED	BIT(1)
#define FLAG_SUS_AUTO		BIT(2)
#define FLAG_SPI0_DIFF		BIT(3)
#define FLAG_SPI1_DIFF		BIT(4)
#define FLAG_NO_CYCLES		BIT(5)
#define FLAG_BAD		(FLAG_SPI0_DIFF | FLAG_SPI1_DIFF)

/* The SPL maps flash 0x100000 and up at 0x40000000. */
#define S31_FLASH_MAP_BASE	0x40000000UL
#define S31_FLASH_MAP_OFFSET	0x00100000UL

#define S31_FLASH_ID_EXPECTED	0x1940c8	/* c8 40 19, first byte lowest */
#define S31_FLASH_PARK_TIMEOUT	(200 * NSEC_PER_MSEC)

static const char * const s31flash_cyc_name[RES_CYC_COUNT] = {
	"stall", "writeback", "suspend", "commands", "resume", "caches off",
	"whole call",
};

static DEFINE_MUTEX(s31flash_lock);

static struct {
	bool present;
	u32 caps, win_base, win_size;

	/* Counters since boot (or "reset"). */
	unsigned long calls, ok, failed, changed, held_calls, single_calls;
	u32 first[4];			/* ID and status registers of the first call */
	bool have_first;
	u32 cyc_max[RES_CYC_COUNT];
	u64 park_last, park_max;	/* request until the other hart is held */
	u64 irqoff_last, irqoff_max;	/* interrupts off on the calling hart */
	u64 held_last, held_max;	/* the other hart inside OpenSBI */
	long last_error;
	int last_errno;

	/* Last operation. */
	u32 res[RES_WORDS];
	bool have_res;
	u32 read_off, read_len;
	int read_cmp;			/* 1 equal to the mapped window, 0 differs, -1 not compared */
	u8 read_map[S31_FLASH_CHUNK];
} s31f;

/* Written by the held hart when it comes back, read after the release. */
static u64 s31flash_held_ns;

static unsigned long s31flash_extid(void)
{
	static unsigned long extid;

	if (unlikely(!extid))
		extid = SBI_EXT_VENDOR_START +
			(sbi_get_mvendorid() &
			 (SBI_EXT_VENDOR_END - SBI_EXT_VENDOR_START));
	return extid;
}

static struct sbiret s31flash_sbi(unsigned long func, unsigned long a0,
				  unsigned long a1)
{
	return sbi_ecall(s31flash_extid(), func, a0, a1, 0, 0, 0, 0);
}

/* Runs on the other hart, in its cross-call interrupt. Returns when released. */
static void s31flash_park_fn(void *unused)
{
	u64 t = local_clock();

	s31flash_sbi(S31_SBI_FLASH_PARK, 0, 0);
	WRITE_ONCE(s31flash_held_ns, local_clock() - t);
}

/*
 * One operation. Returns 0, or a negative errno with the SBI error in
 * s31f.last_error. The result words are in s31f.res afterwards.
 */
static int s31flash_op(unsigned long func, u32 a0, u32 a1)
{
	struct sbiret ret, rel;
	unsigned long flags;
	bool held = false, queued = false;
	u64 t0, t1;
	int cpu, peer, err = 0, i;

	lockdep_assert_held(&s31flash_lock);

	cpus_read_lock();
	cpu = get_cpu();
	peer = cpu ^ 1;
	s31f.calls++;
	s31f.last_error = 0;

	if (peer < nr_cpu_ids && cpu_online(peer)) {
		ret = s31flash_sbi(S31_SBI_FLASH_PREPARE, peer, 0);
		if (ret.error) {
			s31f.last_error = ret.error;
			err = -EBUSY;
			goto out;
		}
		held = true;
		t0 = local_clock();
		if (smp_call_function_single(peer, s31flash_park_fn, NULL, false)) {
			err = -ENXIO;
			goto release;
		}
		queued = true;
		/*
		 * Interrupts stay on while waiting: the other hart may be
		 * waiting for this one to answer a cross call of its own
		 * before it takes ours.
		 */
		for (;;) {
			ret = s31flash_sbi(S31_SBI_FLASH_PARK_STATUS, peer, 0);
			if (ret.error) {
				s31f.last_error = ret.error;
				err = -EIO;
				goto release;
			}
			if (ret.value & 1)
				break;
			if (local_clock() - t0 > S31_FLASH_PARK_TIMEOUT) {
				err = -ETIMEDOUT;
				goto release;
			}
			cpu_relax();
		}
		s31f.park_last = local_clock() - t0;
		if (s31f.park_last > s31f.park_max)
			s31f.park_max = s31f.park_last;
	}

	local_irq_save(flags);
	t0 = local_clock();
	ret = s31flash_sbi(func, a0, a1);
	if (held) {
		rel = s31flash_sbi(S31_SBI_FLASH_RELEASE, peer, 1);
		held = false;
		if (rel.error && !ret.error)
			ret = rel;
	}
	t1 = local_clock();
	local_irq_restore(flags);

	s31f.irqoff_last = t1 - t0;
	if (s31f.irqoff_last > s31f.irqoff_max)
		s31f.irqoff_max = s31f.irqoff_last;
	if (queued) {
		s31f.held_calls++;
		s31f.held_last = READ_ONCE(s31flash_held_ns);
		if (s31f.held_last > s31f.held_max)
			s31f.held_max = s31f.held_last;
	} else {
		s31f.single_calls++;
	}
	if (ret.error) {
		s31f.last_error = ret.error;
		err = ret.error == SBI_ERR_INVALID_PARAM ? -EINVAL :
		      ret.error == SBI_ERR_DENIED ? -EPERM : -EIO;
	}

release:
	if (held)
		s31flash_sbi(S31_SBI_FLASH_RELEASE, peer, queued);
out:
	/* A refused request leaves the previous result in OpenSBI. */
	if (!err || err == -EIO) {
		for (i = 0; i < RES_WORDS; i++)
			s31f.res[i] = s31flash_sbi(S31_SBI_FLASH_RESULT, i, 0).value;
		s31f.have_res = true;
		for (i = 0; i < RES_CYC_COUNT; i++)
			if (s31f.res[RES_CYC + i] > s31f.cyc_max[i])
				s31f.cyc_max[i] = s31f.res[RES_CYC + i];
		if (!err && (s31f.res[RES_FLAGS] & FLAG_BAD))
			err = -EUCLEAN;
	}
	put_cpu();
	cpus_read_unlock();

	s31f.last_errno = err;
	if (err)
		s31f.failed++;
	else
		s31f.ok++;
	return err;
}

static int s31flash_info(unsigned int count)
{
	unsigned int n;
	int err = 0;

	for (n = 0; n < count; n++) {
		err = s31flash_op(S31_SBI_FLASH_INFO, 0, 0);
		if (err)
			break;
		if (!s31f.have_first) {
			memcpy(s31f.first, &s31f.res[RES_JEDEC], sizeof(s31f.first));
			s31f.have_first = true;
		} else if (memcmp(s31f.first, &s31f.res[RES_JEDEC], sizeof(s31f.first))) {
			s31f.changed++;
		}
		if (signal_pending(current)) {
			err = -EINTR;
			break;
		}
		cond_resched();
	}
	return err;
}

/*
 * Read through OpenSBI and compare with the mapped window. The offset is
 * passed on unchecked on purpose: refusing a request outside the storage
 * window is OpenSBI's job, and this is how that is tested.
 */
static int s31flash_read(u32 off, u32 len)
{
	void __iomem *map;
	int err;

	s31f.read_off = off;
	s31f.read_len = len;
	s31f.read_cmp = -1;
	err = s31flash_op(S31_SBI_FLASH_READ, off, len);
	if (err)
		return err;
	if (len > S31_FLASH_CHUNK || off < S31_FLASH_MAP_OFFSET)
		return 0;

	map = ioremap(S31_FLASH_MAP_BASE + off - S31_FLASH_MAP_OFFSET, len);
	if (!map)
		return -ENOMEM;
	memcpy_fromio(s31f.read_map, map, len);
	iounmap(map);
	s31f.read_cmp = !memcmp(s31f.read_map, &s31f.res[RES_DATA], len);
	return s31f.read_cmp ? 0 : -EBADMSG;
}

static void s31flash_show_regs(struct seq_file *m, const char *name,
			       const u32 *v, int n)
{
	int i;

	seq_printf(m, "%s", name);
	for (i = 0; i < n; i++)
		seq_printf(m, " %08x", v[i]);
	seq_putc(m, '\n');
}

static int s31flash_show(struct seq_file *m, void *v)
{
	const u32 *r = s31f.res;
	int i;

	mutex_lock(&s31flash_lock);
	if (!s31f.present) {
		seq_puts(m, "OpenSBI has no flash functions: nothing can be done\n");
		goto out;
	}
	seq_printf(m, "OpenSBI: caps %08x (%s%s%s), storage window flash %08x length %08x\n",
		   s31f.caps, s31f.caps & S31_FLASH_CAP_INFO ? "info" : "",
		   s31f.caps & S31_FLASH_CAP_READ ? " read" : "",
		   s31f.caps & S31_FLASH_CAP_WRITE ? " write" : "",
		   s31f.win_base, s31f.win_size);
	seq_printf(m, "calls %lu, ok %lu, failed %lu (last errno %d, SBI error %ld), other hart held %lu, offline %lu\n",
		   s31f.calls, s31f.ok, s31f.failed, s31f.last_errno,
		   s31f.last_error, s31f.held_calls, s31f.single_calls);
	if (s31f.have_first)
		seq_printf(m, "first info: id %06x sr1 %02x sr2 %02x sr3 %02x; later calls that differ: %lu\n",
			   s31f.first[0], s31f.first[1], s31f.first[2],
			   s31f.first[3], s31f.changed);
	seq_printf(m, "ns: other hart held after %llu (max %llu), interrupts off %llu (max %llu), other hart inside OpenSBI %llu (max %llu)\n",
		   s31f.park_last, s31f.park_max, s31f.irqoff_last,
		   s31f.irqoff_max, s31f.held_last, s31f.held_max);
	if (!s31f.have_res)
		goto out;

	seq_printf(m, "last: seq %u func %02x step %u flags %02x (%s%s%s%s%s%s)\n",
		   r[RES_SEQ], r[RES_FUNC], r[RES_STEP], r[RES_FLAGS],
		   r[RES_FLAGS] & FLAG_PEER_STALLED ? "peer stalled" : "",
		   r[RES_FLAGS] & FLAG_PEER_STOPPED ? "peer offline" : "",
		   r[RES_FLAGS] & FLAG_SUS_AUTO ? ", auto suspend was on" : "",
		   r[RES_FLAGS] & FLAG_SPI0_DIFF ? ", CACHE CONTROLLER CHANGED" : "",
		   r[RES_FLAGS] & FLAG_SPI1_DIFF ? ", SPIMEM1 NOT RESTORED" : "",
		   r[RES_FLAGS] & FLAG_NO_CYCLES ? ", no cycle counter" : "");
	if (r[RES_FUNC] == S31_SBI_FLASH_INFO)
		seq_printf(m, "id %06x (%s) sr1 %02x sr2 %02x sr3 %02x\n",
			   r[RES_JEDEC],
			   r[RES_JEDEC] == S31_FLASH_ID_EXPECTED ? "c8 40 19 as expected" : "UNEXPECTED",
			   r[RES_SR1], r[RES_SR2], r[RES_SR3]);
	s31flash_show_regs(m, "spimem1 as found (cmd ctrl clock user user1 user2 misc cache_fctrl waiti sus_ctrl sus_cmd sus_status):\n ",
			   &r[RES_SPI1], 12);
	s31flash_show_regs(m, "spimem0 before (ctrl user user1 user2 rd_status cache_fctrl):",
			   &r[RES_SPI0_BEFORE], 6);
	s31flash_show_regs(m, "spimem0 after                                               :",
			   &r[RES_SPI0_AFTER], 6);
	seq_printf(m, "mhcr %08x stall reg %08x stalled %08x autoload %x %x %x spimem1 restore diff %x\n",
		   r[RES_MHCR], r[RES_STALL_REG], r[RES_STALLED_ST],
		   r[RES_AUTOLOAD], r[RES_AUTOLOAD + 1], r[RES_AUTOLOAD + 2],
		   r[RES_SPI1_DIFF]);
	seq_puts(m, "cycles, last (max):");
	for (i = 0; i < RES_CYC_COUNT; i++)
		seq_printf(m, " %s %u (%u)%s", s31flash_cyc_name[i],
			   r[RES_CYC + i], s31f.cyc_max[i],
			   i < RES_CYC_COUNT - 1 ? "," : "\n");
	if (r[RES_FUNC] == S31_SBI_FLASH_READ) {
		seq_printf(m, "read flash %08x length %u: %s\n", s31f.read_off,
			   s31f.read_len,
			   s31f.read_cmp < 0 ? "not compared" :
			   s31f.read_cmp ? "equal to the mapped window" :
			   "DIFFERS from the mapped window");
		seq_printf(m, " command %*phN\n", (int)min_t(u32, r[RES_DATA_LEN], S31_FLASH_CHUNK),
			   &r[RES_DATA]);
		if (s31f.read_cmp >= 0)
			seq_printf(m, " window  %*phN\n", (int)s31f.read_len,
				   s31f.read_map);
	}
out:
	mutex_unlock(&s31flash_lock);
	return 0;
}

static int s31flash_open(struct inode *inode, struct file *file)
{
	return single_open(file, s31flash_show, NULL);
}

/*
 * Commands:
 *   info [count]            read the ID and the status registers, count times
 *   read <offset> [length]  read up to 64 bytes at a flash offset (hex)
 *   reset                   clear the counters
 */
static ssize_t s31flash_write(struct file *file, const char __user *ubuf,
			      size_t len, loff_t *pos)
{
	char buf[64];
	unsigned int a = 0, b = 0;
	int n, err;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;

	if (mutex_lock_interruptible(&s31flash_lock))
		return -EINTR;
	if (!s31f.present) {
		err = -ENODEV;
	} else if (!strncmp(buf, "info", 4)) {
		n = sscanf(buf + 4, "%u", &a);
		err = s31flash_info(n == 1 ? a : 1);
	} else if (!strncmp(buf, "read", 4)) {
		n = sscanf(buf + 4, "%x %u", &a, &b);
		err = n < 1 ? -EINVAL : s31flash_read(a, n == 2 ? b : 16);
	} else if (!strncmp(buf, "reset", 5)) {
		s31f.calls = s31f.ok = s31f.failed = s31f.changed = 0;
		s31f.held_calls = s31f.single_calls = 0;
		s31f.have_first = false;
		memset(s31f.cyc_max, 0, sizeof(s31f.cyc_max));
		s31f.park_max = s31f.irqoff_max = s31f.held_max = 0;
		err = 0;
	} else {
		err = -EINVAL;
	}
	mutex_unlock(&s31flash_lock);

	return err ? err : len;
}

static const struct proc_ops s31flash_proc_ops = {
	.proc_open	= s31flash_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
	.proc_write	= s31flash_write,
};

/*
 * For a system without a usable console (the emulator): a device tree can ask
 * for a number of info calls at boot, followed by reads at both ends of the
 * storage window and by requests that OpenSBI must refuse. No board tree has
 * the property.
 */
static void __init s31flash_selftest(u32 count)
{
	static const struct { u32 off, len; } bad[] __initconst = {
		{ 0x00100000, 16 },	/* the boot chain */
		{ 0x00c00000, 16 },	/* the 24-bit alias of the window */
		{ 0x01bfffff, 2 },	/* one byte below the window */
		{ 0x01fffff0, 64 },	/* runs past the end of the flash */
		{ 0x01c00000, 65 },	/* more than one chunk */
		{ 0x01c00000, 0 },
		{ 0xfffffff0, 32 },
	};
	u32 end = s31f.win_base + s31f.win_size;
	int err, i, refused = 0;

	mutex_lock(&s31flash_lock);
	err = s31flash_info(count);
	pr_info("selftest: %u info calls asked, ok %lu, failed %lu (errno %d, SBI error %ld), differing %lu\n",
		count, s31f.ok, s31f.failed, err, s31f.last_error, s31f.changed);
	if (s31f.have_res)
		pr_info("selftest: id %06x sr %02x %02x %02x flags %02x step %u, cycles: stall %u writeback %u suspend %u commands %u resume %u caches off %u call %u, ns: held after %llu, irqs off max %llu\n",
			s31f.res[RES_JEDEC], s31f.res[RES_SR1],
			s31f.res[RES_SR2], s31f.res[RES_SR3],
			s31f.res[RES_FLAGS], s31f.res[RES_STEP],
			s31f.res[RES_CYC], s31f.res[RES_CYC + 1],
			s31f.res[RES_CYC + 2], s31f.res[RES_CYC + 3],
			s31f.res[RES_CYC + 4], s31f.res[RES_CYC + 5],
			s31f.res[RES_CYC + 6], s31f.park_max, s31f.irqoff_max);
	if (s31f.caps & S31_FLASH_CAP_READ) {
		err = s31flash_read(s31f.win_base, S31_FLASH_CHUNK);
		pr_info("selftest: read %08x: errno %d, compare %d, first word %08x\n",
			s31f.win_base, err, s31f.read_cmp, s31f.res[RES_DATA]);
		err = s31flash_read(end - S31_FLASH_CHUNK, S31_FLASH_CHUNK);
		pr_info("selftest: read %08x: errno %d, compare %d, last word %08x\n",
			end - S31_FLASH_CHUNK, err, s31f.read_cmp,
			s31f.res[RES_DATA + 15]);
		for (i = 0; i < ARRAY_SIZE(bad); i++) {
			err = s31flash_op(S31_SBI_FLASH_READ, bad[i].off, bad[i].len);
			if (err == -EINVAL && s31f.last_error == SBI_ERR_INVALID_PARAM)
				refused++;
			else
				pr_err("selftest: read %08x length %u NOT refused (errno %d, SBI error %ld)\n",
				       bad[i].off, bad[i].len, err, s31f.last_error);
		}
		pr_info("selftest: %d of %zu requests outside the window refused\n",
			refused, ARRAY_SIZE(bad));
	}
	mutex_unlock(&s31flash_lock);
}

static int __init s31flash_init(void)
{
	struct sbiret ret;
	u32 selftest = 0;

	ret = s31flash_sbi(S31_SBI_FLASH_CAPS, 0, 0);
	if (ret.error || !(ret.value & S31_FLASH_CAP_INFO)) {
		pr_info("OpenSBI has no flash functions (error %ld), flash commands not available\n",
			ret.error);
	} else {
		s31f.caps = ret.value;
		s31f.win_base = s31flash_sbi(S31_SBI_FLASH_CAPS, 1, 0).value;
		s31f.win_size = s31flash_sbi(S31_SBI_FLASH_CAPS, 2, 0).value;
		s31f.present = true;
		pr_info("OpenSBI flash functions %08x, storage window flash %08x length %08x\n",
			s31f.caps, s31f.win_base, s31f.win_size);
	}
	if (!proc_create("s31flash", 0600, NULL, &s31flash_proc_ops))
		return -ENOMEM;

	if (s31f.present && of_chosen &&
	    !of_property_read_u32(of_chosen, "esp,s31flash-selftest", &selftest) &&
	    selftest)
		s31flash_selftest(selftest);
	return 0;
}
late_initcall(s31flash_init);
