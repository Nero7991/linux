// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-S31 radio bring-up, stage 2: the operating system services the radio
 * payload imports (s31k_*), on Linux primitives.
 *
 * The payload (tools/radio-payload in the board repository) holds Espressif's
 * Wi-Fi libraries, a few ESP-IDF sources and a glue layer that implements the
 * library's OS adapter tables on top of the functions in this file. All
 * arguments are integers or pointers: the payload is ILP32F code and this
 * kernel is ILP32 soft-float.
 *
 *   tasks        kernel threads, each on its own kmalloc stack (the library
 *                tasks want more than the 8 KiB kernel stack), pinned to one
 *                CPU, with the F registers switched by a preempt notifier
 *   semaphores, mutexes, queues, event groups
 *                spinlock plus wait queue; usable from interrupt handlers
 *                where FreeRTOS allows it
 *   timers       hrtimer that hands the callback to a kernel thread, as
 *                ESP-IDF's esp_timer task does
 *   malloc       gen_pool over one or two blocks of internal SRAM, kmalloc
 *                as overflow for requests that do not insist on internal
 *                memory
 *   critical sections
 *                one nesting lock with interrupts off
 *   interrupts   the library's (cpu interrupt number, matrix source) pairs
 *                become Linux interrupts through the interrupt matrix irqchip
 *
 * Ticks are 10 ms. Blocking calls made with interrupts off or from an
 * interrupt handler do not block.
 */
#define pr_fmt(fmt) "s31radio: " fmt

#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/genalloc.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <asm/irq_regs.h>
#include <asm/sbi.h>
#include <linux/sizes.h>
#include <linux/ptrace.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_address.h>
#include <asm/esp32s31_radio_map.h>
#include <linux/preempt.h>
#include <linux/random.h>
#include <linux/sched.h>
#include <linux/sched/task.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/wait.h>
#include <asm/csr.h>

#include "esp32s31-radio.h"

#define S31K_TICK_MS		10
#define S31K_BLOCK		0xffffffffU

/*
 * Internal SRAM for the payload's heap, two blocks.
 *
 * Block A, 0x2f050000..0x2f07c600, always. The DMA pool in the device tree
 * was cut to 0x2f030000..0x2f040000 to make room for it and for the radio
 * code in SRAM (S31_IRAM_BASE). Above 0x2f070000 the mask ROM (rev 0 ROM
 * ELF) keeps its download mode buffers (g_shared_buffers,
 * 0x2f068d00..0x2f07a600) and the boot stack of CPU 0
 * (0x2f07a600..0x2f07c600): both are used before the second stage boot
 * loader runs and never again until a reset. Not used: the boot stack of
 * CPU 1 (0x2f07c600..0x2f07e600), which the ROM runs on each time OpenSBI
 * starts that hart, and the ROM's data and bss (0x2f07e600..0x2f080000),
 * which ROM functions use at run time.
 *
 * Block B, from the end of OpenSBI's M-mode region up to the DMA pool, only
 * when OpenSBI says where that end is (vendor SBI function
 * S31_SBI_SRAM_FREE_BASE). An OpenSBI that does not know the call keeps
 * 0x2f000000..0x2f030000 out of S-mode's reach (PMP), and block B is not
 * used.
 */
#define S31K_SRAM_BASE		0x2f050000UL
#define S31K_SRAM_SIZE		0x0002c600UL
#define S31K_SRAM_B_END		0x2f030000UL
#define S31K_SRAM_B_MIN		0x2f010000UL	/* below this the answer is not believed */
#define S31K_SRAM_HDR		16
#define S31_SBI_SRAM_FREE_BASE	0x20

#define S31K_STACK_SIZE		(16 * 1024)
#define S31K_CMD_STACK_SIZE	(32 * 1024)
#define S31K_NR_INTR		32

/* CPU the radio threads and interrupts run on. The console shell is on 0. */
static int s31k_cpu = 1;
int s31k_loglevel = 3;

/* ------------------------------------------------------------------ tasks */

struct s31k_sem {
	raw_spinlock_t lock;
	u32 count, max;
	wait_queue_head_t wq;
};

struct s31k_task {
	struct list_head node;
	struct task_struct *tsk;
	void *fn;
	void *param;
	void *stack;
	u32 stack_size;
	struct preempt_notifier pn;
	u32 fp[33];
	struct s31k_sem *thread_sem;
	bool fp_live;
	bool exited;
	char name[16];
};

static LIST_HEAD(s31k_tasks);
static LIST_HEAD(s31k_dead_tasks);
static DEFINE_RAW_SPINLOCK(s31k_task_lock);

static void s31k_sched_in(struct preempt_notifier *pn, int cpu)
{
	struct s31k_task *t = container_of(pn, struct s31k_task, pn);

	csr_set(CSR_SSTATUS, SR_FS);
	s31r_fp_restore(t->fp);
	/* Back to Initial, so that Dirty later means the task wrote an F register. */
	csr_clear(CSR_SSTATUS, SR_FS);
	csr_set(CSR_SSTATUS, SR_FS_INITIAL);
}

static unsigned long s31k_sched_outs, s31k_sched_out_dirty;

static void s31k_sched_out(struct preempt_notifier *pn, struct task_struct *next)
{
	struct s31k_task *t = container_of(pn, struct s31k_task, pn);

	s31k_sched_outs++;
	if ((csr_read(CSR_SSTATUS) & SR_FS) == SR_FS_DIRTY)
		s31k_sched_out_dirty++;
	csr_set(CSR_SSTATUS, SR_FS_INITIAL);
	s31r_fp_save(t->fp);
	csr_clear(CSR_SSTATUS, SR_FS);
}

static struct preempt_ops s31k_preempt_ops = {
	.sched_in = s31k_sched_in,
	.sched_out = s31k_sched_out,
};

static struct s31k_task *s31k_find_task(struct task_struct *tsk)
{
	struct s31k_task *t, *found = NULL;
	unsigned long flags;

	raw_spin_lock_irqsave(&s31k_task_lock, flags);
	list_for_each_entry(t, &s31k_tasks, node)
		if (t->tsk == tsk) {
			found = t;
			break;
		}
	raw_spin_unlock_irqrestore(&s31k_task_lock, flags);
	return found;
}

/* Make the current thread a radio task: F registers on and switched. */
static void s31k_adopt(struct s31k_task *t)
{
	unsigned long flags;

	t->tsk = current;
	memset(t->fp, 0, sizeof(t->fp));
	preempt_notifier_init(&t->pn, &s31k_preempt_ops);
	preempt_disable();
	preempt_notifier_register(&t->pn);
	csr_set(CSR_SSTATUS, SR_FS);
	s31r_fp_restore(t->fp);
	csr_clear(CSR_SSTATUS, SR_FS);
	csr_set(CSR_SSTATUS, SR_FS_INITIAL);
	t->fp_live = true;
	preempt_enable();
	raw_spin_lock_irqsave(&s31k_task_lock, flags);
	list_add_tail(&t->node, &s31k_tasks);
	raw_spin_unlock_irqrestore(&s31k_task_lock, flags);
}

static void s31k_unadopt(struct s31k_task *t)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&s31k_task_lock, flags);
	list_del(&t->node);
	raw_spin_unlock_irqrestore(&s31k_task_lock, flags);
	preempt_disable();
	preempt_notifier_unregister(&t->pn);
	t->fp_live = false;
	csr_clear(CSR_SSTATUS, SR_FS);
	preempt_enable();
}

/* Free tasks that deleted themselves, once they are really off their stack. */
static void s31k_reap(void)
{
	struct s31k_task *t, *n;
	unsigned long flags;
	LIST_HEAD(free);

	raw_spin_lock_irqsave(&s31k_task_lock, flags);
	list_for_each_entry_safe(t, n, &s31k_dead_tasks, node)
		if (READ_ONCE(t->tsk->__state) == TASK_DEAD && !READ_ONCE(t->tsk->on_cpu))
			list_move(&t->node, &free);
	raw_spin_unlock_irqrestore(&s31k_task_lock, flags);
	list_for_each_entry_safe(t, n, &free, node) {
		put_task_struct(t->tsk);
		kfree(t->thread_sem);
		kfree(t->stack);
		kfree(t);
	}
}

static void __noreturn s31k_task_exit(struct s31k_task *t)
{
	unsigned long flags;

	s31k_unadopt(t);
	get_task_struct(current);
	raw_spin_lock_irqsave(&s31k_task_lock, flags);
	list_add_tail(&t->node, &s31k_dead_tasks);
	raw_spin_unlock_irqrestore(&s31k_task_lock, flags);
	kthread_exit(0);
}

static long s31k_task_body(struct s31k_task *t)
{
	((void (*)(void *))t->fn)(t->param);
	/* A FreeRTOS task function must not return. Treat it as self-delete. */
	pr_warn("task %s returned\n", t->name);
	s31k_task_exit(t);
}

static int s31k_task_main(void *arg)
{
	struct s31k_task *t = arg;

	s31k_adopt(t);
	s31r_call_on_stack(s31k_task_body, (long)t, 0, 0, t->stack + t->stack_size);
	return 0;
}

int s31k_task_create(void *fn, const char *name, u32 stack, void *param,
		     u32 prio, void **handle, u32 core)
{
	struct s31k_task *t;
	struct task_struct *tsk;

	s31k_reap();
	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (!t)
		return 0;
	t->stack_size = max_t(u32, S31K_STACK_SIZE, 2 * stack);
	t->stack = kmalloc(t->stack_size, GFP_KERNEL);
	if (!t->stack) {
		kfree(t);
		return 0;
	}
	t->fn = fn;
	t->param = param;
	strscpy(t->name, name ? name : "task", sizeof(t->name));
	tsk = kthread_create(s31k_task_main, t, "s31r/%s", t->name);
	if (IS_ERR(tsk)) {
		kfree(t->stack);
		kfree(t);
		return 0;
	}
	t->tsk = tsk;
	kthread_bind(tsk, s31k_cpu);
	/*
	 * The library's tasks run at high FreeRTOS priorities. With no kernel
	 * preemption that only orders wake-ups, which is what is wanted here.
	 */
	sched_set_fifo_low(tsk);
	if (handle)
		*handle = t;
	pr_info("task %s: stack %u (asked %u) prio %u core %d -> cpu%d\n",
		t->name, t->stack_size, stack, prio, (int)core, s31k_cpu);
	wake_up_process(tsk);
	return 1;	/* pdPASS */
}

void s31k_task_delete(void *handle)
{
	struct s31k_task *t = handle ? handle : s31k_find_task(current);

	if (!t) {
		pr_err("task delete: caller is not a radio task\n");
		return;
	}
	if (t->tsk == current) {
		pr_info("task %s deletes itself\n", t->name);
		s31k_task_exit(t);
	}
	/* Deleting another task: only seen on deinit, not supported here. */
	pr_err("task delete of %s from %s: not supported, task left alive\n",
	       t->name, current->comm);
}

void *s31k_task_current(void)
{
	return s31k_find_task(current);
}

static unsigned long s31k_timeout(u32 ticks)
{
	if (ticks == S31K_BLOCK)
		return MAX_SCHEDULE_TIMEOUT;
	return msecs_to_jiffies(ticks * S31K_TICK_MS);
}

/*
 * The waits below sleep in TASK_IDLE: a radio task that waits for work is
 * not load, and TASK_UNINTERRUPTIBLE would count each of them into the load
 * average for ever. Not TASK_INTERRUPTIBLE: the same helpers run in a
 * process that writes to /proc/s31radio, where a signal must not cut a
 * library wait short.
 */
static bool s31k_atomic(void)
{
	return in_interrupt() || irqs_disabled();
}

void s31k_task_delay(u32 ticks)
{
	if (s31k_atomic()) {
		mdelay(ticks * S31K_TICK_MS);
		return;
	}
	if (!ticks) {
		cond_resched();
		return;
	}
	schedule_timeout_idle(s31k_timeout(ticks));
}

/*
 * Run fn(arg) as a radio task on a large stack, in the calling thread. For
 * the /proc command threads that call into the payload.
 */
int s31k_run(long (*fn)(void *), void *arg, long *ret)
{
	struct s31k_task *t;
	long r;

	s31k_reap();
	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->stack_size = S31K_CMD_STACK_SIZE;
	t->stack = kmalloc(t->stack_size, GFP_KERNEL);
	if (!t->stack) {
		kfree(t);
		return -ENOMEM;
	}
	strscpy(t->name, "cmd", sizeof(t->name));
	s31k_adopt(t);
	r = s31r_call_on_stack(fn, (long)arg, 0, 0, t->stack + t->stack_size);
	s31k_unadopt(t);
	if (ret)
		*ret = r;
	kfree(t->thread_sem);
	kfree(t->stack);
	kfree(t);
	return 0;
}

/* ------------------------------------------------------------- semaphores */

void *s31k_sem_create(u32 max, u32 init)
{
	struct s31k_sem *s = kzalloc(sizeof(*s), s31k_atomic() ? GFP_ATOMIC : GFP_KERNEL);

	if (!s)
		return NULL;
	raw_spin_lock_init(&s->lock);
	init_waitqueue_head(&s->wq);
	s->max = max;
	s->count = init;
	return s;
}

void s31k_sem_delete(void *sem)
{
	kfree(sem);
}

static bool s31k_sem_try(struct s31k_sem *s)
{
	unsigned long flags;
	bool ok = false;

	raw_spin_lock_irqsave(&s->lock, flags);
	if (s->count) {
		s->count--;
		ok = true;
	}
	raw_spin_unlock_irqrestore(&s->lock, flags);
	return ok;
}

int s31k_sem_take(void *sem, u32 ticks)
{
	struct s31k_sem *s = sem;
	unsigned long to;

	if (!s)
		return 0;
	if (s31k_sem_try(s))
		return 1;
	if (!ticks || s31k_atomic())
		return 0;
	to = s31k_timeout(ticks);
	if (to == MAX_SCHEDULE_TIMEOUT) {
		wait_event_idle(s->wq, s31k_sem_try(s));
		return 1;
	}
	return wait_event_idle_timeout(s->wq, s31k_sem_try(s), to) ? 1 : 0;
}

int s31k_sem_give(void *sem)
{
	struct s31k_sem *s = sem;
	unsigned long flags;
	int ok = 0;

	if (!s)
		return 0;
	raw_spin_lock_irqsave(&s->lock, flags);
	if (s->count < s->max) {
		s->count++;
		ok = 1;
	}
	raw_spin_unlock_irqrestore(&s->lock, flags);
	if (ok)
		wake_up(&s->wq);
	return ok;
}

/* One binary semaphore per calling thread, as ESP-IDF keeps in thread-local storage. */
void *s31k_thread_sem_get(void)
{
	struct s31k_task *t = s31k_find_task(current);

	if (!t) {
		pr_err("thread semaphore asked by %s, not a radio task\n", current->comm);
		return NULL;
	}
	if (!t->thread_sem)
		t->thread_sem = s31k_sem_create(1, 0);
	return t->thread_sem;
}

/* ---------------------------------------------------- recursive mutexes */

struct s31k_mutex {
	struct mutex m;
	struct task_struct *owner;
	u32 depth;
};

void *s31k_mutex_create(void)
{
	struct s31k_mutex *m = kzalloc(sizeof(*m), s31k_atomic() ? GFP_ATOMIC : GFP_KERNEL);

	if (m)
		mutex_init(&m->m);
	return m;
}

void s31k_mutex_delete(void *mutex)
{
	kfree(mutex);
}

int s31k_mutex_lock(void *mutex)
{
	struct s31k_mutex *m = mutex;

	if (!m)
		return 0;
	if (READ_ONCE(m->owner) == current) {
		m->depth++;
		return 1;
	}
	if (s31k_atomic()) {
		if (!mutex_trylock(&m->m)) {
			pr_err_ratelimited("mutex lock would block in atomic context\n");
			return 0;
		}
	} else {
		mutex_lock(&m->m);
	}
	WRITE_ONCE(m->owner, current);
	m->depth = 1;
	return 1;
}

int s31k_mutex_unlock(void *mutex)
{
	struct s31k_mutex *m = mutex;

	if (!m || READ_ONCE(m->owner) != current)
		return 0;
	if (--m->depth == 0) {
		WRITE_ONCE(m->owner, NULL);
		mutex_unlock(&m->m);
	}
	return 1;
}

/* ----------------------------------------------------------------- queues */

struct s31k_queue {
	raw_spinlock_t lock;
	u32 len, item, head, count;
	wait_queue_head_t rd, wr;
	u8 buf[];
};

void *s31k_queue_create(u32 len, u32 item)
{
	struct s31k_queue *q;

	q = kzalloc(struct_size(q, buf, len * item), s31k_atomic() ? GFP_ATOMIC : GFP_KERNEL);
	if (!q)
		return NULL;
	raw_spin_lock_init(&q->lock);
	init_waitqueue_head(&q->rd);
	init_waitqueue_head(&q->wr);
	q->len = len;
	q->item = item;
	return q;
}

void s31k_queue_delete(void *q)
{
	kfree(q);
}

static bool s31k_queue_put(struct s31k_queue *q, const void *item, int front)
{
	unsigned long flags;
	bool ok = false;
	u32 pos;

	raw_spin_lock_irqsave(&q->lock, flags);
	if (q->count < q->len) {
		if (front) {
			q->head = (q->head + q->len - 1) % q->len;
			pos = q->head;
		} else {
			pos = (q->head + q->count) % q->len;
		}
		memcpy(q->buf + pos * q->item, item, q->item);
		q->count++;
		ok = true;
	}
	raw_spin_unlock_irqrestore(&q->lock, flags);
	return ok;
}

static bool s31k_queue_get(struct s31k_queue *q, void *item)
{
	unsigned long flags;
	bool ok = false;

	raw_spin_lock_irqsave(&q->lock, flags);
	if (q->count) {
		memcpy(item, q->buf + q->head * q->item, q->item);
		q->head = (q->head + 1) % q->len;
		q->count--;
		ok = true;
	}
	raw_spin_unlock_irqrestore(&q->lock, flags);
	return ok;
}

int s31k_queue_send(void *queue, const void *item, u32 ticks, int front)
{
	struct s31k_queue *q = queue;
	unsigned long to;
	bool ok;

	if (!q)
		return 0;
	ok = s31k_queue_put(q, item, front);
	if (!ok && ticks && !s31k_atomic()) {
		to = s31k_timeout(ticks);
		if (to == MAX_SCHEDULE_TIMEOUT) {
			wait_event_idle(q->wr, s31k_queue_put(q, item, front));
			ok = true;
		} else {
			ok = wait_event_idle_timeout(q->wr, s31k_queue_put(q, item, front), to);
		}
	}
	if (ok)
		wake_up(&q->rd);
	return ok;
}

int s31k_queue_recv(void *queue, void *item, u32 ticks)
{
	struct s31k_queue *q = queue;
	unsigned long to;
	bool ok;

	if (!q)
		return 0;
	ok = s31k_queue_get(q, item);
	if (!ok && ticks && !s31k_atomic()) {
		to = s31k_timeout(ticks);
		if (to == MAX_SCHEDULE_TIMEOUT) {
			wait_event_idle(q->rd, s31k_queue_get(q, item));
			ok = true;
		} else {
			ok = wait_event_idle_timeout(q->rd, s31k_queue_get(q, item), to);
		}
	}
	if (ok)
		wake_up(&q->wr);
	return ok;
}

u32 s31k_queue_waiting(void *queue)
{
	struct s31k_queue *q = queue;

	return q ? READ_ONCE(q->count) : 0;
}

/* ----------------------------------------------------------- event groups */

struct s31k_evg {
	raw_spinlock_t lock;
	u32 bits;
	wait_queue_head_t wq;
};

void *s31k_evg_create(void)
{
	struct s31k_evg *e = kzalloc(sizeof(*e), GFP_KERNEL);

	if (!e)
		return NULL;
	raw_spin_lock_init(&e->lock);
	init_waitqueue_head(&e->wq);
	return e;
}

void s31k_evg_delete(void *e)
{
	kfree(e);
}

u32 s31k_evg_set(void *evg, u32 bits)
{
	struct s31k_evg *e = evg;
	unsigned long flags;
	u32 v;

	raw_spin_lock_irqsave(&e->lock, flags);
	e->bits |= bits;
	v = e->bits;
	raw_spin_unlock_irqrestore(&e->lock, flags);
	wake_up_all(&e->wq);
	return v;
}

u32 s31k_evg_clear(void *evg, u32 bits)
{
	struct s31k_evg *e = evg;
	unsigned long flags;
	u32 v;

	raw_spin_lock_irqsave(&e->lock, flags);
	v = e->bits;
	e->bits &= ~bits;
	raw_spin_unlock_irqrestore(&e->lock, flags);
	return v;
}

static bool s31k_evg_check(struct s31k_evg *e, u32 bits, int clear, int all, u32 *out)
{
	unsigned long flags;
	bool ok;

	raw_spin_lock_irqsave(&e->lock, flags);
	*out = e->bits;
	ok = all ? (e->bits & bits) == bits : (e->bits & bits) != 0;
	if (ok && clear)
		e->bits &= ~bits;
	raw_spin_unlock_irqrestore(&e->lock, flags);
	return ok;
}

u32 s31k_evg_wait(void *evg, u32 bits, int clear, int all, u32 ticks)
{
	struct s31k_evg *e = evg;
	unsigned long to = s31k_timeout(ticks);
	u32 v;

	if (s31k_evg_check(e, bits, clear, all, &v) || !ticks || s31k_atomic())
		return v;
	if (to == MAX_SCHEDULE_TIMEOUT)
		wait_event_idle(e->wq, s31k_evg_check(e, bits, clear, all, &v));
	else
		wait_event_idle_timeout(e->wq, s31k_evg_check(e, bits, clear, all, &v), to);
	return v;
}

/* ----------------------------------------------------------------- timers */

struct s31k_timer {
	struct list_head node;		/* all timers */
	struct list_head fire;		/* expired, callback not yet run */
	void *key;
	void (*fn)(void *arg);
	void *arg;
	struct hrtimer hrt;
	ktime_t period;
	bool armed, pending, running, dead;
};

static LIST_HEAD(s31k_timers);
static LIST_HEAD(s31k_timer_fire);
static LIST_HEAD(s31k_timer_dead);
static DEFINE_RAW_SPINLOCK(s31k_timer_lock);
static DECLARE_WAIT_QUEUE_HEAD(s31k_timer_wq);
static unsigned long s31k_timer_fired, s31k_timer_count;

static struct s31k_timer *s31k_timer_find(void *key)
{
	struct s31k_timer *t;

	list_for_each_entry(t, &s31k_timers, node)
		if (t->key == key)
			return t;
	return NULL;
}

static enum hrtimer_restart s31k_timer_expire(struct hrtimer *h)
{
	struct s31k_timer *t = container_of(h, struct s31k_timer, hrt);
	enum hrtimer_restart ret = HRTIMER_NORESTART;
	unsigned long flags;

	raw_spin_lock_irqsave(&s31k_timer_lock, flags);
	if (t->armed && !t->dead) {
		if (!t->pending) {
			t->pending = true;
			list_add_tail(&t->fire, &s31k_timer_fire);
		}
		if (t->period) {
			hrtimer_forward_now(h, t->period);
			ret = HRTIMER_RESTART;
		} else {
			t->armed = false;
		}
	}
	raw_spin_unlock_irqrestore(&s31k_timer_lock, flags);
	wake_up(&s31k_timer_wq);
	return ret;
}

void s31k_timer_setfn(void *key, void *fn, void *arg)
{
	struct s31k_timer *t, *n = NULL;
	unsigned long flags;

	raw_spin_lock_irqsave(&s31k_timer_lock, flags);
	t = s31k_timer_find(key);
	raw_spin_unlock_irqrestore(&s31k_timer_lock, flags);
	if (!t) {
		n = kzalloc(sizeof(*n), s31k_atomic() ? GFP_ATOMIC : GFP_KERNEL);
		if (!n) {
			pr_err("timer: out of memory\n");
			return;
		}
		n->key = key;
		hrtimer_setup(&n->hrt, s31k_timer_expire, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	}
	raw_spin_lock_irqsave(&s31k_timer_lock, flags);
	if (!t) {
		t = n;
		list_add_tail(&t->node, &s31k_timers);
		s31k_timer_count++;
	}
	t->fn = fn;
	t->arg = arg;
	raw_spin_unlock_irqrestore(&s31k_timer_lock, flags);
}

void s31k_timer_disarm(void *key)
{
	struct s31k_timer *t;
	unsigned long flags;

	raw_spin_lock_irqsave(&s31k_timer_lock, flags);
	t = s31k_timer_find(key);
	if (t) {
		t->armed = false;
		if (t->pending) {
			t->pending = false;
			list_del(&t->fire);
		}
	}
	raw_spin_unlock_irqrestore(&s31k_timer_lock, flags);
	if (t)
		hrtimer_try_to_cancel(&t->hrt);
}

void s31k_timer_arm_us(void *key, u32 us, int repeat)
{
	struct s31k_timer *t;
	unsigned long flags;

	s31k_timer_disarm(key);
	raw_spin_lock_irqsave(&s31k_timer_lock, flags);
	t = s31k_timer_find(key);
	if (t) {
		t->armed = true;
		t->period = repeat ? ns_to_ktime((u64)us * 1000) : 0;
	}
	raw_spin_unlock_irqrestore(&s31k_timer_lock, flags);
	if (!t) {
		pr_err("timer armed before it was set up\n");
		return;
	}
	hrtimer_start(&t->hrt, ns_to_ktime((u64)us * 1000), HRTIMER_MODE_REL);
}

void s31k_timer_done(void *key)
{
	struct s31k_timer *t;
	unsigned long flags;

	s31k_timer_disarm(key);
	raw_spin_lock_irqsave(&s31k_timer_lock, flags);
	t = s31k_timer_find(key);
	if (t) {
		/* The timer thread frees it, after a cancel that may wait. */
		t->dead = true;
		list_move_tail(&t->node, &s31k_timer_dead);
		s31k_timer_count--;
	}
	raw_spin_unlock_irqrestore(&s31k_timer_lock, flags);
	wake_up(&s31k_timer_wq);
}

static long s31k_timer_thread(void *unused)
{
	struct s31k_timer *t;
	void (*fn)(void *arg);
	void *arg;

	for (;;) {
		wait_event_idle(s31k_timer_wq, !list_empty(&s31k_timer_fire) ||
					       !list_empty(&s31k_timer_dead));
		raw_spin_lock_irq(&s31k_timer_lock);
		t = list_first_entry_or_null(&s31k_timer_dead, struct s31k_timer, node);
		if (t && !t->running) {
			list_del(&t->node);
			raw_spin_unlock_irq(&s31k_timer_lock);
			hrtimer_cancel(&t->hrt);
			kfree(t);
			continue;
		}
		t = list_first_entry_or_null(&s31k_timer_fire, struct s31k_timer, fire);
		if (!t) {
			raw_spin_unlock_irq(&s31k_timer_lock);
			continue;
		}
		list_del(&t->fire);
		t->pending = false;
		t->running = true;
		fn = t->fn;
		arg = t->arg;
		raw_spin_unlock_irq(&s31k_timer_lock);

		s31k_timer_fired++;
		if (fn)
			fn(arg);

		raw_spin_lock_irq(&s31k_timer_lock);
		t->running = false;
		raw_spin_unlock_irq(&s31k_timer_lock);
	}
	return 0;
}

s64 s31k_time_us(void)
{
	return ktime_to_us(ktime_get());
}

/* ------------------------------------------------------ critical sections */

static DEFINE_RAW_SPINLOCK(s31k_crit_lock);
static int s31k_crit_owner = -1;
static int s31k_crit_depth;
static unsigned long s31k_crit_flags;

void s31k_crit_enter(void)
{
	unsigned long flags;

	local_irq_save(flags);
	if (s31k_crit_owner != smp_processor_id()) {
		raw_spin_lock(&s31k_crit_lock);
		s31k_crit_owner = smp_processor_id();
		s31k_crit_flags = flags;
	}
	s31k_crit_depth++;
}

void s31k_crit_exit(void)
{
	unsigned long flags;

	if (s31k_crit_owner != smp_processor_id() || !s31k_crit_depth) {
		pr_err_ratelimited("critical section exit without enter\n");
		return;
	}
	if (--s31k_crit_depth)
		return;
	flags = s31k_crit_flags;
	s31k_crit_owner = -1;
	raw_spin_unlock(&s31k_crit_lock);
	local_irq_restore(flags);
}

/*
 * ESP-IDF's adapter answers "cannot yield": true in an interrupt handler and
 * inside a critical section.
 */
int s31k_in_isr(void)
{
	return s31k_atomic();
}

/* ------------------------------------------------------------- interrupts */

/*
 * The library thinks in ESP-IDF terms: it routes interrupt matrix sources to
 * a CPU interrupt number (_set_intr), installs one handler per number
 * (_set_isr) and masks numbers (_ints_on/_ints_off). Several sources can
 * share a number: Wi-Fi puts MAC (120) and PWR (122) on the same one. Here
 * every source becomes its own Linux interrupt with the number's handler.
 */
#define S31K_SRC_PER_INTR	4

struct s31k_intr {
	void (*fn)(void *arg);
	void *arg;
	bool want;			/* the library has it switched on */
	int nsrc;
	struct s31k_src {
		struct s31k_intr *intr;
		u32 source;
		int virq;
		bool requested, enabled;
		unsigned long count, burst, burst_jiffies;
	} src[S31K_SRC_PER_INTR];
};

static struct s31k_intr s31k_intr[S31K_NR_INTR];
static DEFINE_RAW_SPINLOCK(s31k_intr_lock);
static DEFINE_PER_CPU(u32[33], s31k_irq_fp);
/* What the handlers interrupted, and whether they used the F registers. */
static unsigned long s31k_irq_from_user, s31k_irq_from_user_fs, s31k_irq_fp_dirty;
static unsigned long s31k_irq_max_ns;
static u64 s31k_irq_total_ns;
static unsigned long s31k_irq_calls;

static irqreturn_t s31k_irq_handler(int irq, void *dev)
{
	struct s31k_src *sr = dev;
	struct s31k_intr *i = sr->intr;
	struct pt_regs *regs = get_irq_regs();
	u32 *fp = this_cpu_ptr(s31k_irq_fp);
	u64 t0;

	sr->count++;
	if (sr->burst_jiffies != jiffies) {
		sr->burst_jiffies = jiffies;
		sr->burst = 0;
	}
	if (++sr->burst > 2000) {
		/* More than 2000 in one tick: nothing is clearing the source. */
		pr_err("interrupt source %u stuck, disabled\n", sr->source);
		disable_irq_nosync(irq);
		sr->enabled = false;
		return IRQ_HANDLED;
	}
	if (!i->fn)
		return IRQ_NONE;
	if (regs && user_mode(regs)) {
		s31k_irq_from_user++;
		if (regs->status & SR_FS)
			s31k_irq_from_user_fs++;
	}

	/*
	 * The interrupted code may be radio code in the middle of an F
	 * computation, and the handler is ILP32F code as well: save all F
	 * registers, start the handler from a clean state, put them back.
	 */
	csr_set(CSR_SSTATUS, SR_FS);
	s31r_fp_save(fp);
	csr_clear(CSR_SSTATUS, SR_FS);
	csr_set(CSR_SSTATUS, SR_FS_INITIAL);
	t0 = ktime_get_ns();
	i->fn(i->arg);
	t0 = ktime_get_ns() - t0;
	if (t0 > s31k_irq_max_ns)
		s31k_irq_max_ns = t0;
	s31k_irq_total_ns += t0;
	s31k_irq_calls++;
	if ((csr_read(CSR_SSTATUS) & SR_FS) == SR_FS_DIRTY)
		s31k_irq_fp_dirty++;
	csr_set(CSR_SSTATUS, SR_FS);
	s31r_fp_restore(fp);
	csr_clear(CSR_SSTATUS, SR_FS);
	return IRQ_HANDLED;
}

static void s31k_src_request(struct s31k_src *sr)
{
	struct irq_fwspec fwspec = { };
	struct device_node *np;
	int virq, ret;

	if (sr->requested)
		return;
	if (s31k_atomic()) {
		pr_err("interrupt source %u set up in atomic context, not requested\n", sr->source);
		return;
	}
	np = of_find_compatible_node(NULL, NULL, "esp,esp32s31-intmtx");
	if (!np) {
		pr_err("no interrupt matrix node\n");
		return;
	}
	fwspec.fwnode = of_fwnode_handle(np);
	fwspec.param_count = 2;
	fwspec.param[0] = sr->source;
	fwspec.param[1] = IRQ_TYPE_LEVEL_HIGH;
	virq = irq_create_fwspec_mapping(&fwspec);
	of_node_put(np);
	if (!virq) {
		pr_err("cannot map interrupt source %u\n", sr->source);
		return;
	}
	ret = request_irq(virq, s31k_irq_handler, IRQF_NO_AUTOEN | IRQF_NOBALANCING,
			  "s31radio", sr);
	if (ret) {
		pr_err("request_irq source %u: %d\n", sr->source, ret);
		return;
	}
	ret = irq_set_affinity(virq, cpumask_of(s31k_cpu));
	sr->virq = virq;
	sr->requested = true;
	pr_info("interrupt source %u -> irq %d on cpu%d (affinity %d)\n",
		sr->source, virq, s31k_cpu, ret);
}

static void s31k_intr_sync(unsigned int num)
{
	struct s31k_intr *i = &s31k_intr[num];
	unsigned long flags;
	int n;

	for (n = 0; n < i->nsrc; n++) {
		struct s31k_src *sr = &i->src[n];

		if (i->fn && !sr->requested && !s31k_atomic())
			s31k_src_request(sr);
		raw_spin_lock_irqsave(&s31k_intr_lock, flags);
		if (sr->requested && sr->enabled != i->want) {
			sr->enabled = i->want;
			if (i->want)
				enable_irq(sr->virq);
			else
				disable_irq_nosync(sr->virq);
		}
		raw_spin_unlock_irqrestore(&s31k_intr_lock, flags);
	}
}

void s31k_set_intr(int cpu, u32 source, u32 num, int prio)
{
	struct s31k_intr *i;
	int n;

	if (num >= S31K_NR_INTR)
		return;
	i = &s31k_intr[num];
	pr_info("set_intr cpu %d source %u num %u prio %d\n", cpu, source, num, prio);
	for (n = 0; n < i->nsrc; n++)
		if (i->src[n].source == source)
			break;
	if (n == i->nsrc) {
		if (n == S31K_SRC_PER_INTR) {
			pr_err("too many sources on interrupt %u\n", num);
			return;
		}
		i->src[n].intr = i;
		i->src[n].source = source;
		i->nsrc++;
	}
	s31k_intr_sync(num);
}

void s31k_set_isr(int num, void *fn, void *arg)
{
	if (num < 0 || num >= S31K_NR_INTR)
		return;
	pr_info("set_isr num %d fn %ps\n", num, fn);
	s31k_intr[num].arg = arg;
	s31k_intr[num].fn = fn;
	s31k_intr_sync(num);
}

static void s31k_ints(u32 mask, bool on)
{
	unsigned int num;

	for (num = 0; num < S31K_NR_INTR; num++)
		if (mask & BIT(num)) {
			s31k_intr[num].want = on;
			s31k_intr_sync(num);
		}
}

void s31k_ints_on(u32 mask)
{
	s31k_ints(mask, true);
}

void s31k_ints_off(u32 mask)
{
	s31k_ints(mask, false);
}

/* ----------------------------------------------------------------- memory */

struct s31k_hdr {
	u32 size;	/* bytes taken from the pool, header included */
	u32 magic;
	u32 internal;	/* the request insisted on internal memory */
	u32 ra;		/* the library's call site */
};

#define S31K_HDR_MAGIC	0x53333148

static struct gen_pool *s31k_pool;
static atomic_t s31k_sram_peak, s31k_sram_allocs, s31k_sram_fail, s31k_km_allocs;
static atomic_t s31k_km_bytes;
static u32 s31k_sram_total = S31K_SRAM_SIZE;
static unsigned long s31k_sram_b_lo, s31k_sram_b_hi;

/*
 * Accounting of the pool by kind of request (bytes held, header included,
 * and their peaks), and the call sites of the requests the pool could not
 * serve. "mem" in /proc/s31radio prints them, "mem reset" clears the peaks
 * and the tables.
 */
static atomic_t s31k_held_int, s31k_held_ord, s31k_peak_int, s31k_peak_ord;
static atomic_t s31k_ord_to_km;	/* ordinary requests sent to kmalloc by the reserve */

/*
 * Bytes of the pool that ordinary requests (ones that do not insist on
 * internal memory) leave to the internal ones: an ordinary request goes to
 * kmalloc when it would leave less than this free. 0 is the behaviour of
 * before (every request tries the pool first); "cfg sramres N".
 */
static u32 s31k_sram_reserve;

#define S31K_MISS_SLOTS	24
struct s31k_miss {
	u32 ra, size, count, internal;
};
static struct s31k_miss s31k_miss[S31K_MISS_SLOTS];
static u32 s31k_miss_other;
static DEFINE_RAW_SPINLOCK(s31k_miss_lock);

static void s31k_miss_note(u32 ra, u32 size, u32 internal)
{
	unsigned long flags;
	int i;

	raw_spin_lock_irqsave(&s31k_miss_lock, flags);
	for (i = 0; i < S31K_MISS_SLOTS; i++) {
		struct s31k_miss *m = &s31k_miss[i];

		if (!m->count) {
			m->ra = ra;
			m->size = size;
			m->internal = internal;
		}
		if (m->ra == ra && m->size == size && m->internal == internal) {
			m->count++;
			break;
		}
	}
	if (i == S31K_MISS_SLOTS)
		s31k_miss_other++;
	raw_spin_unlock_irqrestore(&s31k_miss_lock, flags);
}

static void s31k_peak(atomic_t *peak, int v)
{
	int old = atomic_read(peak);

	while (v > old && !atomic_try_cmpxchg(peak, &old, v))
		;
}

static bool s31k_is_sram(const void *p)
{
	unsigned long a = (unsigned long)p;

	return (a >= S31K_SRAM_BASE && a < S31K_SRAM_BASE + S31K_SRAM_SIZE) ||
	       (a >= s31k_sram_b_lo && a < s31k_sram_b_hi);
}

static void *s31k_malloc_ra(u32 size, u32 internal, u32 ra)
{
	struct s31k_hdr *h;
	u32 total;
	int used;
	void *p;

	if (!size)
		size = 1;
	total = ALIGN(size + sizeof(*h), 16);
	if (!internal && s31k_sram_reserve &&
	    gen_pool_avail(s31k_pool) < (size_t)total + s31k_sram_reserve) {
		atomic_inc(&s31k_ord_to_km);
		h = NULL;
		goto ordinary;
	}
	h = (void *)gen_pool_alloc(s31k_pool, total);
	if (h) {
		h->size = total;
		h->magic = S31K_HDR_MAGIC;
		h->internal = internal;
		h->ra = ra;
		atomic_inc(&s31k_sram_allocs);
		used = s31k_sram_total - gen_pool_avail(s31k_pool);
		s31k_peak(&s31k_sram_peak, used);
		if (internal)
			s31k_peak(&s31k_peak_int, atomic_add_return(total, &s31k_held_int));
		else
			s31k_peak(&s31k_peak_ord, atomic_add_return(total, &s31k_held_ord));
		return h + 1;
	}
	atomic_inc(&s31k_sram_fail);
	s31k_miss_note(ra, size, internal);
	if (internal) {
		pr_err_ratelimited("internal SRAM exhausted (%u bytes asked)\n", size);
		return NULL;
	}
ordinary:
	p = kmalloc(size, s31k_atomic() ? GFP_ATOMIC : GFP_KERNEL);
	if (p) {
		atomic_inc(&s31k_km_allocs);
		atomic_add(ksize(p), &s31k_km_bytes);
	}
	return p;
}

/*
 * The payload's allocation wrappers jump here (tail calls), so the return
 * address is the call site in the library.
 */
void *s31k_malloc(u32 size, u32 internal)
{
	return s31k_malloc_ra(size, internal, (u32)(unsigned long)__builtin_return_address(0));
}

void *s31k_zalloc(u32 size, u32 internal)
{
	void *p = s31k_malloc_ra(size, internal,
				 (u32)(unsigned long)__builtin_return_address(0));

	if (p)
		memset(p, 0, size);
	return p;
}

void s31k_free(void *p)
{
	struct s31k_hdr *h;

	if (!p)
		return;
	if (!s31k_is_sram(p)) {
		atomic_sub(ksize(p), &s31k_km_bytes);
		kfree(p);
		return;
	}
	h = (struct s31k_hdr *)p - 1;
	if (h->magic != S31K_HDR_MAGIC) {
		pr_err("free of %p: bad header\n", p);
		return;
	}
	h->magic = 0;
	atomic_sub(h->size, h->internal ? &s31k_held_int : &s31k_held_ord);
	gen_pool_free(s31k_pool, (unsigned long)h, h->size);
}

void *s31k_realloc(void *p, u32 size, u32 internal)
{
	u32 old;
	void *n;

	if (!p)
		return s31k_malloc_ra(size, internal,
				      (u32)(unsigned long)__builtin_return_address(0));
	if (s31k_is_sram(p))
		old = ((struct s31k_hdr *)p - 1)->size - sizeof(struct s31k_hdr);
	else
		old = ksize(p);
	n = s31k_malloc_ra(size, internal, (u32)(unsigned long)__builtin_return_address(0));
	if (!n)
		return NULL;
	memcpy(n, p, min(old, size));
	s31k_free(p);
	return n;
}

int s31k_mem_set(const char *what, u32 val)
{
	if (!strcmp(what, "sramres")) {
		WRITE_ONCE(s31k_sram_reserve, min_t(u32, val, s31k_sram_total));
		pr_info("mem: ordinary requests leave %u bytes of the pool to internal ones\n",
			s31k_sram_reserve);
		return 0;
	}
	return -EINVAL;
}

/* "mem": the pool by kind of request and the call sites it refused. */
void s31k_mem_show(bool reset)
{
	struct s31k_miss m[S31K_MISS_SLOTS];
	unsigned long flags;
	u32 other;
	int i;

	if (s31k_sram_b_hi)
		pr_info("mem: pool %u bytes: A %08lx..%08lx, B %08lx..%08lx\n", s31k_sram_total,
			S31K_SRAM_BASE, S31K_SRAM_BASE + S31K_SRAM_SIZE, s31k_sram_b_lo,
			s31k_sram_b_hi);
	else
		pr_info("mem: pool %u bytes: A %08lx..%08lx, no B\n", s31k_sram_total,
			S31K_SRAM_BASE, S31K_SRAM_BASE + S31K_SRAM_SIZE);
	pr_info("mem: free %zu, peak in use %d; held by internal requests %d (peak %d), by ordinary %d (peak %d)\n",
		gen_pool_avail(s31k_pool), atomic_read(&s31k_sram_peak),
		atomic_read(&s31k_held_int), atomic_read(&s31k_peak_int),
		atomic_read(&s31k_held_ord), atomic_read(&s31k_peak_ord));
	pr_info("mem: allocs %d, misses %d, kmalloc overflow %d (%d by the reserve of %u), %d bytes live\n",
		atomic_read(&s31k_sram_allocs), atomic_read(&s31k_sram_fail),
		atomic_read(&s31k_km_allocs), atomic_read(&s31k_ord_to_km), s31k_sram_reserve,
		atomic_read(&s31k_km_bytes));
	raw_spin_lock_irqsave(&s31k_miss_lock, flags);
	memcpy(m, s31k_miss, sizeof(m));
	other = s31k_miss_other;
	if (reset) {
		memset(s31k_miss, 0, sizeof(s31k_miss));
		s31k_miss_other = 0;
	}
	raw_spin_unlock_irqrestore(&s31k_miss_lock, flags);
	for (i = 0; i < S31K_MISS_SLOTS && m[i].count; i++)
		pr_info("mem: miss %s %5u bytes from %pS: %u\n",
			m[i].internal ? "internal" : "ordinary", m[i].size,
			(void *)(unsigned long)m[i].ra, m[i].count);
	if (other)
		pr_info("mem: misses from other call sites: %u\n", other);
	if (reset) {
		atomic_set(&s31k_sram_peak, s31k_sram_total - gen_pool_avail(s31k_pool));
		atomic_set(&s31k_peak_int, atomic_read(&s31k_held_int));
		atomic_set(&s31k_peak_ord, atomic_read(&s31k_held_ord));
		pr_info("mem: peaks and call site table reset\n");
	}
}

u32 s31k_free_heap(void)
{
	return gen_pool_avail(s31k_pool);
}

/* ------------------------------------------------------------------- misc */

/*
 * The libraries' format strings are written for newlib. %p would be taken by
 * the kernel as the start of one of its extended pointer formats (and hashed),
 * so print pointers as plain hex.
 */
static void s31k_fix_fmt(char *out, size_t size, const char *fmt)
{
	size_t n = 0;

	while (*fmt && n + 4 < size) {
		if (fmt[0] == '%' && fmt[1] == 'p') {
			out[n++] = '%';
			out[n++] = 'x';
			fmt += 2;
		} else if (fmt[0] == '%' && fmt[1] == '%') {
			out[n++] = *fmt++;
			out[n++] = *fmt++;
		} else {
			out[n++] = *fmt++;
		}
	}
	out[n] = 0;
}

/* Keep hardware addresses (ours and other stations') out of the kernel log. */
static void s31k_redact(char *buf, int n)
{
	int i, k;

	for (i = 0; i + 17 <= n; i++) {
		for (k = 0; k < 17; k++)
			if (k % 3 == 2 ? buf[i + k] != ':' : !isxdigit(buf[i + k]))
				break;
		if (k == 17) {
			for (k = 0; k < 17; k++)
				if (k % 3 != 2)
					buf[i + k] = 'x';
			i += 16;
		}
	}
}

void s31k_vlog(int level, const char *tag, const char *fmt, va_list ap)
{
	char f[200], buf[240];
	int n;

	if (level > s31k_loglevel || !fmt)
		return;
	s31k_fix_fmt(f, sizeof(f), fmt);
	n = vscnprintf(buf, sizeof(buf), f, ap);
	while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r'))
		buf[--n] = 0;
	s31k_redact(buf, n);
	if (n)
		pr_info("%s: %s\n", tag ? tag : "lib", buf);
}

int s31k_vsnprintf(char *out, u32 size, const char *fmt, va_list ap)
{
	char f[200];

	s31k_fix_fmt(f, sizeof(f), fmt);
	return vsnprintf(out, size, f, ap);
}

u32 s31k_rand(void)
{
	return get_random_u32();
}

void s31k_get_random(void *buf, u32 len)
{
	get_random_bytes(buf, len);
}

static unsigned long s31k_events;
static u32 s31k_event_w0[BITS_PER_LONG];
static DECLARE_WAIT_QUEUE_HEAD(s31k_event_wq);

int s31k_event_post(const char *base, int id, void *data, u32 size)
{
	u32 w0 = 0;

	/* Larger events start with a network name: keep that out of the log. */
	if (data && size >= 4 && size <= 8)
		memcpy(&w0, data, 4);
	pr_info("event %s id %d, %u bytes, first word %08x\n", base ? base : "?", id, size, w0);
	if (id >= 0 && id < BITS_PER_LONG) {
		s31k_event_w0[id] = w0;
		set_bit(id, &s31k_events);
	}
	wake_up_all(&s31k_event_wq);
	return 0;
}

/* First data word of the last event with this id (scan done: its status). */
u32 s31k_event_word(int id)
{
	return s31k_event_w0[id];
}

/*
 * Wait for an event or for a bit that somebody else sets (and then calls
 * s31k_event_kick). 0: the event came, 1: the bit, -ETIMEDOUT: neither.
 */
int s31k_wait_event_or(int id, unsigned long *word, int bit, unsigned int timeout_ms)
{
	long left;

	left = wait_event_timeout(s31k_event_wq,
				  test_bit(id, &s31k_events) || test_bit(bit, word),
				  msecs_to_jiffies(timeout_ms));
	if (test_bit(id, &s31k_events))
		return 0;
	return left ? 1 : -ETIMEDOUT;
}

void s31k_event_kick(void)
{
	wake_up_all(&s31k_event_wq);
}

/* Beacons and probe responses from the payload, for the cfg80211 driver. */
void (*s31k_scan_frame_cb)(u32 type, const u8 *frame, u32 len, const u8 *sender,
			   int rssi, u32 channel, u64 tsf);

void s31k_scan_frame(u32 type, const u8 *frame, u32 len, const u8 *sender,
		     int rssi, u32 channel, u32 tsf_lo, u32 tsf_hi)
{
	void (*cb)(u32, const u8 *, u32, const u8 *, int, u32, u64);

	cb = READ_ONCE(s31k_scan_frame_cb);
	if (cb)
		cb(type, frame, len, sender, rssi, channel, (u64)tsf_hi << 32 | tsf_lo);
}

/* Stage 4: station events and received data frames, for the cfg80211 driver. */
void (*s31k_sta_event_cb)(u32 connected, const u8 *bssid, u32 channel, u32 reason,
			  int rssi, u32 aid);
void (*s31k_sta_rx_cb)(const u8 *frame, u32 len);

void s31k_sta_event(u32 connected, const u8 *bssid, u32 channel, u32 reason,
		    int rssi, u32 aid)
{
	void (*cb)(u32, const u8 *, u32, u32, int, u32);

	cb = READ_ONCE(s31k_sta_event_cb);
	if (cb)
		cb(connected, bssid, channel, reason, rssi, aid);
}

void s31k_sta_rx(const u8 *frame, u32 len)
{
	void (*cb)(const u8 *, u32);

	cb = READ_ONCE(s31k_sta_rx_cb);
	if (cb)
		cb(frame, len);
}

int s31k_radio_cpu(void)
{
	return s31k_cpu;
}

/* Bytes of the SRAM pool in use, and bytes of kmalloc fallback memory live. */
void s31k_mem(u32 *sram_used, u32 *sram_peak, u32 *km_live)
{
	*sram_used = s31k_sram_total - gen_pool_avail(s31k_pool);
	*sram_peak = atomic_read(&s31k_sram_peak);
	*km_live = atomic_read(&s31k_km_bytes);
}

void s31k_event_clear(int id)
{
	clear_bit(id, &s31k_events);
}

int s31k_wait_event(int id, unsigned int timeout_ms)
{
	return wait_event_timeout(s31k_event_wq, test_bit(id, &s31k_events),
				  msecs_to_jiffies(timeout_ms)) ? 0 : -ETIMEDOUT;
}

void __noreturn s31k_panic(const char *what, const char *file, int line)
{
	pr_err("PAYLOAD ABORT: %s at %s:%d in %s (cpu%d)\n", what ? what : "?",
	       file ? file : "?", line, current->comm, raw_smp_processor_id());
	dump_stack();
	if (s31k_atomic()) {
		/* Cannot sleep and cannot return: stop the radio and this CPU. */
		s31k_ints(~0U, false);
		for (;;)
			cpu_relax();
	}
	for (;;) {
		set_current_state(TASK_UNINTERRUPTIBLE);
		schedule();
	}
}

void s31k_note(const char *what, u32 a, u32 b)
{
	pr_info("%s: %08x %08x\n", what, a, b);
}

void s31k_stat(void)
{
	struct s31k_task *t;
	unsigned long flags;
	int n;

	pr_info("stat: sram pool %u bytes, used %zu, peak %d, allocs %d, misses %d; kmalloc overflow %d allocs, %d bytes live\n",
		s31k_sram_total, (size_t)s31k_sram_total - gen_pool_avail(s31k_pool),
		atomic_read(&s31k_sram_peak), atomic_read(&s31k_sram_allocs),
		atomic_read(&s31k_sram_fail), atomic_read(&s31k_km_allocs),
		atomic_read(&s31k_km_bytes));
	pr_info("stat: timers %lu, callbacks run %lu, events %08lx\n",
		s31k_timer_count, s31k_timer_fired, s31k_events);
	for (n = 0; n < S31K_NR_INTR; n++) {
		int k;

		for (k = 0; k < s31k_intr[n].nsrc; k++)
			pr_info("stat: interrupt %d source %u irq %d %s count %lu\n", n,
				s31k_intr[n].src[k].source, s31k_intr[n].src[k].virq,
				s31k_intr[n].src[k].enabled ? "on" : "off",
				s31k_intr[n].src[k].count);
	}
	pr_info("stat: handlers: longest %lu us, interrupted user mode %lu times (%lu with FS on), left FS dirty %lu times\n",
		s31k_irq_max_ns / 1000, s31k_irq_from_user, s31k_irq_from_user_fs,
		s31k_irq_fp_dirty);
	pr_info("stat: handlers: %lu calls, %llu us in all\n", s31k_irq_calls,
		div_u64(s31k_irq_total_ns, 1000));
	pr_info("stat: task switches out of radio tasks %lu, with FS dirty %lu\n",
		s31k_sched_outs, s31k_sched_out_dirty);
	raw_spin_lock_irqsave(&s31k_task_lock, flags);
	list_for_each_entry(t, &s31k_tasks, node)
		pr_info("stat: task %s pid %d state %x\n", t->name, t->tsk->pid,
			READ_ONCE(t->tsk->__state));
	raw_spin_unlock_irqrestore(&s31k_task_lock, flags);
}

/*
 * The payload's RAM-resident code (.s31iram): linked at S31_IRAM_BASE in
 * internal SRAM, stored with the kernel text. Internal SRAM is not behind
 * the cache, so nothing needs flushing. The range used to be the upper half
 * of the DMA pool: with a device tree that still hands it out, the code
 * would be overwritten, so the radio stays off.
 */
extern char __s31iram_load[], __s31iram_start[], __s31iram_end[];

static int s31k_iram_install(void)
{
	size_t size = __s31iram_end - __s31iram_start;
	struct device_node *np;
	struct resource res;

	if ((unsigned long)__s31iram_start != S31_IRAM_BASE || size > S31_IRAM_SIZE) {
		pr_err("iram: linked at %p, %zu bytes: not the SRAM window\n", __s31iram_start, size);
		return -EINVAL;
	}
	for_each_compatible_node(np, NULL, "shared-dma-pool") {
		if (!of_address_to_resource(np, 0, &res) &&
		    res.start < S31_IRAM_BASE + S31_IRAM_SIZE && res.end >= S31_IRAM_BASE) {
			pr_err("iram: the device tree's %pOFn covers %pR, which the radio code needs; radio disabled\n",
			       np, &res);
			of_node_put(np);
			return -EBUSY;
		}
	}
	memcpy(__s31iram_start, __s31iram_load, size);
	if (memcmp(__s31iram_start, __s31iram_load, size)) {
		pr_err("iram: copy to SRAM did not verify\n");
		return -EIO;
	}
	pr_info("iram: %zu bytes of radio code in internal SRAM at %p (window %lu bytes)\n", size,
		__s31iram_start, S31_IRAM_SIZE);
	return 0;
}

/*
 * Block B: ask OpenSBI where its M-mode region ends. An OpenSBI without the
 * call answers "not supported" (the error is the only thing looked at: the
 * call cannot touch memory), and the pool stays block A.
 */
static void s31k_sram_add_b(void)
{
	unsigned long ext = SBI_EXT_VENDOR_START +
			    (sbi_get_mvendorid() & (SBI_EXT_VENDOR_END - SBI_EXT_VENDOR_START));
	struct sbiret r = sbi_ecall(ext, S31_SBI_SRAM_FREE_BASE, 0, 0, 0, 0, 0, 0);
	unsigned long lo = r.value;

	if (r.error) {
		pr_info("mem: OpenSBI does not tell where its region ends (%ld): pool is block A only\n",
			r.error);
		return;
	}
	if (lo < S31K_SRAM_B_MIN || lo >= S31K_SRAM_B_END || !IS_ALIGNED(lo, SZ_4K)) {
		pr_warn("mem: OpenSBI's region ends at %08lx: not believed, pool is block A only\n", lo);
		return;
	}
	if (gen_pool_add(s31k_pool, lo, S31K_SRAM_B_END - lo, -1)) {
		pr_warn("mem: block B %08lx..%08lx not added\n", lo, S31K_SRAM_B_END);
		return;
	}
	s31k_sram_b_lo = lo;
	WRITE_ONCE(s31k_sram_b_hi, S31K_SRAM_B_END);
	s31k_sram_total += S31K_SRAM_B_END - lo;
	pr_info("mem: block B %08lx..%08lx added (OpenSBI ends at %08lx), pool %u bytes\n", lo,
		S31K_SRAM_B_END, lo, s31k_sram_total);
}

int s31k_init(void)
{
	static struct s31k_task *timer_task;
	int ret;

	ret = s31k_iram_install();
	if (ret)
		return ret;
	preempt_notifier_inc();
	s31k_pool = gen_pool_create(4, -1);
	if (!s31k_pool)
		return -ENOMEM;
	ret = gen_pool_add(s31k_pool, S31K_SRAM_BASE, S31K_SRAM_SIZE, -1);
	if (ret)
		return ret;
	s31k_sram_add_b();
	if (!cpu_online(s31k_cpu))
		s31k_cpu = 0;
	/* The timer thread is a radio task like the library's own. */
	if (!s31k_task_create(s31k_timer_thread, "timer", S31K_STACK_SIZE, NULL, 22,
			      (void **)&timer_task, s31k_cpu))
		return -ENOMEM;
	return 0;
}
