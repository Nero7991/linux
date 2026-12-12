/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ESP32S31_RADIO_H
#define _ESP32S31_RADIO_H

#include <linux/compiler.h>
#include <linux/stdarg.h>
#include <linux/types.h>

/* esp32s31-radio-call.S */
long s31r_call_on_stack(void *fn, long a0, long a1, long a2, void *stack_top);

/* esp32s31-radio-fp.S: f0..f31 and fcsr, 33 words. sstatus.FS must be on. */
void s31r_fp_save(u32 *buf);
void s31r_fp_restore(const u32 *buf);

/* esp32s31-radio-osal.c */
int s31k_init(void);
int s31k_run(long (*fn)(void *), void *arg, long *ret);
int s31k_wait_event(int id, unsigned int timeout_ms);
void s31k_event_clear(int id);
void s31k_stat(void);
extern int s31k_loglevel;

/*
 * Imported by the payload (tools/radio-payload/glue/s31_kernel.h in the board
 * repository is the other side of this list).
 */
void *s31k_malloc(u32 size, u32 internal);
void *s31k_zalloc(u32 size, u32 internal);
void *s31k_realloc(void *p, u32 size, u32 internal);
void s31k_free(void *p);
u32 s31k_free_heap(void);
void *s31k_sem_create(u32 max, u32 init);
void s31k_sem_delete(void *sem);
int s31k_sem_take(void *sem, u32 ticks);
int s31k_sem_give(void *sem);
void *s31k_thread_sem_get(void);
void *s31k_mutex_create(void);
void s31k_mutex_delete(void *mutex);
int s31k_mutex_lock(void *mutex);
int s31k_mutex_unlock(void *mutex);
void *s31k_queue_create(u32 len, u32 item_size);
void s31k_queue_delete(void *q);
int s31k_queue_send(void *q, const void *item, u32 ticks, int to_front);
int s31k_queue_recv(void *q, void *item, u32 ticks);
u32 s31k_queue_waiting(void *q);
void *s31k_evg_create(void);
void s31k_evg_delete(void *e);
u32 s31k_evg_set(void *e, u32 bits);
u32 s31k_evg_clear(void *e, u32 bits);
u32 s31k_evg_wait(void *e, u32 bits, int clear, int all, u32 ticks);
int s31k_task_create(void *fn, const char *name, u32 stack, void *param,
		     u32 prio, void **handle, u32 core);
void s31k_task_delete(void *handle);
void s31k_task_delay(u32 ticks);
void *s31k_task_current(void);
void s31k_timer_setfn(void *t, void *fn, void *arg);
void s31k_timer_arm_us(void *t, u32 us, int repeat);
void s31k_timer_disarm(void *t);
void s31k_timer_done(void *t);
s64 s31k_time_us(void);
void s31k_crit_enter(void);
void s31k_crit_exit(void);
int s31k_in_isr(void);
void s31k_set_intr(int cpu, u32 source, u32 num, int prio);
void s31k_set_isr(int num, void *fn, void *arg);
void s31k_ints_on(u32 mask);
void s31k_ints_off(u32 mask);
void s31k_vlog(int level, const char *tag, const char *fmt, va_list ap);
int s31k_vsnprintf(char *buf, u32 size, const char *fmt, va_list ap);
u32 s31k_rand(void);
void s31k_get_random(void *buf, u32 len);
int s31k_event_post(const char *base, int id, void *data, u32 size);
void s31k_panic(const char *what, const char *file, int line) __noreturn;
void s31k_note(const char *what, u32 a, u32 b);

/* Entry points of the payload (ILP32F code, integer arguments only). */
struct s31w_ap {
	u8 channel;
	s8 rssi;
	u8 authmode;
	u8 ssid_len;
	u8 second;
	u8 phy_11b : 1, phy_11g : 1, phy_11n : 1, phy_11ax : 1;
};

int s31w_init(int cpu_mhz, int static_rx, int dynamic_rx);
int s31w_start(void);
int s31w_stop(void);
int s31w_scan(int *count);
int s31w_scan_get(struct s31w_ap *out, int max);
int s31w_phy_enable(int cpu_mhz);
int s31w_phy_disable(void);

#endif
