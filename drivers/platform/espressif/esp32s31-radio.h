/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ESP32S31_RADIO_H
#define _ESP32S31_RADIO_H

#include <linux/compiler.h>
#include <linux/errno.h>
#include <linux/mutex.h>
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
u32 s31k_event_word(int id);
int s31k_wait_event_or(int id, unsigned long *word, int bit, unsigned int timeout_ms);
void s31k_event_kick(void);
int s31k_radio_cpu(void);
void s31k_mem(u32 *sram_used, u32 *sram_peak, u32 *km_live);
void s31k_mem_show(bool reset);
int s31k_mem_set(const char *what, u32 val);
extern void (*s31k_scan_frame_cb)(u32 type, const u8 *frame, u32 len, const u8 *sender,
				  int rssi, u32 channel, u64 tsf);

extern void (*s31k_sta_event_cb)(u32 connected, const u8 *bssid, u32 channel, u32 reason,
				 int rssi, u32 aid);
extern void (*s31k_sta_rx_cb)(const u8 *frame, u32 len);

/*
 * esp32s31-radio.c: state of the Wi-Fi library, shared by /proc/s31radio and
 * the cfg80211 driver. s31r_lock serialises every call into the payload that
 * changes it; the functions below must be called with it held, from a radio
 * task (s31k_run).
 */
#define S31R_EVENT_SCAN_DONE	1
#define S31R_EVENT_STA_START	2
#define S31R_EVENT_STA_STOP	3
extern struct mutex s31r_lock;
extern bool s31r_wifi_inited, s31r_wifi_started;
int s31r_wifi_up(void);
int s31r_wifi_down(void);

/* esp32s31-radio-cfg80211.c */
#ifdef CONFIG_ESP32S31_RADIO_CFG80211
int s31c_init(void);
bool s31c_is_up(void);
void s31c_stat(void);
int s31c_set(const char *what, int val);
int s31c_set_key(const char *key, size_t len);
bool s31c_idle(void);
#else
static inline int s31c_init(void) { return 0; }
static inline bool s31c_is_up(void) { return false; }
static inline void s31c_stat(void) { }
static inline int s31c_set(const char *what, int val) { return -EOPNOTSUPP; }
static inline int s31c_set_key(const char *key, size_t len) { return -EOPNOTSUPP; }
static inline bool s31c_idle(void) { return true; }
#endif

/* esp32s31-radio.c, for the HCI device; radio task, s31r_lock held. */
int s31b_bringup(void);
int s31b_reset_quiet(void);

/* esp32s31-radio-hci.c */
#ifdef CONFIG_ESP32S31_RADIO_BT_HCI
int s31h_init(void);
int s31h_register(void);
bool s31h_running(void);
bool s31h_rx(const u8 *pkt, u32 len);
void s31h_stat(void);
#else
static inline int s31h_init(void) { return 0; }
static inline int s31h_register(void) { return -EOPNOTSUPP; }
static inline bool s31h_running(void) { return false; }
static inline bool s31h_rx(const u8 *pkt, u32 len) { return false; }
static inline void s31h_stat(void) { }
#endif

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
void s31k_scan_frame(u32 type, const u8 *frame, u32 len, const u8 *sender,
		     int rssi, u32 channel, u32 tsf_lo, u32 tsf_hi);

void s31k_sta_event(u32 connected, const u8 *bssid, u32 channel, u32 reason,
		    int rssi, u32 aid);
void s31k_sta_rx(const u8 *frame, u32 len);
/* Stage 6a: one H4 packet from the Bluetooth controller. */
void s31k_bt_rx(const u8 *pkt, u32 len);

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
/* Stage 3. Layouts match tools/radio-payload/glue/s31_glue.c. */
struct s31w_scan_req {
	u8 ssid[33];		/* NUL terminated; empty: wildcard */
	u8 passive;
	u8 frames;		/* deliver beacons and probe responses */
	u8 pad;
	u32 chan_bitmap;	/* bit n: channel n; 0: every allowed channel */
};

struct s31w_rec {
	u8 bssid[6];
	u8 ssid[32];
	u8 ssid_len;
	u8 channel;
	u8 second;		/* 0 none, 1 above, 2 below */
	s8 rssi;
	u8 authmode;		/* wifi_auth_mode_t */
	u8 pairwise;		/* wifi_cipher_type_t */
	u8 group;
	u8 phy;			/* bit 0 11b, 1 11g, 2 11n, 3 11ax, 4 WPS */
};

int s31w_efuse_mac(u8 *mac);
int s31w_get_mac(u8 *mac);
int s31w_get_country(u8 *out);
int s31w_rssi(int *rssi);
int s31w_statis_dump(u32 modules);
int s31w_txstat(int op, u32 *out);
int s31w_caldata(u8 *out, int max, u32 *count);
int s31w_i2cdump(u8 *out, u8 *blocks);
int s31w_i2cwrite(int block, int host, int reg, int val);
int s31w_xtalduty(int val, u8 *out);
int s31w_txpower(int quarter_dbm, int *now);
int s31w_scan_begin(const struct s31w_scan_req *req);
int s31w_scan_stop(void);
int s31w_scan_end(void);
int s31w_scan_records(struct s31w_rec *out, int max, int *total);
/* Stage 4, stage 5 (auth and key). */
#define S31W_AUTH_OPEN		0
#define S31W_AUTH_WPA2_PSK	1	/* WPA2-PSK or better */
#define S31W_AUTH_WPA_PSK	2	/* WPA (version 1) accepted too */
#define S31W_KEY_MAX		64

struct s31w_conn_req {
	u8 ssid[32];
	u8 ssid_len;
	u8 bssid_set;
	u8 bssid[6];
	u8 channel;		/* hint, 0: none */
	u8 join;		/* 0: look for the network only, never authenticate */
	u8 frames;		/* deliver beacons and probe responses of the search */
	u8 auth;		/* S31W_AUTH_* */
	u8 pmf_required;
	u8 key_len;		/* 8..63: passphrase; 64: the PSK as hex digits */
	u8 key[S31W_KEY_MAX];
};

int s31w_connect(const struct s31w_conn_req *req);
int s31w_disconnect(void);
void s31w_conn_stat(u32 *out);
int s31w_ap_info(struct s31w_rec *out);
int s31w_tx(const void *frame, u32 len);
int s31w_rx_enable(int on);
/*
 * Power stage 2: Wi-Fi modem sleep. on: ESP-IDF's WIFI_PS_MIN_MODEM, off:
 * WIFI_PS_NONE. out: the mode the library reports, calls of its PHY enable
 * and PHY disable hooks.
 */
int s31w_set_ps(int on);
void s31w_ps_stat(u32 *out);
#define S31W_PS_STAT_WORDS	3
/* Stage 5: supplicant self-test. out: checks, failures, microseconds per PMK. */
int s31w_selftest(u32 *out);
#define S31W_CONN_STAT_WORDS	8	/* what s31w_conn_stat() writes */
/* Stage 6a: Bluetooth controller (ESP-IDF's, HCI through its VHCI calls). */
int s31b_init(int cpu_mhz);
int s31b_enable(void);
int s31b_disable(void);
int s31b_status(void);
int s31b_hci_send(const u8 *pkt, u32 len);
/*
 * The controller's wake from sleep (the payload's glue/bt/s31_bt_lp.c). out:
 * waits for the low-power timer, targets missed, rescued, rescue tries,
 * rescues failed, target and counter of the last miss, rescue on; then 24
 * words that only a debug payload fills. ctl: 0 and 1 switch the rescue off
 * and on, other values are commands of a debug payload.
 */
void s31b_lp_stat(u32 *out);
void s31b_lp_ctl(u32 what);
#define S31B_LP_STAT_WORDS	32
int s31w_phy_enable(int cpu_mhz);
int s31w_phy_disable(void);

#endif
