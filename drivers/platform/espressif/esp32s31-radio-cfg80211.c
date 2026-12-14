// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-S31 radio: cfg80211 fullmac station interface. Stage 3: scan.
 * Stage 4: connection to an open network and the data path. Stage 5:
 * WPA2-PSK, with ESP-IDF's supplicant inside the payload.
 *
 * One wiphy and one station netdev (wlan0) on top of Espressif's Wi-Fi
 * library, which runs inside the kernel (esp32s31-radio.c, -osal.c):
 *
 *   ip link set wlan0 up     esp_wifi_init (first time), set_mode(STA), start
 *   iw dev wlan0 scan        esp_wifi_scan_start, results to cfg80211
 *   iw dev wlan0 connect X   esp_wifi_set_config, esp_wifi_connect
 *   iw dev wlan0 disconnect  esp_wifi_disconnect
 *   ip link set wlan0 down   esp_wifi_stop
 *
 * Scan results are the beacons and probe responses themselves: the library
 * hands them to the supplicant hook wpa_sta_rx_mgmt once they are registered
 * with esp_wifi_register_mgmt_frame_internal(), and their information
 * elements go to cfg80211_inform_bss_data() unchanged. This is the design of
 * Espressif's esp-hosted-ng (GPL-2.0, github.com/espressif/esp-hosted, branch
 * legacy/fg-ng): firmware side esp_hosted_ng/esp/.../cmd.c (sta_rx_probe,
 * process_start_scan), host side esp_hosted_ng/host/esp_cmd.c
 * (process_scan_result_event) and esp_cfg80211.c (esp_add_wiphy). No code was
 * copied from it; the frame layout and the call sequence follow it.
 * The library calls the hook once per BSS and scan, with the frame that put
 * the BSS into its own list.
 * A BSS that is in the library's own scan list (wifi_ap_record_t) but was not
 * seen as a frame is reported with information elements synthesised from the
 * record; "cfg synth 1" in /proc/s31radio forces that path for every BSS.
 *
 * Connection (stage 4). The library does the search, authentication and
 * association by itself and answers with
 * WIFI_EVENT_STA_CONNECTED or WIFI_EVENT_STA_DISCONNECTED (one attempt, one
 * event), which become cfg80211_connect_bss(), cfg80211_connect_timeout(),
 * cfg80211_connect_result() or cfg80211_disconnected(); the reason code
 * mapping is in s31c_connect_failed() and s31c_reason(). The carrier follows
 * the connection.
 *
 * WPA2-PSK (stage 5). The 4-way handshake, the group key handshake and the
 * key installation are done by ESP-IDF's supplicant inside the payload; EAPOL
 * frames never reach wlan0. The driver only hands over the key, which comes
 * one of two ways:
 *   - with the connect request, as the 256-bit PSK (NL80211_ATTR_PMK). The
 *     wiphy announces NL80211_EXT_FEATURE_4WAY_HANDSHAKE_STA_PSK, which is
 *     what makes wpa_supplicant's nl80211 driver send it;
 *   - from "cfg psk <passphrase or 64 hex digits>" in /proc/s31radio, kept
 *     for the next connect request that is accepted and then wiped. This is
 *     for "iw dev wlan0 connect", which cannot carry a WPA key.
 * A passphrase goes to the payload as it is (the supplicant derives the PSK
 * when the library has found the access point), a PSK as 64 hex digits.
 * Neither is ever logged. The library chooses cipher and key management from
 * the access point's RSN element; the request's suites are only checked.
 * In ESP-IDF WIFI_EVENT_STA_CONNECTED comes after the handshake, so cfg80211
 * is told "connected" and "port authorized" together, and a failed handshake
 * (wrong passphrase) ends the attempt with reason 15 or 204. Neither has been
 * observed here yet: no network has been joined.
 *
 * Joining is locked by default ("cfg join 1" in /proc/s31radio unlocks it):
 * while locked, .connect only accepts names that start with "s31-no-such"
 * and the payload refuses the library's step from "access point found" to
 * authentication, so nothing beyond the probe requests of the search is sent.
 *
 * Data path (stage 4), the functions ESP-IDF's esp_netif glue uses
 * (components/esp_wifi/src/wifi_netif.c): ndo_start_xmit queues the frame
 * for the data thread s31r/data (a radio task, not on the radio CPU), which
 * calls esp_wifi_internal_tx(); the library copies the frame. Received frames
 * come through the callback registered with esp_wifi_internal_reg_rxcb() in
 * the library's Wi-Fi task; the frame is copied into an skb and queued, the
 * library's buffer goes back with esp_wifi_internal_free_rx_buffer() (in the
 * payload glue), and a threaded NAPI instance, also off the radio CPU,
 * passes the skbs to the stack with GRO. The Wi-Fi task and the radio
 * interrupts fill the radio CPU under traffic. Both directions are Ethernet
 * frames.
 * "cfg txforce 1" (carrier on, frames go to the library although not
 * associated) and "cfg rxinject N" (N synthetic ARP requests into the receive
 * function) exist to exercise the path without a network.
 *
 * Contexts and locking
 *
 *   cfg80211 calls (.scan and .abort_scan under the wiphy mutex, ndo_open and
 *   ndo_stop under rtnl) never call into the payload. They queue a command
 *   for one kernel thread, s31r/cfg, bound to the radio CPU, which runs each
 *   command as a radio task (s31k_run) with s31r_lock held, so it is also
 *   serialised with /proc/s31radio commands. open and stop wait for their
 *   command; scan returns at once.
 *   The command thread takes neither rtnl nor the wiphy mutex, so a caller
 *   holding one of them may wait for it.
 *   Frames arrive in the library's Wi-Fi task and are only copied into a list
 *   (spinlock, atomic allocation); the command thread gives them to cfg80211
 *   when the scan has ended.
 *   Station events are copied into a small ring in the Wi-Fi task and handled
 *   by the command thread before the next command; connect and disconnect
 *   are commands nobody waits for. The connection state (state, lib_active)
 *   belongs to the command thread alone. An event that arrives while a scan
 *   command runs waits for its end.
 *   esp_wifi_internal_tx() is called without s31r_lock (ESP-IDF calls it from
 *   the lwIP task while other tasks use the API), under tx_mutex, which the
 *   stop command takes to keep the data thread out of the library.
 *   Abort (abort_scan, or ndo_stop while a scan runs or is queued) sets a bit
 *   and wakes the command thread, which calls esp_wifi_scan_stop(), collects
 *   what was found and reports the scan as aborted before the stop command
 *   that follows it is run. A second scan request while one is pending is
 *   refused by cfg80211 itself (-EBUSY) and again here.
 */
#define pr_fmt(fmt) "s31radio: cfg80211: " fmt

#include <linux/completion.h>
#include <linux/ctype.h>
#include <linux/etherdevice.h>
#include <linux/if_arp.h>
#include <linux/if_vlan.h>
#include <linux/ieee80211.h>
#include <linux/hex.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/math.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/soc/espressif/esp32s31-radio.h>
#include <linux/spinlock.h>
#include <linux/thermal.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <net/cfg80211.h>
#include <net/sock.h>

#include "esp32s31-radio.h"

#define S31C_MAX_FRAMES		96	/* kept per scan, one per BSS and frame type */
#define S31C_MAX_FRAME_LEN	1024
#define S31C_MAX_REC		48
#define S31C_SCAN_TIMEOUT_MS	15000
#define S31C_CMD_TIMEOUT	(30 * HZ)
#define S31C_STYPE_PRESP	5
#define S31C_STYPE_BEACON	8

#define S31C_CONNECT_TIMEOUT	(20 * HZ)	/* no event from the library */
#define S31C_DISC_WAIT		(3 * HZ)	/* for the event after esp_wifi_disconnect */
#define S31C_TXQ_MAX		32
#define S31C_RXQ_MAX		256
#define S31C_TX_BATCH		8	/* frames handed to the library before they are freed */
#define S31C_TX_WAIT_US		500	/* between looks for a free transmit buffer */
#define S31C_TX_RETRIES		300	/* that many looks: 150 to 300 ms, then the frame is dropped */
#define S31C_TSQ_SHIFT		5	/* TCP may queue 1/32 s of data below itself */
#define S31C_MAX_ETH		(ETH_FRAME_LEN + VLAN_HLEN)
#define S31C_NR_EV		8
#define S31C_ESP_ERR_NO_MEM	0x101
#define S31C_TEST_SSID		"s31-no-such"

enum { S31C_OPEN, S31C_STOP, S31C_SCAN, S31C_CONNECT, S31C_DISCONNECT,
       S31C_EVENTS, S31C_WATCHDOG, S31C_SET_PS, S31C_GET_STA, S31C_SET_TXP,
       S31C_COOL_TXP, S31C_NEAR };
enum { S31C_F_ABORT };
enum { S31C_IDLE, S31C_CONNECTING, S31C_CONNECTED };

#define S31C_TXP_MAX	80	/* 20 dBm, what the wiphy's channels declare */
/*
 * Close to the access point the transmit power limit is capped (see
 * s31c_do_near): from a signal of S31C_NEAR_ON dBm up, until it falls to
 * S31C_NEAR_OFF, each for S31C_NEAR_COUNT readings S31C_NEAR_PERIOD apart.
 */
#define S31C_NEAR_ON		(-30)
#define S31C_NEAR_OFF		(-40)
#define S31C_NEAR_TXP		20	/* 5 dBm, 0.25 dBm units */
#define S31C_NEAR_COUNT		3
#define S31C_NEAR_PERIOD	(2 * HZ)

struct s31c_cmd {
	struct list_head node;
	int type;
	int ret;
	bool done, abandoned;
	bool nowait;			/* nobody waits: the thread frees it */
	u16 reason;			/* disconnect */
	struct s31w_conn_req conn;	/* connect */
	struct completion comp;
};

struct s31c_sta_ev {
	u8 connected;
	u8 bssid[ETH_ALEN];
	u8 channel;
	u8 reason;
	s8 rssi;
	u16 aid;
};

struct s31c_frame {
	struct list_head node;
	u8 bssid[ETH_ALEN];
	u8 type;
	u8 channel;
	s8 rssi;
	bool used;
	u16 len;
	u64 boottime_ns;
	u8 data[];
};

struct s31c {
	struct wiphy *wiphy;
	struct net_device *ndev;
	struct wireless_dev wdev;
	struct task_struct *thread;

	spinlock_t lock;		/* cmds, scan_req, cmd done/abandoned, conn_queued */
	struct list_head cmds;
	wait_queue_head_t wq;
	struct cfg80211_scan_request *scan_req;
	struct s31c_cmd scan_cmd;
	unsigned int conn_queued;	/* connect commands not yet carried out */
	unsigned long flags;
	bool up;
	bool ps_req;			/* power save asked for; under the wiphy mutex */
	bool ps;			/* what the library was last told */
	unsigned long ps_sets, ps_errs;

	spinlock_t frame_lock;		/* frames, collecting and the counters below */
	struct list_head frames;
	unsigned int nframes;
	bool collecting;
	unsigned int rx_beacon, rx_presp, rx_type8, rx_weaker, rx_dropped, rx_atomic;

	/* Station connection. state .. conn_deadline belong to the command thread. */
	int state;
	bool lib_active;		/* the library is connecting or connected */
	bool secure;			/* this attempt or connection uses WPA */
	bool local_disc;		/* a disconnect request is being carried out */
	u16 local_reason;
	struct s31w_conn_req conn;
	ktime_t conn_t0;
	unsigned long conn_deadline;
	spinlock_t ev_lock;		/* ev, ev_head, ev_tail, ev_lost */
	struct s31c_sta_ev ev[S31C_NR_EV];
	unsigned int ev_head, ev_tail, ev_lost;

	/* Data path. */
	bool connected;			/* frames may pass; read without a lock */
	bool tx_force;			/* test: pass frames to the library unassociated */
	bool join_ok;			/* "cfg join 1": any open network may be joined */
	bool tx_ok;			/* library started; under tx_mutex */
	struct mutex tx_mutex;		/* a call of esp_wifi_internal_tx */
	struct sk_buff_head txq, rxq;
	wait_queue_head_t data_wq;
	struct task_struct *data_thread;
	struct napi_struct napi;	/* threaded: receive processing in batches */
	unsigned int tx_batch, tsq_shift;
	u8 cur_bssid[ETH_ALEN];		/* while connected; command thread writes */
	int sta_rssi;			/* answer of S31C_GET_STA */
	int txp_req, txp_now;		/* transmit power limit, 0.25 dBm; 0: library default */
	bool near_en, near;		/* cap the limit close to the access point; capped now */
	u8 near_count;			/* readings in a row on the other side of the threshold */
	int near_rssi;			/* the last reading, dBm */
	unsigned long near_next, near_sets;
	bool near_kick;			/* a setting changed: look now */
	bool near_next_once;		/* command thread: one look is due whatever the state */
	u8 xtal_duty;			/* "cfg xtalduty": 0 leaves the PHY's calibration */
	struct thermal_cooling_device *cdev;
	unsigned long cool_state;	/* index into s31c_cool_txp; thermal core */
	bool cool_used;			/* a cooling state has lowered the limit before */
	bool thermal_off;		/* closed at the critical temperature, for good */
	unsigned long cool_sets;

	/* The key of "cfg psk", for the next connect request. */
	struct mutex key_lock;
	u8 key[S31W_KEY_MAX];
	u8 key_len;

	bool synth_only, verbose;
	/* totals since boot */
	unsigned long opens, stops, scans, scans_ok, scans_aborted, scans_failed;
	unsigned long bss_frames, bss_synth, frames_total, tx_dropped;
	unsigned long connects, conn_ok, conn_failed, conn_cancelled, conn_unsupported;
	unsigned long conn_locked, conn_watchdog, disconnects, disc_reported;
	unsigned long conn_wpa, conn_offload, conn_nokey, port_authorized;
	unsigned long ev_conn, ev_disc, ev_stale, conn_frames;
	unsigned int last_reason;
	unsigned long tx_queued, tx_sent, tx_err, tx_nomem, tx_stops, tx_purged, tx_batched;
	int tx_last_err;
	unsigned long rx_frames, rx_polls, rx_overrun, rx_not_connected, rx_bad, rx_nomem, rx_injected;
};

static struct s31c *s31c;

/* ---------------------------------------------------------- band, wiphy */

#define S31C_RATE(_rate, _flags) \
	{ .bitrate = (_rate), .hw_value = (_rate), .flags = (_flags) }

static struct ieee80211_rate s31c_rates[] = {
	S31C_RATE(10, 0),
	S31C_RATE(20, IEEE80211_RATE_SHORT_PREAMBLE),
	S31C_RATE(55, IEEE80211_RATE_SHORT_PREAMBLE),
	S31C_RATE(110, IEEE80211_RATE_SHORT_PREAMBLE),
	S31C_RATE(60, 0),
	S31C_RATE(90, 0),
	S31C_RATE(120, 0),
	S31C_RATE(180, 0),
	S31C_RATE(240, 0),
	S31C_RATE(360, 0),
	S31C_RATE(480, 0),
	S31C_RATE(540, 0),
};

/*
 * Channels 1 to 11 at 20 dBm: what the library's default country setting
 * ("01", start channel 1, 11 channels, 20 dBm; printed at every start) allows.
 * Channels 12 to 14 are not declared, so no regulatory domain can enable them.
 */
#define S31C_CHAN(_n) \
	{ .band = NL80211_BAND_2GHZ, .center_freq = 2407 + 5 * (_n), \
	  .hw_value = (_n), .max_power = 20 }

static struct ieee80211_channel s31c_channels[] = {
	S31C_CHAN(1), S31C_CHAN(2), S31C_CHAN(3), S31C_CHAN(4), S31C_CHAN(5),
	S31C_CHAN(6), S31C_CHAN(7), S31C_CHAN(8), S31C_CHAN(9), S31C_CHAN(10),
	S31C_CHAN(11),
};

static struct ieee80211_supported_band s31c_band_2ghz = {
	.band = NL80211_BAND_2GHZ,
	.channels = s31c_channels,
	.n_channels = ARRAY_SIZE(s31c_channels),
	.bitrates = s31c_rates,
	.n_bitrates = ARRAY_SIZE(s31c_rates),
	/* One spatial stream, 20 MHz. Descriptive only: nothing uses it yet. */
	.ht_cap = {
		.ht_supported = true,
		.mcs = {
			.rx_mask = { 0xff },
			.tx_params = IEEE80211_HT_MCS_TX_DEFINED,
		},
	},
};

/* --------------------------------------------------------------- frames */

/*
 * The library's "type" argument was 5 (probe response) for every frame on
 * the board, also in passive scans, where only beacons can arrive. A beacon
 * carries a TIM element and a probe response does not, so that decides.
 */
static bool s31c_is_beacon(const u8 *ie, size_t len)
{
	size_t pos = 0;

	while (pos + 2 <= len && pos + 2 + ie[pos + 1] <= len) {
		if (ie[pos] == WLAN_EID_TIM)
			return true;
		pos += 2 + ie[pos + 1];
	}
	return false;
}

static void s31c_scan_frame(u32 type_arg, const u8 *frame, u32 len, const u8 *sender,
			    int rssi, u32 channel, u64 tsf)
{
	struct s31c *c = s31c;
	struct s31c_frame *f, *old, *found = NULL;
	unsigned long flags;
	u32 type = type_arg;

	if (!c || !READ_ONCE(c->collecting))
		return;
	if ((type != S31C_STYPE_BEACON && type != S31C_STYPE_PRESP) ||
	    len < 12 || len > S31C_MAX_FRAME_LEN) {
		spin_lock_irqsave(&c->frame_lock, flags);
		c->rx_dropped++;
		spin_unlock_irqrestore(&c->frame_lock, flags);
		return;
	}
	type = s31c_is_beacon(frame + 12, len - 12) ? S31C_STYPE_BEACON : S31C_STYPE_PRESP;
	f = kmalloc(sizeof(*f) + len, GFP_ATOMIC);
	if (f) {
		ether_addr_copy(f->bssid, sender);
		f->type = type;
		f->channel = channel;
		f->rssi = rssi;
		f->used = false;
		f->len = len;
		f->boottime_ns = ktime_get_boottime_ns();
		memcpy(f->data, frame, len);
	}

	spin_lock_irqsave(&c->frame_lock, flags);
	if (in_interrupt() || irqs_disabled())
		c->rx_atomic++;
	if (type_arg == S31C_STYPE_BEACON)
		c->rx_type8++;
	if (type == S31C_STYPE_BEACON)
		c->rx_beacon++;
	else
		c->rx_presp++;
	if (!f || !c->collecting) {
		c->rx_dropped++;
		goto drop;
	}
	list_for_each_entry(old, &c->frames, node)
		if (old->type == type && ether_addr_equal(old->bssid, sender)) {
			found = old;
			break;
		}
	if (found) {
		/* One per BSS and type: the strongest, which is the on-channel one. */
		if (found->rssi > f->rssi) {
			c->rx_weaker++;
			goto drop;
		}
		list_replace(&found->node, &f->node);
		spin_unlock_irqrestore(&c->frame_lock, flags);
		kfree(found);
		return;
	}
	if (c->nframes >= S31C_MAX_FRAMES) {
		c->rx_dropped++;
		goto drop;
	}
	list_add_tail(&f->node, &c->frames);
	c->nframes++;
	spin_unlock_irqrestore(&c->frame_lock, flags);
	return;
drop:
	spin_unlock_irqrestore(&c->frame_lock, flags);
	kfree(f);
}

/* Length of the well-formed part of an information element string. */
static size_t s31c_ie_len(const u8 *ie, size_t len, int *ds_channel)
{
	size_t pos = 0;

	*ds_channel = 0;
	while (pos + 2 <= len && pos + 2 + ie[pos + 1] <= len) {
		if (ie[pos] == WLAN_EID_DS_PARAMS && ie[pos + 1] == 1)
			*ds_channel = ie[pos + 2];
		pos += 2 + ie[pos + 1];
	}
	return pos;
}

static struct ieee80211_channel *s31c_chan(struct s31c *c, int n)
{
	if (n < 1 || n > 14)
		return NULL;
	return ieee80211_get_channel(c->wiphy,
				     ieee80211_channel_to_frequency(n, NL80211_BAND_2GHZ));
}

struct s31c_scan_stat {
	int frames, bss_frames, malformed, off_channel, no_channel, ds_differs;
	int records, total, synth, rec_with_frame, max_rssi_delta, chan_differs;
};

static void s31c_inform_frame(struct s31c *c, struct s31c_frame *f, struct s31c_scan_stat *st)
{
	struct cfg80211_inform_bss data = { };
	struct cfg80211_bss *bss;
	const u8 *ie = f->data + 12;
	size_t ielen;
	int ds;

	ielen = s31c_ie_len(ie, f->len - 12, &ds);
	if (ielen != f->len - 12)
		st->malformed++;
	if (ds && ds != f->channel)
		st->ds_differs++;
	data.chan = s31c_chan(c, f->channel);
	if (!data.chan && ds)
		data.chan = s31c_chan(c, ds);
	if (!data.chan || (data.chan->flags & IEEE80211_CHAN_DISABLED)) {
		st->no_channel++;
		return;
	}
	data.signal = f->rssi * 100;
	data.boottime_ns = f->boottime_ns;
	bss = cfg80211_inform_bss_data(c->wiphy, &data,
				       f->type == S31C_STYPE_BEACON ?
				       CFG80211_BSS_FTYPE_BEACON : CFG80211_BSS_FTYPE_PRESP,
				       f->bssid, get_unaligned_le64(f->data),
				       get_unaligned_le16(f->data + 10),
				       get_unaligned_le16(f->data + 8), ie, ielen, GFP_KERNEL);
	if (bss) {
		cfg80211_put_bss(c->wiphy, bss);
		f->used = true;
	}
}

/* ------------------------------------- BSS synthesised from a scan record */

static const u8 s31c_oui_rsn[3] = { 0x00, 0x0f, 0xac };
static const u8 s31c_oui_wpa[3] = { 0x00, 0x50, 0xf2 };

static u8 *s31c_put_suite(u8 *p, const u8 *oui, u8 type)
{
	memcpy(p, oui, 3);
	p[3] = type;
	return p + 4;
}

/* wifi_cipher_type_t to cipher suite selector types; returns how many. */
static int s31c_ciphers(u8 cipher, u8 *out)
{
	/* WEP40, WEP104, TKIP, CCMP, (both), -, -, GCMP, GCMP-256 */
	static const u8 suite[] = { 0, 1, 5, 2, 4, 0, 0, 0, 8, 9 };

	if (cipher == 5) {
		out[0] = 4;	/* CCMP and TKIP */
		out[1] = 2;
		return 2;
	}
	/* None given or one we do not map: assume CCMP. */
	out[0] = cipher < ARRAY_SIZE(suite) && suite[cipher] ? suite[cipher] : 4;
	return 1;
}

/* RSN element (wpa false) or WPA vendor element body for an authentication mode. */
static u8 *s31c_put_rsn(u8 *p, const struct s31w_rec *r, bool wpa,
			const u8 *akm, int nakm, u16 caps)
{
	const u8 *oui = wpa ? s31c_oui_wpa : s31c_oui_rsn;
	u8 suites[2], *len, *start;
	int n, i;

	*p++ = wpa ? WLAN_EID_VENDOR_SPECIFIC : WLAN_EID_RSN;
	len = p++;
	start = p;
	if (wpa)
		p = s31c_put_suite(p, s31c_oui_wpa, 1);
	put_unaligned_le16(1, p);
	p += 2;
	n = s31c_ciphers(r->group, suites);
	/* The group cipher of a mixed network is the weaker one. */
	p = s31c_put_suite(p, oui, suites[n - 1]);
	n = s31c_ciphers(r->pairwise, suites);
	if (wpa && n == 1 && suites[0] == 4 && r->pairwise != 4)
		suites[0] = 2;
	put_unaligned_le16(n, p);
	p += 2;
	for (i = 0; i < n; i++)
		p = s31c_put_suite(p, oui, suites[i]);
	put_unaligned_le16(nakm, p);
	p += 2;
	for (i = 0; i < nakm; i++)
		p = s31c_put_suite(p, oui, akm[i]);
	if (!wpa) {
		put_unaligned_le16(caps, p);
		p += 2;
	}
	*len = p - start;
	return p;
}

/*
 * What a wifi_ap_record_t can say about a BSS, as information elements.
 * Real: name, channel, secondary channel offset, which PHY generations the
 * BSS announced, authentication mode and ciphers as the library parsed them.
 * Invented: the rate sets (the usual ones for 11b and 11g), every HT
 * capability bit, the RSN capability field, the beacon interval (100) and the
 * timestamp (0). Lost: HE, WPS, country, load, vendor elements, anything else.
 */
static size_t s31c_synth_ies(const struct s31w_rec *r, u8 *buf, u16 *capability)
{
	static const u8 rates_b[] = { 0x82, 0x84, 0x8b, 0x96 };
	static const u8 rates_g[] = { 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c };
	static const u8 psk[] = { 2 }, eap[] = { 1 }, sae[] = { 8 }, owe[] = { 18 };
	static const u8 psk_sae[] = { 2, 8 }, eap_sha[] = { 1, 5 }, eap192[] = { 12 };
	u8 rates[12], *p = buf;
	int n = 0;

	*capability = WLAN_CAPABILITY_ESS;
	if (r->authmode != 0)
		*capability |= WLAN_CAPABILITY_PRIVACY;

	*p++ = WLAN_EID_SSID;
	*p++ = r->ssid_len;
	memcpy(p, r->ssid, r->ssid_len);
	p += r->ssid_len;

	if ((r->phy & BIT(0)) || !(r->phy & BIT(1))) {
		memcpy(rates, rates_b, sizeof(rates_b));
		n = sizeof(rates_b);
	}
	if (r->phy & BIT(1)) {
		memcpy(rates + n, rates_g, sizeof(rates_g));
		n += sizeof(rates_g);
	}
	*p++ = WLAN_EID_SUPP_RATES;
	*p++ = min(n, 8);
	memcpy(p, rates, min(n, 8));
	p += min(n, 8);

	*p++ = WLAN_EID_DS_PARAMS;
	*p++ = 1;
	*p++ = r->channel;

	if (n > 8) {
		*p++ = WLAN_EID_EXT_SUPP_RATES;
		*p++ = n - 8;
		memcpy(p, rates + 8, n - 8);
		p += n - 8;
	}

	switch (r->authmode) {
	case 0:		/* open */
	case 1:		/* WEP: privacy bit only */
		break;
	case 2:		/* WPA-PSK */
		p = s31c_put_rsn(p, r, true, psk, 1, 0);
		break;
	case 3:		/* WPA2-PSK */
		p = s31c_put_rsn(p, r, false, psk, 1, 0);
		break;
	case 4:		/* WPA and WPA2 PSK */
		p = s31c_put_rsn(p, r, false, psk, 1, 0);
		p = s31c_put_rsn(p, r, true, psk, 1, 0);
		break;
	case 5:		/* WPA2 enterprise */
		p = s31c_put_rsn(p, r, false, eap, 1, 0);
		break;
	case 6:		/* WPA3-PSK: SAE, management frame protection required */
		p = s31c_put_rsn(p, r, false, sae, 1, 0x00c0);
		break;
	case 7:		/* WPA2 and WPA3 PSK */
		p = s31c_put_rsn(p, r, false, psk_sae, 2, 0x0080);
		break;
	case 9:		/* OWE */
		p = s31c_put_rsn(p, r, false, owe, 1, 0x00c0);
		break;
	case 10:	/* WPA3 enterprise 192 bit */
		p = s31c_put_rsn(p, r, false, eap192, 1, 0x00c0);
		break;
	case 14:	/* WPA3 enterprise */
		p = s31c_put_rsn(p, r, false, eap_sha + 1, 1, 0x00c0);
		break;
	case 15:	/* WPA2 and WPA3 enterprise */
		p = s31c_put_rsn(p, r, false, eap_sha, 2, 0x0080);
		break;
	case 16:	/* WPA enterprise */
		p = s31c_put_rsn(p, r, true, eap, 1, 0);
		break;
	default:	/* WAPI, DPP, unknown: privacy bit only */
		break;
	}

	if (r->phy & BIT(2)) {
		*p++ = WLAN_EID_HT_CAPABILITY;
		*p++ = 26;
		memset(p, 0, 26);
		if (r->second)
			p[0] = IEEE80211_HT_CAP_SUP_WIDTH_20_40;
		p[3] = 0xff;	/* MCS 0 to 7 */
		p += 26;
		*p++ = WLAN_EID_HT_OPERATION;
		*p++ = 22;
		memset(p, 0, 22);
		p[0] = r->channel;
		if (r->second == 1)
			p[1] = IEEE80211_HT_PARAM_CHA_SEC_ABOVE | IEEE80211_HT_PARAM_CHAN_WIDTH_ANY;
		else if (r->second == 2)
			p[1] = IEEE80211_HT_PARAM_CHA_SEC_BELOW | IEEE80211_HT_PARAM_CHAN_WIDTH_ANY;
		p += 22;
	}
	return p - buf;
}

static void s31c_inform_record(struct s31c *c, const struct s31w_rec *r,
			       struct s31c_scan_stat *st)
{
	struct cfg80211_inform_bss data = { };
	struct cfg80211_bss *bss;
	u8 ies[256];	/* at most 34 + 10 + 3 + 6 + 30 + 32 + 28 + 24 */
	u16 capability;
	size_t len;

	data.chan = s31c_chan(c, r->channel);
	if (!data.chan || (data.chan->flags & IEEE80211_CHAN_DISABLED)) {
		st->no_channel++;
		return;
	}
	data.signal = r->rssi * 100;
	len = s31c_synth_ies(r, ies, &capability);
	bss = cfg80211_inform_bss_data(c->wiphy, &data, CFG80211_BSS_FTYPE_UNKNOWN,
				       r->bssid, 0, capability, 100, ies, len, GFP_KERNEL);
	if (bss) {
		cfg80211_put_bss(c->wiphy, bss);
		st->synth++;
	}
}

/* ------------------------------------------------ commands (radio task) */

static void s31c_scan_finish(struct s31c *c, bool aborted)
{
	struct cfg80211_scan_info info = { .aborted = aborted };
	struct cfg80211_scan_request *req;
	unsigned long flags;

	spin_lock_irqsave(&c->lock, flags);
	req = c->scan_req;
	c->scan_req = NULL;
	spin_unlock_irqrestore(&c->lock, flags);
	if (req)
		cfg80211_scan_done(req, &info);
}

static void s31c_do_scan(struct s31c *c)
{
	struct cfg80211_scan_request *req = c->scan_req;
	struct s31w_scan_req sreq = { };
	struct s31c_scan_stat st = { };
	struct s31c_frame *f, *tmp;
	struct s31w_rec *rec;
	unsigned int beacons, presps, type8, weaker, dropped, atomic;
	bool aborted = false, started = false;
	unsigned long flags;
	ktime_t t0 = ktime_get();
	u32 sram, peak, km;
	LIST_HEAD(frames);
	int r, i, n, ev = 0;

	c->scans++;
	if (!req)
		return;
	/* The library refuses a scan while it connects, and the frame list is in use. */
	if (!s31r_wifi_started || test_bit(S31C_F_ABORT, &c->flags) ||
	    c->state == S31C_CONNECTING) {
		c->scans_aborted++;
		s31c_scan_finish(c, true);
		return;
	}

	/* What the request asks for, as far as esp_wifi_scan_start can do it. */
	if (!req->n_ssids) {
		sreq.passive = 1;
	} else if (req->ssids[0].ssid_len) {
		memcpy(sreq.ssid, req->ssids[0].ssid,
		       min_t(size_t, req->ssids[0].ssid_len, 32));
	}
	for (i = 0; i < req->n_channels; i++)
		if (req->channels[i]->band == NL80211_BAND_2GHZ &&
		    req->channels[i]->hw_value >= 1 && req->channels[i]->hw_value <= 14)
			sreq.chan_bitmap |= BIT(req->channels[i]->hw_value);
	/* Every channel we have: let the library take its own list. */
	if (req->n_channels == ARRAY_SIZE(s31c_channels))
		sreq.chan_bitmap = 0;
	sreq.frames = !c->synth_only;

	spin_lock_irqsave(&c->frame_lock, flags);
	c->rx_beacon = c->rx_presp = c->rx_type8 = 0;
	c->rx_weaker = c->rx_dropped = c->rx_atomic = 0;
	c->collecting = sreq.frames;
	spin_unlock_irqrestore(&c->frame_lock, flags);

	s31k_event_clear(S31R_EVENT_SCAN_DONE);
	r = s31w_scan_begin(&sreq);
	if (r) {
		pr_info("scan %lu: esp_wifi_scan_start failed, 0x%x\n", c->scans, r);
		aborted = true;
	} else {
		started = true;
		ev = s31k_wait_event_or(S31R_EVENT_SCAN_DONE, &c->flags, S31C_F_ABORT,
					S31C_SCAN_TIMEOUT_MS);
		if (ev) {
			/* Abort asked for (1) or no completion event (-ETIMEDOUT). */
			aborted = true;
			s31w_scan_stop();
			if (s31k_wait_event(S31R_EVENT_SCAN_DONE, 3000))
				pr_warn("scan %lu: no WIFI_EVENT_SCAN_DONE after esp_wifi_scan_stop\n",
					c->scans);
		} else if (s31k_event_word(S31R_EVENT_SCAN_DONE)) {
			aborted = true;		/* the library reports failure */
		}
	}

	spin_lock_irqsave(&c->frame_lock, flags);
	c->collecting = false;
	list_splice_init(&c->frames, &frames);
	c->nframes = 0;
	beacons = c->rx_beacon;
	presps = c->rx_presp;
	type8 = c->rx_type8;
	weaker = c->rx_weaker;
	dropped = c->rx_dropped;
	atomic = c->rx_atomic;
	spin_unlock_irqrestore(&c->frame_lock, flags);
	if (sreq.frames)
		s31w_scan_end();

	list_for_each_entry(f, &frames, node) {
		st.frames++;
		s31c_inform_frame(c, f, &st);
	}

	/* Always read the records: that is what frees the library's list. */
	rec = kcalloc(S31C_MAX_REC, sizeof(*rec), GFP_KERNEL);
	n = (rec && started) ? s31w_scan_records(rec, S31C_MAX_REC, &st.total) : 0;
	if (n < 0) {
		pr_info("scan %lu: reading the scan records failed, 0x%x\n", c->scans, -n);
		n = 0;
	}
	st.records = n;
	for (i = 0; i < n; i++) {
		bool seen = false;

		list_for_each_entry(f, &frames, node) {
			int d;

			if (!f->used || !ether_addr_equal(f->bssid, rec[i].bssid))
				continue;
			seen = true;
			d = abs(f->rssi - rec[i].rssi);
			if (d > st.max_rssi_delta)
				st.max_rssi_delta = d;
			if (f->channel != rec[i].channel)
				st.chan_differs++;
		}
		if (seen)
			st.rec_with_frame++;
		else
			s31c_inform_record(c, &rec[i], &st);
		if (c->verbose)
			pr_info("scan %lu: record %2d channel %2u rssi %4d auth %u cipher %u/%u phy %02x ssid_len %u %s\n",
				c->scans, i + 1, rec[i].channel, rec[i].rssi, rec[i].authmode,
				rec[i].pairwise, rec[i].group, rec[i].phy, rec[i].ssid_len,
				seen ? "frame" : "synthesised");
	}
	kfree(rec);

	/* Distinct stations among the frames that cfg80211 took. */
	list_for_each_entry(f, &frames, node) {
		struct s31c_frame *g;
		bool first = true;

		if (!f->used)
			continue;
		list_for_each_entry(g, &frames, node) {
			if (g == f)
				break;
			if (g->used && ether_addr_equal(g->bssid, f->bssid)) {
				first = false;
				break;
			}
		}
		if (first)
			st.bss_frames++;
		if (c->verbose)
			pr_info("scan %lu: frame %s channel %2u rssi %4d len %4u cap %04x interval %u\n",
				c->scans, f->type == S31C_STYPE_BEACON ? "beacon" : "presp ",
				f->channel, f->rssi, f->len, get_unaligned_le16(f->data + 10),
				get_unaligned_le16(f->data + 8));
	}
	list_for_each_entry_safe(f, tmp, &frames, node)
		kfree(f);

	c->frames_total += beacons + presps;
	c->bss_frames += st.bss_frames;
	c->bss_synth += st.synth;
	if (aborted)
		c->scans_aborted++;
	else
		c->scans_ok++;
	if (!started)
		c->scans_failed++;
	s31k_mem(&sram, &peak, &km);
	pr_info("scan %lu: %s after %lld ms (%s, channels %s): frames %u beacon %u presp (%u called beacon by the library), kept %d (%u weaker, %u dropped, %u in atomic context), bss from frames %d, malformed %d, ds channel differs %d, no channel %d\n",
		c->scans, aborted ? "ABORTED" : "done", ktime_ms_delta(ktime_get(), t0),
		sreq.passive ? "passive" : sreq.ssid[0] ? "directed" : "active",
		sreq.chan_bitmap ? "listed" : "all", beacons, presps, type8, st.frames, weaker,
		dropped, atomic, st.bss_frames, st.malformed, st.ds_differs, st.no_channel);
	pr_info("scan %lu: records %d of %d, %d also seen as frames (rssi differs by at most %d, channel differs %d), %d synthesised; sram used %u peak %u, kmalloc fallback %u\n",
		c->scans, st.records, st.total, st.rec_with_frame, st.max_rssi_delta,
		st.chan_differs, st.synth, sram, peak, km);

	s31c_scan_finish(c, aborted);
}

/* ------------------------------------------- station connection (stage 4) */

static bool s31c_ev_pending(struct s31c *c)
{
	return READ_ONCE(c->ev_head) != READ_ONCE(c->ev_tail);
}

/* From the library's Wi-Fi task, through the payload's event hook. */
static void s31c_sta_event(u32 connected, const u8 *bssid, u32 channel, u32 reason,
			   int rssi, u32 aid)
{
	struct s31c *c = s31c;
	struct s31c_sta_ev *ev;
	unsigned long flags;

	if (!c)
		return;
	spin_lock_irqsave(&c->ev_lock, flags);
	if (c->ev_head - c->ev_tail >= S31C_NR_EV) {
		c->ev_lost++;
	} else {
		ev = &c->ev[c->ev_head % S31C_NR_EV];
		ev->connected = connected;
		ether_addr_copy(ev->bssid, bssid);
		ev->channel = channel;
		ev->reason = reason;
		ev->rssi = rssi;
		ev->aid = aid;
		WRITE_ONCE(c->ev_head, c->ev_head + 1);
	}
	spin_unlock_irqrestore(&c->ev_lock, flags);
	wake_up(&c->wq);
}

static bool s31c_ev_get(struct s31c *c, struct s31c_sta_ev *ev)
{
	unsigned long flags;
	bool got = false;

	spin_lock_irqsave(&c->ev_lock, flags);
	if (c->ev_head != c->ev_tail) {
		*ev = c->ev[c->ev_tail % S31C_NR_EV];
		WRITE_ONCE(c->ev_tail, c->ev_tail + 1);
		got = true;
	}
	spin_unlock_irqrestore(&c->ev_lock, flags);
	return got;
}

/*
 * End the frame collection of a connection attempt. What the library heard
 * while it looked for the network goes to cfg80211, so that the BSS it
 * connected to is known there.
 */
static int s31c_conn_frames(struct s31c *c, bool inform)
{
	struct s31c_scan_stat st = { };
	struct s31c_frame *f, *tmp;
	unsigned long flags;
	LIST_HEAD(frames);
	bool was;
	int n = 0;

	spin_lock_irqsave(&c->frame_lock, flags);
	was = c->collecting;
	c->collecting = false;
	list_splice_init(&c->frames, &frames);
	c->nframes = 0;
	spin_unlock_irqrestore(&c->frame_lock, flags);
	if (was && s31r_wifi_started)
		s31w_scan_end();
	list_for_each_entry_safe(f, tmp, &frames, node) {
		n++;
		if (inform)
			s31c_inform_frame(c, f, &st);
		kfree(f);
	}
	c->conn_frames += n;
	c->frames_total += n;
	return n;
}

/* Carrier off, nothing more goes to or comes from the library. */
static void s31c_link_down(struct s31c *c)
{
	struct sk_buff *skb;

	WRITE_ONCE(c->connected, false);
	if (!c->tx_force)
		netif_carrier_off(c->ndev);
	while ((skb = skb_dequeue(&c->txq)) != NULL) {
		c->tx_purged++;
		c->ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
	}
	netif_wake_queue(c->ndev);
}

static const char *s31c_reason_name(unsigned int reason)
{
	switch (reason) {
	case 2:		return "AUTH_EXPIRE";
	case 3:		return "AUTH_LEAVE";
	case 4:		return "DISASSOC_DUE_TO_INACTIVITY";
	case 5:		return "ASSOC_TOOMANY";
	case 8:		return "ASSOC_LEAVE";
	case 14:	return "MIC_FAILURE";
	case 15:	return "4WAY_HANDSHAKE_TIMEOUT";
	case 16:	return "GROUP_KEY_UPDATE_TIMEOUT";
	case 17:	return "IE_IN_4WAY_DIFFERS";
	case 200:	return "BEACON_TIMEOUT";
	case 201:	return "NO_AP_FOUND";
	case 202:	return "AUTH_FAIL";
	case 203:	return "ASSOC_FAIL";
	case 204:	return "HANDSHAKE_TIMEOUT";
	case 205:	return "CONNECTION_FAIL";
	case 206:	return "AP_TSF_RESET";
	case 207:	return "ROAMING";
	case 208:	return "ASSOC_COMEBACK_TIME_TOO_LONG";
	case 209:	return "SA_QUERY_TIMEOUT";
	case 210:	return "NO_AP_FOUND_W_COMPATIBLE_SECURITY";
	case 211:	return "NO_AP_FOUND_IN_AUTHMODE_THRESHOLD";
	case 212:	return "NO_AP_FOUND_IN_RSSI_THRESHOLD";
	}
	return reason < 200 ? "802.11 reason code" : "?";
}

/*
 * A connection attempt ended without an association: wifi_err_reason_t of
 * WIFI_EVENT_STA_DISCONNECTED to what cfg80211 can say.
 *
 *   201, 210, 211, 212 (no access point, or none that fits)
 *                           connect timeout, NL80211_TIMEOUT_SCAN
 *   2 (authentication expired)  connect timeout, NL80211_TIMEOUT_AUTH
 *   4 (association expired)     connect timeout, NL80211_TIMEOUT_ASSOC
 *   5 (too many stations)       status 17, AP unable to handle new stations
 *   everything else             status 1, unspecified failure. That includes
 *                               15 and 204, the handshake timeouts a wrong
 *                               passphrase ends in, and 202.
 *
 * The reason code itself is not a status code and cannot be passed on; it is
 * in the kernel log line.
 */
static const char *s31c_connect_failed(struct s31c *c, const u8 *bssid, unsigned int reason)
{
	const u8 *addr = bssid && is_valid_ether_addr(bssid) ? bssid : NULL;

	switch (reason) {
	case 201:
	case 210:
	case 211:
	case 212:
		cfg80211_connect_timeout(c->ndev, addr, NULL, 0, GFP_KERNEL,
					 NL80211_TIMEOUT_SCAN);
		return "connect timeout, NL80211_TIMEOUT_SCAN";
	case 2:
		cfg80211_connect_timeout(c->ndev, addr, NULL, 0, GFP_KERNEL,
					 NL80211_TIMEOUT_AUTH);
		return "connect timeout, NL80211_TIMEOUT_AUTH";
	case 4:
		cfg80211_connect_timeout(c->ndev, addr, NULL, 0, GFP_KERNEL,
					 NL80211_TIMEOUT_ASSOC);
		return "connect timeout, NL80211_TIMEOUT_ASSOC";
	case 5:
		cfg80211_connect_result(c->ndev, addr, NULL, 0, NULL, 0,
					WLAN_STATUS_AP_UNABLE_TO_HANDLE_NEW_STA, GFP_KERNEL);
		return "status 17";
	}
	cfg80211_connect_result(c->ndev, addr, NULL, 0, NULL, 0,
				WLAN_STATUS_UNSPECIFIED_FAILURE, GFP_KERNEL);
	return "status 1";
}

/*
 * The association ended: wifi_err_reason_t to an 802.11 reason code. Values
 * below 200 are 802.11 reason codes already; 200 and up are ESP-IDF's own
 * and mean that the station gave up by itself.
 */
static u16 s31c_reason(unsigned int reason, bool *local)
{
	*local = reason >= 200;
	if (reason < 200)
		return reason ? reason : WLAN_REASON_UNSPECIFIED;
	if (reason == 200)	/* beacon timeout */
		return WLAN_REASON_DISASSOC_DUE_TO_INACTIVITY;
	return WLAN_REASON_UNSPECIFIED;
}

static void s31c_on_connected(struct s31c *c, const struct s31c_sta_ev *ev)
{
	struct s31c_scan_stat st = { };
	struct cfg80211_bss *bss;
	struct s31w_rec rec;
	const char *src = "the search";
	u32 hook[S31W_CONN_STAT_WORDS];
	int r, n;

	c->ev_conn++;
	if (c->state != S31C_CONNECTING) {
		/* Nobody asked for this association (any more): end it. */
		c->ev_stale++;
		c->lib_active = true;
		pr_warn("connected event in state %d, disconnecting\n", c->state);
		s31w_disconnect();
		return;
	}
	n = s31c_conn_frames(c, true);
	ether_addr_copy(c->cur_bssid, ev->bssid);
	r = s31w_rx_enable(1);
	if (r)
		pr_warn("esp_wifi_internal_reg_rxcb failed, 0x%x\n", r);

	/* cfg80211 must know the BSS before it is told about the connection. */
	bss = cfg80211_get_bss(c->wiphy, NULL, ev->bssid, c->conn.ssid, c->conn.ssid_len,
			       IEEE80211_BSS_TYPE_ESS, IEEE80211_PRIVACY_ANY);
	if (!bss) {
		r = s31w_ap_info(&rec);
		if (!r) {
			s31c_inform_record(c, &rec, &st);
			src = "the station's access point record (synthesised)";
		}
		bss = cfg80211_get_bss(c->wiphy, NULL, ev->bssid, c->conn.ssid,
				       c->conn.ssid_len, IEEE80211_BSS_TYPE_ESS,
				       IEEE80211_PRIVACY_ANY);
	}
	if (!bss) {
		pr_err("connected, but the BSS cannot be described to cfg80211 (ap info 0x%x): disconnecting\n",
		       r);
		c->state = S31C_IDLE;
		c->conn_failed++;
		s31w_disconnect();
		cfg80211_connect_result(c->ndev, ev->bssid, NULL, 0, NULL, 0,
					WLAN_STATUS_UNSPECIFIED_FAILURE, GFP_KERNEL);
		return;
	}
	/* Takes over the reference to bss. */
	cfg80211_connect_bss(c->ndev, ev->bssid, bss, NULL, 0, NULL, 0, WLAN_STATUS_SUCCESS,
			     GFP_KERNEL, NL80211_TIMEOUT_UNSPECIFIED);
	/*
	 * With WPA the library reports the connection when the supplicant in
	 * the payload has finished the 4-way handshake and installed the keys.
	 */
	if (c->secure) {
		cfg80211_port_authorized(c->ndev, ev->bssid, NULL, 0, GFP_KERNEL);
		c->port_authorized++;
	}
	c->state = S31C_CONNECTED;
	c->conn_ok++;
	WRITE_ONCE(c->connected, true);
	netif_carrier_on(c->ndev);
	netif_wake_queue(c->ndev);
	s31w_conn_stat(hook);
	pr_info("connected after %lld ms: channel %u, association id %u, %d frames heard, bss from %s, security %s\n",
		ktime_ms_delta(ktime_get(), c->conn_t0), ev->channel, ev->aid, n, src,
		c->secure ? "WPA, port authorized" : "none");
	pr_info("connected: supplicant totals: EAPOL-Key frames received %u, sent %u, keys installed %u, handshakes completed %u\n",
		hook[4], hook[5], hook[6], hook[7]);
}

static void s31c_on_disconnected(struct s31c *c, const struct s31c_sta_ev *ev)
{
	const char *how;
	u32 hook[S31W_CONN_STAT_WORDS];
	bool local;
	u16 reason;
	int n;

	c->ev_disc++;
	c->last_reason = ev->reason;
	c->lib_active = false;
	switch (c->state) {
	case S31C_CONNECTING:
		n = s31c_conn_frames(c, true);
		c->state = S31C_IDLE;
		c->conn_failed++;
		how = s31c_connect_failed(c, ev->bssid, ev->reason);
		s31w_conn_stat(hook);
		pr_info("connect failed after %lld ms: reason %u (%s), reported to cfg80211 as %s; %d frames heard; wpa_sta_connect hook calls %u, refused %u\n",
			ktime_ms_delta(ktime_get(), c->conn_t0), ev->reason,
			s31c_reason_name(ev->reason), how, n, hook[0], hook[1]);
		if (c->secure && (hook[0] != hook[1] || c->verbose))
			pr_info("connect failed: security WPA; supplicant totals: EAPOL-Key frames received %u, sent %u, keys installed %u, handshakes completed %u%s\n",
				hook[4], hook[5], hook[6], hook[7],
				ev->reason == 15 || ev->reason == 204 ?
				"; a handshake timeout usually means a wrong passphrase" : "");
		break;
	case S31C_CONNECTED:
		s31c_link_down(c);
		c->state = S31C_IDLE;
		reason = s31c_reason(ev->reason, &local);
		if (c->local_disc) {
			reason = c->local_reason;
			local = true;
		}
		c->disc_reported++;
		cfg80211_disconnected(c->ndev, reason, NULL, 0, local, GFP_KERNEL);
		pr_info("disconnected: reason %u (%s), signal %d dBm, reported to cfg80211 as reason %u, %s\n",
			ev->reason, s31c_reason_name(ev->reason), ev->rssi, reason,
			local ? "locally generated" : "from the access point");
		break;
	default:
		c->ev_stale++;
		pr_info("disconnected event with no connection (reason %u, %s): ignored\n",
			ev->reason, s31c_reason_name(ev->reason));
		break;
	}
}

static void s31c_do_events(struct s31c *c)
{
	struct s31c_sta_ev ev;

	while (s31c_ev_get(c, &ev)) {
		if (ev.connected)
			s31c_on_connected(c, &ev);
		else
			s31c_on_disconnected(c, &ev);
	}
}

/* Tell the library to stop connecting or to leave, and take its event. */
static void s31c_lib_disconnect(struct s31c *c)
{
	int r = s31w_disconnect();

	if (r)
		pr_info("esp_wifi_disconnect failed, 0x%x\n", r);
	if (c->lib_active && !r)
		wait_event_timeout(c->wq, s31c_ev_pending(c), S31C_DISC_WAIT);
	s31c_do_events(c);
	c->lib_active = false;
}

static void s31c_do_connect(struct s31c *c, struct s31c_cmd *cmd)
{
	unsigned long flags;
	int r;

	c->connects++;
	s31c_do_events(c);
	if (c->lib_active || c->state != S31C_IDLE) {
		/* Cannot happen through cfg80211; never start a second attempt on top. */
		pr_warn("connect in state %d, library %s: ending that first\n", c->state,
			c->lib_active ? "active" : "idle");
		if (c->state == S31C_CONNECTING) {
			s31c_conn_frames(c, false);
			c->state = S31C_IDLE;
		}
		s31c_lib_disconnect(c);
	}
	if (!s31r_wifi_started || c->state != S31C_IDLE) {
		memzero_explicit(cmd->conn.key, sizeof(cmd->conn.key));
		c->conn_failed++;
		cfg80211_connect_result(c->ndev, NULL, NULL, 0, NULL, 0,
					WLAN_STATUS_UNSPECIFIED_FAILURE, GFP_KERNEL);
		return;
	}

	c->conn = cmd->conn;
	memzero_explicit(cmd->conn.key, sizeof(cmd->conn.key));
	c->conn.frames = !c->synth_only;
	c->secure = c->conn.auth != S31W_AUTH_OPEN;
	c->local_disc = false;
	spin_lock_irqsave(&c->frame_lock, flags);
	c->rx_beacon = c->rx_presp = c->rx_type8 = 0;
	c->rx_weaker = c->rx_dropped = c->rx_atomic = 0;
	c->collecting = c->conn.frames;
	spin_unlock_irqrestore(&c->frame_lock, flags);

	c->state = S31C_CONNECTING;
	c->conn_t0 = ktime_get();
	c->conn_deadline = jiffies + S31C_CONNECT_TIMEOUT;
	r = s31w_connect(&c->conn);
	/* The payload has the key now (in the library's station profile). */
	memzero_explicit(c->conn.key, sizeof(c->conn.key));
	c->conn.key_len = 0;
	if (r) {
		pr_info("connect: the library refused, 0x%x\n", r);
		s31c_conn_frames(c, false);
		c->state = S31C_IDLE;
		c->conn_failed++;
		cfg80211_connect_result(c->ndev, NULL, NULL, 0, NULL, 0,
					WLAN_STATUS_UNSPECIFIED_FAILURE, GFP_KERNEL);
		return;
	}
	c->lib_active = true;
	if (c->verbose)
		pr_info("connect: started, ssid_len %u, bssid %s, channel hint %u, security %s, join %s\n",
			c->conn.ssid_len, c->conn.bssid_set ? "given" : "any", c->conn.channel,
			c->conn.auth == S31W_AUTH_OPEN ? "open" :
			c->conn.auth == S31W_AUTH_WPA_PSK ? "WPA or WPA2 PSK" : "WPA2-PSK",
			c->conn.join ? "allowed" : "locked");
}

static void s31c_do_disconnect(struct s31c *c, struct s31c_cmd *cmd)
{
	c->disconnects++;
	s31c_do_events(c);
	if (c->state == S31C_CONNECTING) {
		/* cfg80211 has given the attempt up by itself: nothing to report. */
		s31c_conn_frames(c, false);
		c->state = S31C_IDLE;
		c->conn_cancelled++;
	} else if (c->state == S31C_CONNECTED) {
		c->local_disc = true;
		c->local_reason = cmd->reason;
	}
	if (c->lib_active)
		s31c_lib_disconnect(c);
	if (c->state == S31C_CONNECTED) {
		/* The library sent no event. */
		s31c_link_down(c);
		c->state = S31C_IDLE;
		c->disc_reported++;
		cfg80211_disconnected(c->ndev, cmd->reason, NULL, 0, true, GFP_KERNEL);
		pr_warn("disconnect: no event from the library, reported anyway\n");
	}
	c->local_disc = false;
}

/* No event for S31C_CONNECT_TIMEOUT after esp_wifi_connect(). */
static void s31c_do_watchdog(struct s31c *c)
{
	s31c_do_events(c);
	if (c->state != S31C_CONNECTING)
		return;
	c->conn_watchdog++;
	pr_warn("connect: no event from the library within %d s, giving up\n",
		S31C_CONNECT_TIMEOUT / HZ);
	s31c_conn_frames(c, false);
	c->state = S31C_IDLE;
	s31c_lib_disconnect(c);
	cfg80211_connect_timeout(c->ndev, NULL, NULL, 0, GFP_KERNEL,
				 NL80211_TIMEOUT_UNSPECIFIED);
}

/* Interface down: the library stops, whatever state the connection is in. */
static int s31c_do_stop(struct s31c *c)
{
	int ret;

	c->stops++;
	mutex_lock(&c->key_lock);
	memzero_explicit(c->key, sizeof(c->key));
	c->key_len = 0;
	mutex_unlock(&c->key_lock);
	s31c_link_down(c);
	mutex_lock(&c->tx_mutex);
	c->tx_ok = false;
	mutex_unlock(&c->tx_mutex);
	WRITE_ONCE(c->tx_force, false);
	netif_carrier_off(c->ndev);
	if (c->state == S31C_CONNECTING)
		s31c_conn_frames(c, false);
	if (c->lib_active)
		s31c_lib_disconnect(c);
	/* The next open starts without the cap of s31c_do_near. */
	c->near = false;
	c->near_count = 0;
	ret = s31r_wifi_down();
	s31c_do_events(c);
	/* cfg80211 disconnects before it closes the interface; in case it did not: */
	if (c->state == S31C_CONNECTED) {
		c->disc_reported++;
		cfg80211_disconnected(c->ndev, WLAN_REASON_DEAUTH_LEAVING, NULL, 0, true,
				      GFP_KERNEL);
	} else if (c->state == S31C_CONNECTING) {
		c->conn_failed++;
		cfg80211_connect_result(c->ndev, NULL, NULL, 0, NULL, 0,
					WLAN_STATUS_UNSPECIFIED_FAILURE, GFP_KERNEL);
	}
	c->state = S31C_IDLE;
	c->lib_active = false;
	return ret;
}

/*
 * Transmit power limit of each cooling state, 0.25 dBm: 20 (no cap), 15,
 * 8.5, 5 and 2 dBm, all values the library takes as they are. State 0 leaves
 * the limit to "iw dev wlan0 set txpower"; a higher state caps it. See
 * s31c_cool_set_cur_state().
 */
static const u8 s31c_cool_txp[] = { S31C_TXP_MAX, 60, 34, 20, 8 };

/*
 * The transmit power limit: what "iw dev wlan0 set txpower" asked for, capped
 * by the cooling state.
 */
static void s31c_do_set_txp(struct s31c *c, struct s31c_cmd *cmd)
{
	int cool = s31c_cool_txp[min_t(unsigned long, READ_ONCE(c->cool_state),
				       ARRAY_SIZE(s31c_cool_txp) - 1)];
	int cap = c->near ? min(cool, S31C_NEAR_TXP) : cool;
	int req = c->txp_req, now = 0, r;

	/* 0 only reads: the library's default, as long as nothing lowered it. */
	if (cap < S31C_TXP_MAX || c->cool_used) {
		c->cool_used = true;
		req = min(req ? req : S31C_TXP_MAX, cap);
	}
	r = s31w_txpower(req, &now);
	c->txp_now = now;
	if (r) {
		pr_warn("tx power: esp_wifi_set_max_tx_power(%d) failed, 0x%x\n", req, r);
		if (cmd)
			cmd->ret = -EIO;
		return;
	}
	/* The thermal core moves the cap every few seconds: not logged. */
	if (cmd && cmd->type == S31C_COOL_TXP)
		return;
	pr_info("tx power limit %d.%02d dBm%s%s\n", now / 4, (now % 4) * 25,
		cool < S31C_TXP_MAX ? " (thermal)" : "",
		c->near ? " (access point close)" : "");
}

/*
 * A station a metre from its access point gains nothing from 20 dBm and, on
 * the board this was written on, loses most of its upload rate to it: the
 * transmitter is not clean at full power (how unclean depends on a
 * calibration that comes out differently at every boot), the rate control
 * falls back to the lowest rates and the chip heats up. At a 5 dBm limit the
 * same link ran at full rate in every boot. So while the access point is
 * received at S31C_NEAR_ON dBm or more the limit is capped at 5 dBm; by the
 * same path loss the access point then still receives the station some 50 dB
 * above what its highest rates need. The cap goes when the signal has fallen
 * to S31C_NEAR_OFF or the link is gone. "cfg near 0" in /proc/s31radio
 * switches it off. It only ever lowers the limit.
 */
static void s31c_do_near(struct s31c *c)
{
	bool want = c->near;
	int rssi = 0;

	c->near_next = jiffies + S31C_NEAR_PERIOD;
	c->near_next_once = false;
	/*
	 * The PHY writes its own calibration result again at every channel
	 * change (seen after a reconnect), so a setting of "cfg xtalduty"
	 * is written again here.
	 */
	if (c->xtal_duty) {
		u8 d[5];

		s31w_xtalduty(c->xtal_duty, d);
	}
	if (!c->near_en || c->state != S31C_CONNECTED) {
		want = false;
		c->near_count = 0;
	} else if (!s31w_rssi(&rssi)) {
		c->near_rssi = rssi;
		if (c->near ? rssi <= S31C_NEAR_OFF : rssi >= S31C_NEAR_ON) {
			if (++c->near_count >= S31C_NEAR_COUNT)
				want = !c->near;
		} else {
			c->near_count = 0;
		}
	}
	if (want == c->near)
		return;
	c->near = want;
	c->near_count = 0;
	c->near_sets++;
	if (want)
		pr_info("access point close (signal %d dBm): transmit power limit capped\n", rssi);
	s31c_do_set_txp(c, NULL);
}

static void s31c_do_open(struct s31c *c, struct s31c_cmd *cmd)
{
	u8 mac[ETH_ALEN] = { }, cc[6] = { };
	int r;

	c->opens++;
	cmd->ret = s31r_wifi_up();
	if (cmd->ret)
		return;
	mutex_lock(&c->tx_mutex);
	c->tx_ok = true;
	mutex_unlock(&c->tx_mutex);
	/* The address wlan0 got from eFuse must be the one the library uses. */
	r = s31w_get_mac(mac);
	pr_info("open: esp_wifi_get_mac %d, station address %s wlan0's\n", r,
		ether_addr_equal(mac, c->ndev->dev_addr) ? "equals" : "DIFFERS from");
	/* A limit set earlier, or just the library's default for get_tx_power. */
	s31c_do_set_txp(c, NULL);
	r = s31w_get_country(cc);
	pr_info("open: esp_wifi_get_country %d: \"%c%c\" start channel %u, %u channels, max tx power %d, policy %s\n",
		r, cc[0] ? cc[0] : '?', cc[1] ? cc[1] : '?', cc[2], cc[3], (s8)cc[4],
		cc[5] ? "manual" : "auto");
}

/*
 * Modem sleep on or off. The library keeps the mode over connects and
 * disconnects; the payload keeps it over a stop and start.
 */
static void s31c_do_set_ps(struct s31c *c, struct s31c_cmd *cmd)
{
	bool on = c->ps_req;
	int r = s31w_set_ps(on);

	c->ps_sets++;
	if (r) {
		c->ps_errs++;
		pr_warn("power save %s: esp_wifi_set_ps failed, 0x%x\n", on ? "on" : "off", r);
		cmd->ret = -EIO;
		return;
	}
	c->ps = on;
	pr_info("power save %s (%s)\n", on ? "on" : "off",
		on ? "modem sleep, wakes for every DTIM beacon" : "receiver always on");
}

/* For get_station: what the library knows about the link. */
static void s31c_do_get_sta(struct s31c *c, struct s31c_cmd *cmd)
{
	int rssi = 0;

	if (c->state != S31C_CONNECTED || s31w_rssi(&rssi)) {
		cmd->ret = -ENOLINK;
		return;
	}
	c->sta_rssi = rssi;
}

static long s31c_exec(void *arg)
{
	struct s31c_cmd *cmd = arg;
	struct s31c *c = s31c;
	unsigned long flags;

	switch (cmd->type) {
	case S31C_OPEN:
		s31c_do_open(c, cmd);
		break;
	case S31C_STOP:
		cmd->ret = s31c_do_stop(c);
		break;
	case S31C_SCAN:
		s31c_do_events(c);
		s31c_do_scan(c);
		break;
	case S31C_CONNECT:
		s31c_do_connect(c, cmd);
		/* From here on c->state says whether an attempt runs. */
		spin_lock_irqsave(&c->lock, flags);
		c->conn_queued--;
		spin_unlock_irqrestore(&c->lock, flags);
		break;
	case S31C_DISCONNECT:
		s31c_do_disconnect(c, cmd);
		break;
	case S31C_EVENTS:
		s31c_do_events(c);
		break;
	case S31C_WATCHDOG:
		s31c_do_watchdog(c);
		break;
	case S31C_SET_PS:
		s31c_do_set_ps(c, cmd);
		break;
	case S31C_GET_STA:
		s31c_do_get_sta(c, cmd);
		break;
	case S31C_SET_TXP:
	case S31C_COOL_TXP:
		s31c_do_set_txp(c, cmd);
		break;
	case S31C_NEAR:
		s31c_do_near(c);
		break;
	}
	return 0;
}

static int s31c_thread(void *arg)
{
	struct s31c *c = arg;
	struct s31c_cmd *cmd;
	unsigned long flags;
	bool free;
	int ret;

	for (;;) {
		struct s31c_cmd internal = { .type = -1 };

		/*
		 * While connected, or capped, the signal is looked at every
		 * S31C_NEAR_PERIOD (s31c_do_near).
		 */
		bool near = c->up && (c->near || ((c->near_en || c->xtal_duty) &&
						  c->state == S31C_CONNECTED));

		wait_event_idle_timeout(c->wq, !list_empty_careful(&c->cmds) ||
					s31c_ev_pending(c) || READ_ONCE(c->near_kick),
					c->state == S31C_CONNECTING ? HZ :
					near ? S31C_NEAR_PERIOD : MAX_SCHEDULE_TIMEOUT);
		if (READ_ONCE(c->near_kick)) {
			WRITE_ONCE(c->near_kick, false);
			c->near_next = jiffies;
			c->near_next_once = true;
		}
		/* Station events first, so that commands see the state they belong to. */
		if (s31c_ev_pending(c))
			internal.type = S31C_EVENTS;
		else if (c->state == S31C_CONNECTING && time_after(jiffies, c->conn_deadline))
			internal.type = S31C_WATCHDOG;
		else if (c->up && list_empty_careful(&c->cmds) &&
			 time_after_eq(jiffies, c->near_next) &&
			 (near || c->near_next_once))
			internal.type = S31C_NEAR;
		if (internal.type >= 0) {
			mutex_lock(&s31r_lock);
			s31k_run(s31c_exec, &internal, NULL);
			mutex_unlock(&s31r_lock);
			continue;
		}
		spin_lock_irqsave(&c->lock, flags);
		cmd = list_first_entry_or_null(&c->cmds, struct s31c_cmd, node);
		if (cmd)
			list_del_init(&cmd->node);
		spin_unlock_irqrestore(&c->lock, flags);
		if (!cmd)
			continue;

		mutex_lock(&s31r_lock);
		ret = s31k_run(s31c_exec, cmd, NULL);
		mutex_unlock(&s31r_lock);

		if (cmd == &c->scan_cmd) {
			/* Nothing waits for it; never leave cfg80211 without an answer. */
			if (ret)
				s31c_scan_finish(c, true);
			continue;
		}
		if (cmd->nowait) {
			kfree_sensitive(cmd);	/* a connect command held a key */
			continue;
		}
		if (ret)
			cmd->ret = ret;
		spin_lock_irqsave(&c->lock, flags);
		cmd->done = true;
		free = cmd->abandoned;
		spin_unlock_irqrestore(&c->lock, flags);
		if (free)
			kfree(cmd);
		else
			complete(&cmd->comp);
	}
	return 0;
}

static void s31c_queue(struct s31c *c, struct s31c_cmd *cmd)
{
	unsigned long flags;

	spin_lock_irqsave(&c->lock, flags);
	list_add_tail(&cmd->node, &c->cmds);
	spin_unlock_irqrestore(&c->lock, flags);
	wake_up(&c->wq);
}

/* Queue a command and wait for it. Called under rtnl. */
static int s31c_cmd_sync(struct s31c *c, int type)
{
	struct s31c_cmd *cmd;
	unsigned long flags;
	int ret;

	cmd = kzalloc(sizeof(*cmd), GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;
	cmd->type = type;
	init_completion(&cmd->comp);
	s31c_queue(c, cmd);
	if (wait_for_completion_timeout(&cmd->comp, S31C_CMD_TIMEOUT)) {
		ret = cmd->ret;
		kfree(cmd);
		return ret;
	}
	/* The command thread is stuck in the payload, or still will run it. */
	spin_lock_irqsave(&c->lock, flags);
	if (cmd->done) {
		ret = cmd->ret;
		spin_unlock_irqrestore(&c->lock, flags);
		kfree(cmd);
		return ret;
	}
	cmd->abandoned = true;
	spin_unlock_irqrestore(&c->lock, flags);
	pr_err("command %d did not finish within %d s\n", type, S31C_CMD_TIMEOUT / HZ);
	return -ETIMEDOUT;
}

/* --------------------------------------------------------- cfg80211 ops */

static int s31c_scan(struct wiphy *wiphy, struct cfg80211_scan_request *request)
{
	struct s31c *c = wiphy_priv(wiphy);
	unsigned long flags;

	if (!c->up)
		return -ENETDOWN;
	spin_lock_irqsave(&c->lock, flags);
	/*
	 * The library does not scan while it connects. Refusing here is kinder
	 * than accepting and aborting at once: "iw scan" misses an abort that
	 * comes within a few milliseconds and then waits for ever.
	 */
	if (c->scan_req || c->conn_queued || READ_ONCE(c->state) == S31C_CONNECTING) {
		spin_unlock_irqrestore(&c->lock, flags);
		return -EBUSY;
	}
	c->scan_req = request;
	clear_bit(S31C_F_ABORT, &c->flags);
	c->scan_cmd.type = S31C_SCAN;
	list_add_tail(&c->scan_cmd.node, &c->cmds);
	spin_unlock_irqrestore(&c->lock, flags);
	wake_up(&c->wq);
	return 0;
}

static void s31c_abort_scan(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	struct s31c *c = wiphy_priv(wiphy);

	set_bit(S31C_F_ABORT, &c->flags);
	s31k_event_kick();
}

static const u32 s31c_cipher_suites[] = {
	WLAN_CIPHER_SUITE_TKIP,
	WLAN_CIPHER_SUITE_CCMP,
	WLAN_CIPHER_SUITE_AES_CMAC,	/* management frame protection (BIP) */
};

static const u32 s31c_akm_suites[] = {
	WLAN_AKM_SUITE_PSK,
};

static bool s31c_cipher_ok(u32 suite)
{
	return suite == WLAN_CIPHER_SUITE_CCMP || suite == WLAN_CIPHER_SUITE_TKIP;
}

/*
 * What the request says about security, checked against what the payload's
 * supplicant can do: WPA or WPA2 with a pre-shared key, CCMP or TKIP. The
 * suites are not passed on; the library takes them from the access point.
 * Returns S31W_AUTH_* for a request with WPA attributes, S31W_AUTH_OPEN for
 * one without, or a negative error.
 */
static int s31c_connect_security(const struct cfg80211_connect_params *sme)
{
	const struct cfg80211_crypto_settings *cr = &sme->crypto;
	int i;

	/* WEP keys, SAE, shared key or other authentication algorithms. */
	if (sme->key_len || cr->sae_pwd ||
	    (sme->auth_type != NL80211_AUTHTYPE_OPEN_SYSTEM &&
	     sme->auth_type != NL80211_AUTHTYPE_AUTOMATIC))
		return -EOPNOTSUPP;
	if (!sme->privacy && !cr->wpa_versions && !cr->n_ciphers_pairwise && !cr->cipher_group &&
	    !cr->n_akm_suites && !cr->psk)
		return S31W_AUTH_OPEN;
	if (cr->wpa_versions & ~(NL80211_WPA_VERSION_1 | NL80211_WPA_VERSION_2))
		return -EOPNOTSUPP;
	for (i = 0; i < cr->n_ciphers_pairwise; i++)
		if (!s31c_cipher_ok(cr->ciphers_pairwise[i]))
			return -EOPNOTSUPP;
	if (cr->cipher_group && !s31c_cipher_ok(cr->cipher_group))
		return -EOPNOTSUPP;
	for (i = 0; i < cr->n_akm_suites; i++)
		if (cr->akm_suites[i] != WLAN_AKM_SUITE_PSK &&
		    cr->akm_suites[i] != WLAN_AKM_SUITE_PSK_SHA256)
			return -EOPNOTSUPP;
	if ((cr->wpa_versions & NL80211_WPA_VERSION_1) &&
	    !(cr->wpa_versions & NL80211_WPA_VERSION_2))
		return S31W_AUTH_WPA_PSK;
	/* Both versions allowed: the library takes the better one it finds. */
	return cr->wpa_versions & NL80211_WPA_VERSION_1 ? S31W_AUTH_WPA_PSK : S31W_AUTH_WPA2_PSK;
}

/*
 * cfg80211 gets the answer later, from the command thread:
 * cfg80211_connect_bss(), cfg80211_connect_timeout() or
 * cfg80211_connect_result().
 */
static int s31c_connect(struct wiphy *wiphy, struct net_device *dev,
			struct cfg80211_connect_params *sme)
{
	struct s31c *c = wiphy_priv(wiphy);
	struct ieee80211_channel *chan = sme->channel ? sme->channel : sme->channel_hint;
	struct s31c_cmd *cmd;
	unsigned long flags;
	int auth;

	if (!c->up)
		return -ENETDOWN;
	if (!sme->ssid || !sme->ssid_len || sme->ssid_len > IEEE80211_MAX_SSID_LEN)
		return -EINVAL;
	auth = s31c_connect_security(sme);
	if (auth < 0 || (auth == S31W_AUTH_OPEN && sme->mfp == NL80211_MFP_REQUIRED)) {
		c->conn_unsupported++;
		return -EOPNOTSUPP;
	}
	if (!c->join_ok && (sme->ssid_len < strlen(S31C_TEST_SSID) ||
			    memcmp(sme->ssid, S31C_TEST_SSID, strlen(S31C_TEST_SSID)))) {
		c->conn_locked++;
		pr_info("connect refused: joining is locked (\"cfg join 1\" in /proc/s31radio unlocks it)\n");
		return -EPERM;
	}

	cmd = kzalloc(sizeof(*cmd), GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;
	cmd->type = S31C_CONNECT;
	cmd->nowait = true;

	/* The key: the PSK of the request, else the one of "cfg psk". */
	mutex_lock(&c->key_lock);
	if (sme->crypto.psk) {
		bin2hex((char *)cmd->conn.key, sme->crypto.psk, WLAN_PMK_LEN);
		cmd->conn.key_len = 2 * WLAN_PMK_LEN;
		c->conn_offload++;
	} else if (c->key_len) {
		memcpy(cmd->conn.key, c->key, c->key_len);
		cmd->conn.key_len = c->key_len;
		memzero_explicit(c->key, sizeof(c->key));
		c->key_len = 0;
	}
	mutex_unlock(&c->key_lock);
	if (cmd->conn.key_len) {
		/* "iw connect" sends no WPA attributes: the key alone asks for WPA2. */
		cmd->conn.auth = auth == S31W_AUTH_OPEN ? S31W_AUTH_WPA2_PSK : auth;
		cmd->conn.pmf_required = sme->mfp == NL80211_MFP_REQUIRED;
		c->conn_wpa++;
	} else if (auth != S31W_AUTH_OPEN) {
		kfree(cmd);
		c->conn_nokey++;
		pr_info("connect refused: the request asks for WPA but brings no PSK, and none was set with \"cfg psk\"\n");
		return -EINVAL;
	}

	memcpy(cmd->conn.ssid, sme->ssid, sme->ssid_len);
	cmd->conn.ssid_len = sme->ssid_len;
	if (sme->bssid) {
		cmd->conn.bssid_set = 1;
		ether_addr_copy(cmd->conn.bssid, sme->bssid);
	}
	if (chan && chan->band == NL80211_BAND_2GHZ)
		cmd->conn.channel = chan->hw_value;
	cmd->conn.join = c->join_ok;
	spin_lock_irqsave(&c->lock, flags);
	c->conn_queued++;
	list_add_tail(&cmd->node, &c->cmds);
	spin_unlock_irqrestore(&c->lock, flags);
	wake_up(&c->wq);
	return 0;
}

/*
 * Also called by cfg80211 for a connection attempt that is still running,
 * and before the interface goes down. The command thread reports the end of
 * an association with cfg80211_disconnected().
 */
static int s31c_disconnect(struct wiphy *wiphy, struct net_device *dev, u16 reason_code)
{
	struct s31c *c = wiphy_priv(wiphy);
	struct s31c_cmd *cmd;

	cmd = kzalloc(sizeof(*cmd), GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;
	cmd->type = S31C_DISCONNECT;
	cmd->nowait = true;
	cmd->reason = reason_code;
	s31c_queue(c, cmd);
	return 0;
}

/*
 * "iw dev wlan0 set power_save on|off". cfg80211 also calls this each time
 * the interface comes up, with the state it keeps for the interface, which
 * is off until somebody turns it on (CFG80211_DEFAULT_PS is not set). On is
 * ESP-IDF's minimum modem sleep: the station tells the access point that it
 * sleeps and wakes for every DTIM beacon. The timeout is the library's own.
 * While the interface is down the library is stopped and there is nothing
 * to tell; cfg80211 asks again when it comes up.
 */
static int s31c_set_power_mgmt(struct wiphy *wiphy, struct net_device *dev,
			       bool enabled, int timeout)
{
	struct s31c *c = wiphy_priv(wiphy);

	c->ps_req = enabled;
	if (!c->up)
		return 0;
	return s31c_cmd_sync(c, S31C_SET_PS);
}

/*
 * "iw dev wlan0 link" and "station dump". The library gives the averaged
 * signal strength of the access point; it has no call for the current
 * transmit or receive rate, so no bitrate is reported. The frame and byte
 * counts are the interface's own.
 */
static int s31c_get_station(struct wiphy *wiphy, struct net_device *dev, const u8 *mac,
			    struct station_info *sinfo)
{
	struct s31c *c = wiphy_priv(wiphy);
	int ret;

	if (!c->up || !READ_ONCE(c->connected) || !ether_addr_equal(mac, c->cur_bssid))
		return -ENOENT;
	ret = s31c_cmd_sync(c, S31C_GET_STA);
	if (ret)
		return ret == -ENOLINK ? -ENOENT : ret;
	sinfo->signal = c->sta_rssi;
	sinfo->tx_packets = dev->stats.tx_packets;
	sinfo->tx_bytes = dev->stats.tx_bytes;
	sinfo->tx_failed = dev->stats.tx_errors;
	sinfo->rx_packets = dev->stats.rx_packets;
	sinfo->rx_bytes = dev->stats.rx_bytes;
	sinfo->filled = BIT_ULL(NL80211_STA_INFO_SIGNAL) | BIT_ULL(NL80211_STA_INFO_TX_PACKETS) |
			BIT_ULL(NL80211_STA_INFO_TX_BYTES) | BIT_ULL(NL80211_STA_INFO_TX_FAILED) |
			BIT_ULL(NL80211_STA_INFO_RX_PACKETS) | BIT_ULL(NL80211_STA_INFO_RX_BYTES);
	return 0;
}

static int s31c_dump_station(struct wiphy *wiphy, struct net_device *dev, int idx, u8 *mac,
			     struct station_info *sinfo)
{
	struct s31c *c = wiphy_priv(wiphy);

	if (idx || !c->up || !READ_ONCE(c->connected))
		return -ENOENT;
	ether_addr_copy(mac, c->cur_bssid);
	return s31c_get_station(wiphy, dev, mac, sinfo);
}

/*
 * "iw dev wlan0 set txpower limit|fixed <mBm>" and "auto". The library takes
 * one limit for all rates (esp_wifi_set_max_tx_power, 2 to 20 dBm in steps of
 * 0.25 dBm) and lowers the rates that are allowed less on its own, so "fixed"
 * is a limit as well. The limit is kept over a down and up of the interface.
 * Close to an access point the full 20 dBm cost two thirds of the upload
 * rate (docs/debugging/2026-12-12_wifi-throughput.md in the board repository).
 */
static int s31c_set_tx_power(struct wiphy *wiphy, struct wireless_dev *wdev, int radio_idx,
			     enum nl80211_tx_power_setting type, int mbm)
{
	struct s31c *c = wiphy_priv(wiphy);

	if (type == NL80211_TX_POWER_AUTOMATIC)
		c->txp_req = S31C_TXP_MAX;
	else
		c->txp_req = clamp(mbm / 25, 8, S31C_TXP_MAX);
	if (!c->up)
		return 0;
	return s31c_cmd_sync(c, S31C_SET_TXP);
}

static int s31c_get_tx_power(struct wiphy *wiphy, struct wireless_dev *wdev, int radio_idx,
			     unsigned int link_id, int *dbm)
{
	struct s31c *c = wiphy_priv(wiphy);
	int q = c->up && c->txp_now ? c->txp_now : c->txp_req ? c->txp_req : S31C_TXP_MAX;

	*dbm = q / 4;
	return 0;
}

static const struct cfg80211_ops s31c_ops = {
	.scan = s31c_scan,
	.abort_scan = s31c_abort_scan,
	.connect = s31c_connect,
	.disconnect = s31c_disconnect,
	.set_power_mgmt = s31c_set_power_mgmt,
	.get_station = s31c_get_station,
	.set_tx_power = s31c_set_tx_power,
	.get_tx_power = s31c_get_tx_power,
	.dump_station = s31c_dump_station,
};

/* ------------------------------------------------------------- netdev */

static int s31c_ndo_open(struct net_device *dev)
{
	struct s31c *c = wiphy_priv(dev->ieee80211_ptr->wiphy);
	int ret;

	if (READ_ONCE(c->thermal_off))
		return -EBUSY;
	ret = s31c_cmd_sync(c, S31C_OPEN);
	if (ret)
		return ret;
	c->up = true;
	netif_carrier_off(dev);
	napi_enable(&c->napi);
	return 0;
}

static int s31c_ndo_stop(struct net_device *dev)
{
	struct s31c *c = wiphy_priv(dev->ieee80211_ptr->wiphy);

	/*
	 * A scan that runs or is queued ends first: the command thread reports
	 * it to cfg80211 as aborted, then takes the stop command.
	 */
	c->up = false;
	set_bit(S31C_F_ABORT, &c->flags);
	s31k_event_kick();
	s31c_cmd_sync(c, S31C_STOP);
	/* The library is stopped: nothing queues frames any more. */
	napi_disable(&c->napi);
	skb_queue_purge(&c->rxq);
	return 0;
}

/* ------------------------------------------------------------ thermal */

/*
 * Cooling device for a passive trip of the chip's thermal zone (the board's
 * device tree maps it). Most of the heat under Wi-Fi traffic comes from the
 * transmitter, so each state lowers the transmit power limit. Measured on a
 * bare ESP32-S31-Zero under a continuous TCP upload, about 53 degrees idle:
 * past 90 degrees and still rising at 20 dBm, 77 at 15, 69 at 8.5, 65 at
 * 5 dBm; two busy CPUs alone give 66, and that part is not controlled here.
 * The limit of "iw dev wlan0 set txpower" stays in force below the cap and
 * comes back when the state returns to 0.
 */
static int s31c_cool_get_max_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = ARRAY_SIZE(s31c_cool_txp) - 1;
	return 0;
}

static int s31c_cool_get_cur_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct s31c *c = cdev->devdata;

	*state = c->cool_state;
	return 0;
}

static int s31c_cool_set_cur_state(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct s31c *c = cdev->devdata;

	if (state >= ARRAY_SIZE(s31c_cool_txp))
		return -EINVAL;
	if (state == c->cool_state)
		return 0;
	WRITE_ONCE(c->cool_state, state);
	c->cool_sets++;
	/* Down: the open command applies it. */
	if (!c->up)
		return 0;
	return s31c_cmd_sync(c, S31C_COOL_TXP);
}

static const struct thermal_cooling_device_ops s31c_cool_ops = {
	.get_max_state = s31c_cool_get_max_state,
	.get_cur_state = s31c_cool_get_cur_state,
	.set_cur_state = s31c_cool_set_cur_state,
};

static void s31c_cool_register(struct s31c *c)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "esp,esp32s31-radio");

	/* No node, or no thermal support: no cooling device. */
	if (!np || !IS_ENABLED(CONFIG_THERMAL))
		goto out;
	c->cdev = thermal_of_cooling_device_register(np, "s31-wifi-txpower", c, &s31c_cool_ops);
	if (IS_ERR(c->cdev)) {
		pr_warn("no cooling device (%ld)\n", PTR_ERR(c->cdev));
		c->cdev = NULL;
	}
out:
	of_node_put(np);
}

/*
 * The chip's thermal zone reached its critical trip. Poweroff does not cut
 * the supply on these boards, so the transmitter is switched off here and
 * now, before the orderly poweroff starts: wlan0 is closed (the library
 * stops and the PHY is disabled) and cannot be opened again in this boot.
 */
void esp32s31_radio_thermal_off(void)
{
	struct s31c *c = s31c;

	if (!c)
		return;
	WRITE_ONCE(c->thermal_off, true);
	rtnl_lock();
	dev_close(c->ndev);
	rtnl_unlock();
	pr_emerg("critical temperature: %s closed until the next boot\n", c->ndev->name);
}

/* ---------------------------------------------------- data path (stage 4) */

/*
 * Called with the netdev transmit lock. The library call may sleep and must
 * run in a radio task, so the frame only goes on a queue.
 */
static netdev_tx_t s31c_ndo_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct s31c *c = wiphy_priv(dev->ieee80211_ptr->wiphy);

	if ((!READ_ONCE(c->connected) && !READ_ONCE(c->tx_force)) ||
	    skb->len < ETH_HLEN || skb->len > S31C_MAX_ETH || skb_linearize(skb)) {
		c->tx_dropped++;
		dev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	/*
	 * TCP keeps about 1 ms of data (two frames at these rates) below itself
	 * and sends more when a frame is freed. One frame at a time costs a
	 * switch between TCP and the library for every frame, each into a cold
	 * instruction cache. Let it queue more, as mac80211 does for the same
	 * reason, so that both sides work in batches.
	 */
	if (c->tsq_shift && skb->sk && sk_fullsock(skb->sk))
		sk_pacing_shift_update(skb->sk, c->tsq_shift);
	skb_queue_tail(&c->txq, skb);
	c->tx_queued++;
	if (skb_queue_len(&c->txq) >= S31C_TXQ_MAX) {
		netif_stop_queue(dev);
		c->tx_stops++;
		/* The data thread may have emptied the queue in between. */
		if (skb_queue_len(&c->txq) < S31C_TXQ_MAX / 2)
			netif_wake_queue(dev);
	}
	wake_up(&c->data_wq);
	return NETDEV_TX_OK;
}

/* Hands one frame to the library; the caller frees the skb. */
static void s31c_tx_one(struct s31c *c, struct sk_buff *skb)
{
	int r = -ENOTCONN, tries = 0;

	mutex_lock(&c->tx_mutex);
	if (c->tx_ok && (READ_ONCE(c->connected) || READ_ONCE(c->tx_force))) {
		for (;;) {
			r = s31w_tx(skb->data, skb->len);
			/*
			 * ESP_ERR_NO_MEM: all of the library's transmit buffers are
			 * in use, the Wi-Fi task has not caught up. ESP-IDF's lwIP
			 * glue drops the frame. Here the frames behind this one wait
			 * in txq and the stack is stopped when that fills, so wait
			 * for the Wi-Fi task instead, for up to 300 ms.
			 */
			if (r != S31C_ESP_ERR_NO_MEM || ++tries > S31C_TX_RETRIES ||
			    !READ_ONCE(c->connected))
				break;
			c->tx_nomem++;
			usleep_range_state(S31C_TX_WAIT_US, 2 * S31C_TX_WAIT_US, TASK_IDLE);
		}
	}
	mutex_unlock(&c->tx_mutex);
	if (!r) {
		c->tx_sent++;
		c->ndev->stats.tx_packets++;
		c->ndev->stats.tx_bytes += skb->len;
		return;
	}
	if (c->tx_last_err != r || c->verbose)
		pr_info("tx: frame of %u bytes not sent, %s 0x%x\n", skb->len,
			r < 0 ? "not ready" : "esp_wifi_internal_tx", r < 0 ? -r : r);
	c->tx_last_err = r;
	c->tx_err++;
	c->ndev->stats.tx_errors++;
}

/*
 * A radio task for good: hands the queued frames to the library.
 *
 * The frames are freed a batch at a time and with bottom halves off. Freeing
 * a TCP frame is what lets TCP send the next ones (tcp_wfree, TCP small
 * queues). From a plain thread that wakes ksoftirqd for every frame and costs
 * two context switches; with bottom halves off TCP's tasklet runs right here
 * when they are switched on again and refills txq before this loop looks.
 */
static long s31c_data_loop(void *arg)
{
	struct s31c *c = arg;
	struct sk_buff_head done;
	struct sk_buff *skb;
	unsigned int n;

	__skb_queue_head_init(&done);
	for (;;) {
		wait_event_idle(c->data_wq, !skb_queue_empty(&c->txq));
		n = 0;
		while (n < READ_ONCE(c->tx_batch) && (skb = skb_dequeue(&c->txq)) != NULL) {
			s31c_tx_one(c, skb);
			__skb_queue_tail(&done, skb);
			n++;
		}
		if (netif_queue_stopped(c->ndev) && skb_queue_len(&c->txq) < S31C_TXQ_MAX / 2)
			netif_wake_queue(c->ndev);
		if (n > 1)
			c->tx_batched += n;
		local_bh_disable();
		while ((skb = __skb_dequeue(&done)) != NULL)
			dev_consume_skb_any(skb);
		local_bh_enable();
		cond_resched();
	}
	return 0;
}

static int s31c_data_thread(void *arg)
{
	int ret = s31k_run(s31c_data_loop, arg, NULL);

	pr_err("data thread could not start (%d)\n", ret);
	return ret;
}

/*
 * One received Ethernet frame; the caller keeps its buffer. This runs in the
 * Wi-Fi task on the radio CPU, which is the busiest thread under traffic, so
 * it only copies the frame and queues it. The network stack's work is done by
 * the NAPI thread on another CPU (s31c_poll).
 */
static void s31c_rx_frame(struct s31c *c, const u8 *frame, u32 len)
{
	struct sk_buff *skb;

	if (len < ETH_HLEN || len > S31C_MAX_ETH) {
		c->rx_bad++;
		c->ndev->stats.rx_length_errors++;
		return;
	}
	if (skb_queue_len(&c->rxq) >= S31C_RXQ_MAX) {
		c->rx_overrun++;
		c->ndev->stats.rx_dropped++;
		return;
	}
	skb = netdev_alloc_skb_ip_align(c->ndev, len);
	if (!skb) {
		c->rx_nomem++;
		c->ndev->stats.rx_dropped++;
		return;
	}
	skb_put_data(skb, frame, len);
	c->rx_frames++;
	skb_queue_tail(&c->rxq, skb);
	napi_schedule(&c->napi);
}

static int s31c_poll(struct napi_struct *napi, int budget)
{
	struct s31c *c = container_of(napi, struct s31c, napi);
	struct sk_buff *skb;
	int work = 0;

	c->rx_polls++;
	while (work < budget && (skb = skb_dequeue(&c->rxq)) != NULL) {
		c->ndev->stats.rx_packets++;
		c->ndev->stats.rx_bytes += skb->len;
		skb->protocol = eth_type_trans(skb, c->ndev);
		napi_gro_receive(napi, skb);
		work++;
	}
	if (work < budget && napi_complete_done(napi, work) && !skb_queue_empty(&c->rxq))
		napi_schedule(napi);
	return work;
}

/* The library's receive callback (Wi-Fi task), through the payload. */
static void s31c_sta_rx(const u8 *frame, u32 len)
{
	struct s31c *c = s31c;

	if (!c)
		return;
	if (!READ_ONCE(c->connected)) {
		c->rx_not_connected++;
		return;
	}
	s31c_rx_frame(c, frame, len);
}

/*
 * Test: n ARP requests "who has 192.0.2.2, tell 192.0.2.1" from a made-up
 * station, into the receive function, alternating between the direct and
 * the deferred way to the stack. With 192.0.2.2 on wlan0 the stack answers
 * each one, which comes back through ndo_start_xmit.
 */
static void s31c_rx_inject(struct s31c *c, int n)
{
	static const u8 peer[ETH_ALEN] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };
	u8 f[ETH_HLEN + 28] = { };
	unsigned long flags;
	int i;

	eth_broadcast_addr(f);
	ether_addr_copy(f + ETH_ALEN, peer);
	put_unaligned_be16(ETH_P_ARP, f + 12);
	put_unaligned_be16(ARPHRD_ETHER, f + 14);
	put_unaligned_be16(ETH_P_IP, f + 16);
	f[18] = ETH_ALEN;
	f[19] = 4;
	put_unaligned_be16(ARPOP_REQUEST, f + 20);
	ether_addr_copy(f + 22, peer);
	put_unaligned_be32(0xc0000201, f + 28);		/* 192.0.2.1 */
	put_unaligned_be32(0xc0000202, f + 38);		/* 192.0.2.2 */
	for (i = 0; i < n; i++) {
		c->rx_injected++;
		if (i & 1) {
			local_irq_save(flags);
			s31c_rx_frame(c, f, sizeof(f));
			local_irq_restore(flags);
		} else {
			s31c_rx_frame(c, f, sizeof(f));
		}
	}
}

/* The CPU for network stack work: any online one that is not the radio CPU. */
static int s31c_net_cpu(void)
{
	int cpu;

	for_each_online_cpu(cpu)
		if (cpu != s31k_radio_cpu())
			return cpu;
	return s31k_radio_cpu();
}

static const struct net_device_ops s31c_netdev_ops = {
	.ndo_open = s31c_ndo_open,
	.ndo_stop = s31c_ndo_stop,
	.ndo_start_xmit = s31c_ndo_xmit,
	.ndo_validate_addr = eth_validate_addr,
};

/* ------------------------------------------------------------ /proc, init */

bool s31c_is_up(void)
{
	return s31c && s31c->up;
}

int s31c_set(const char *what, int val)
{
	if (!s31c)
		return -ENODEV;
	if (!strcmp(what, "synth"))
		s31c->synth_only = val;
	else if (!strcmp(what, "verbose"))
		s31c->verbose = val;
	else if (!strcmp(what, "join"))
		s31c->join_ok = val;
	else if (!strcmp(what, "txforce")) {
		/* Only while the interface is up; the stop command clears it. */
		if (!s31c->up)
			return -ENETDOWN;
		WRITE_ONCE(s31c->tx_force, val);
		if (val)
			netif_carrier_on(s31c->ndev);
		else if (!READ_ONCE(s31c->connected))
			netif_carrier_off(s31c->ndev);
	} else if (!strcmp(what, "txbatch")) {
		s31c->tx_batch = clamp(val, 1, S31C_TXQ_MAX);
	} else if (!strcmp(what, "tsqshift")) {
		/* 0: leave TCP's default (10, 1 ms); takes effect on new frames */
		s31c->tsq_shift = clamp(val, 0, 10);
	} else if (!strcmp(what, "datacpu") || !strcmp(what, "rxcpu")) {
		/* For measurements: where the transmit thread or the NAPI thread runs. */
		struct task_struct *t = what[0] == 'd' ? s31c->data_thread : s31c->napi.thread;

		if (!t || val < 0 || val >= nr_cpu_ids || !cpu_online(val))
			return -EINVAL;
		return set_cpus_allowed_ptr(t, cpumask_of(val));
	} else if (!strcmp(what, "near")) {
		/* The cap close to the access point; off takes effect at the next look. */
		s31c->near_en = val;
		WRITE_ONCE(s31c->near_kick, true);
		wake_up(&s31c->wq);
		pr_info("cap close to the access point %s\n", val ? "on" : "off");
		return 0;
	} else if (!strcmp(what, "xtalduty")) {
		/*
		 * The crystal duty setting for 2421 to 2459 MHz in place of the
		 * one the PHY calibrated at this boot (1 to 63; 0: the
		 * calibrated one again). Written now and again every
		 * S31C_NEAR_PERIOD while connected. See s31w_xtalduty in the
		 * payload. For measurements: nothing sets it by default.
		 */
		u8 d[5] = { };

		if (!s31c->up)
			return -ENETDOWN;
		if (val < 0 || val > 63 || s31w_xtalduty(val, d))
			return -EINVAL;
		s31c->xtal_duty = val;
		WRITE_ONCE(s31c->near_kick, true);
		wake_up(&s31c->wq);
		pr_info("xtal duty: %u asked (0: the calibrated %u), register now %u\n",
			d[3], d[1], d[4]);
		return 0;
	} else if (!strcmp(what, "rxinject")) {
		s31c_rx_inject(s31c, min(val, 1000));
		return 0;
	} else
		return -EINVAL;
	pr_info("synth %d verbose %d join %d txforce %d\n", s31c->synth_only, s31c->verbose,
		s31c->join_ok, s31c->tx_force);
	return 0;
}

/*
 * "cfg psk": a WPA passphrase (8 to 63 printable ASCII characters) or the PSK
 * as 64 hex digits, for the next connect request that is accepted; an empty
 * key forgets it. The key is never logged.
 */
int s31c_set_key(const char *key, size_t len)
{
	struct s31c *c = s31c;
	size_t i;

	if (!c)
		return -ENODEV;
	if (len && (len < 8 || len > S31W_KEY_MAX))
		return -EINVAL;
	for (i = 0; i < len; i++)
		if (len == S31W_KEY_MAX ? !isxdigit(key[i]) : (key[i] < 32 || key[i] > 126))
			return -EINVAL;
	mutex_lock(&c->key_lock);
	memzero_explicit(c->key, sizeof(c->key));
	if (len)
		memcpy(c->key, key, len);
	c->key_len = len;
	mutex_unlock(&c->key_lock);
	pr_info("key for the next connect: %s\n", !len ? "none" :
		len == S31W_KEY_MAX ? "set (PSK)" : "set (passphrase)");
	return 0;
}

/* No scan, no connection attempt, no connection: the supplicant is at rest. */
bool s31c_idle(void)
{
	struct s31c *c = s31c;

	return !c || (READ_ONCE(c->state) == S31C_IDLE && !c->conn_queued && !c->scan_req);
}

void s31c_stat(void)
{
	struct s31c *c = s31c;
	u32 hook[S31W_CONN_STAT_WORDS], ps[S31W_PS_STAT_WORDS];

	if (!c)
		return;
	pr_info("stat: wlan0 %s, opens %lu stops %lu, scans %lu (ok %lu, aborted %lu, not started %lu), scan pending %d\n",
		c->up ? "up" : "down", c->opens, c->stops, c->scans, c->scans_ok,
		c->scans_aborted, c->scans_failed, c->scan_req != NULL);
	pr_info("stat: frames received %lu, held now %u, bss reported from frames %lu, synthesised %lu, tx dropped %lu\n",
		c->frames_total, c->nframes, c->bss_frames, c->bss_synth, c->tx_dropped);
	pr_info("stat: connection state %d, library %s, carrier %d, join %s; connects %lu (ok %lu, failed %lu, cancelled %lu, watchdog %lu), refused: not open %lu, locked %lu; disconnects %lu, reported %lu\n",
		c->state, c->lib_active ? "active" : "idle", netif_carrier_ok(c->ndev),
		c->join_ok ? "allowed" : "locked", c->connects, c->conn_ok, c->conn_failed,
		c->conn_cancelled, c->conn_watchdog, c->conn_unsupported, c->conn_locked,
		c->disconnects, c->disc_reported);
	pr_info("stat: events connected %lu disconnected %lu (stale %lu, lost %u, pending %u), last reason %u, frames heard while connecting %lu\n",
		c->ev_conn, c->ev_disc, c->ev_stale, c->ev_lost, c->ev_head - c->ev_tail,
		c->last_reason, c->conn_frames);
	pr_info("stat: tx queued %lu, sent %lu (%lu in batches), errors %lu (last 0x%x), waits for a buffer %lu, queue stops %lu, purged %lu, in queue %u, txforce %d, batch %u, tsq shift %u\n",
		c->tx_queued, c->tx_sent, c->tx_batched, c->tx_err,
		c->tx_last_err < 0 ? 0 : c->tx_last_err, c->tx_nomem, c->tx_stops, c->tx_purged,
		skb_queue_len(&c->txq), c->tx_force, c->tx_batch, c->tsq_shift);
	pr_info("stat: rx frames %lu (polls %lu, injected %lu), not connected %lu, bad length %lu, no memory %lu, queue full %lu, in queue %u\n",
		c->rx_frames, c->rx_polls, c->rx_injected, c->rx_not_connected, c->rx_bad,
		c->rx_nomem, c->rx_overrun, skb_queue_len(&c->rxq));
	s31w_ps_stat(ps);
	pr_info("stat: power save %s (asked %s), library mode %d, set %lu times (%lu failed), phy enable calls %u, phy disable calls %u\n",
		c->ps ? "on" : "off", c->ps_req ? "on" : "off", (int)ps[0], c->ps_sets,
		c->ps_errs, ps[1], ps[2]);
	s31w_conn_stat(hook);
	pr_info("stat: security: key for the next connect %s; connects with a key %lu (PSK from the request %lu), refused for want of a key %lu, port authorized %lu\n",
		c->key_len ? "set" : "none", c->conn_wpa, c->conn_offload, c->conn_nokey,
		c->port_authorized);
	pr_info("stat: supplicant: wpa_sta_connect calls %u (refused by the join lock %u), EAPOL-Key frames received %u, sent %u, keys installed %u, handshakes completed %u\n",
		hook[0], hook[1], hook[4], hook[5], hook[6], hook[7]);
	pr_info("stat: thermal: cooling device %s, state %lu (set %lu times), transmit power limit asked %d now %d (0.25 dBm)%s\n",
		c->cdev ? "registered" : "none", c->cool_state, c->cool_sets, c->txp_req,
		c->txp_now, c->thermal_off ? ", CLOSED at the critical temperature" : "");
	pr_info("stat: cap close to the access point %s, %s (changed %lu times), last signal %d dBm (on from %d, off at %d)\n",
		c->near_en ? "enabled" : "disabled", c->near ? "capping at 5 dBm" : "not capping",
		c->near_sets, c->near_rssi, S31C_NEAR_ON, S31C_NEAR_OFF);
	if (c->up) {
		u8 d[5] = { };

		s31w_xtalduty(-1, d);
		pr_info("stat: xtal duty: calibrated at this boot %u (2421 to 2459 MHz) and %u (other channels), reset value %u, set by \"cfg xtalduty\" %u, register now %u\n",
			d[1], d[2], d[0], d[3], d[4]);
	}
}

static long s31c_read_mac(void *arg)
{
	return s31w_efuse_mac(arg);
}

int s31c_init(void)
{
	struct platform_device *pdev;
	struct net_device *ndev;
	struct wiphy *wiphy;
	struct s31c *c;
	u8 mac[ETH_ALEN] = { };
	long r = -1;
	int ret;

	ret = s31k_run(s31c_read_mac, mac, &r);
	if (ret || r || !is_valid_ether_addr(mac)) {
		pr_err("no valid station address in eFuse (%d, %ld)\n", ret, r);
		return -ENODEV;
	}

	pdev = platform_device_register_simple("esp32s31-radio", PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);

	wiphy = wiphy_new(&s31c_ops, sizeof(*c));
	if (!wiphy) {
		ret = -ENOMEM;
		goto err_pdev;
	}
	c = wiphy_priv(wiphy);
	c->wiphy = wiphy;
	spin_lock_init(&c->lock);
	spin_lock_init(&c->frame_lock);
	spin_lock_init(&c->ev_lock);
	mutex_init(&c->tx_mutex);
	mutex_init(&c->key_lock);
	skb_queue_head_init(&c->txq);
	c->tx_batch = S31C_TX_BATCH;
	c->near_en = true;
	c->near_next = jiffies;
	c->tsq_shift = S31C_TSQ_SHIFT;
	skb_queue_head_init(&c->rxq);
	init_waitqueue_head(&c->data_wq);
	INIT_LIST_HEAD(&c->cmds);
	INIT_LIST_HEAD(&c->frames);
	init_waitqueue_head(&c->wq);

	set_wiphy_dev(wiphy, &pdev->dev);
	wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
	wiphy->bands[NL80211_BAND_2GHZ] = &s31c_band_2ghz;
	wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	/* esp_wifi_scan_start takes one name and no extra elements. */
	wiphy->max_scan_ssids = 1;
	wiphy->max_scan_ie_len = 0;
	ether_addr_copy(wiphy->perm_addr, mac);
	/*
	 * WPA and WPA2 with a pre-shared key; the handshake is done by the
	 * supplicant in the payload, so a connect request may bring the PSK.
	 */
	wiphy->cipher_suites = s31c_cipher_suites;
	wiphy->n_cipher_suites = ARRAY_SIZE(s31c_cipher_suites);
	wiphy->akm_suites = s31c_akm_suites;
	wiphy->n_akm_suites = ARRAY_SIZE(s31c_akm_suites);
	wiphy_ext_feature_set(wiphy, NL80211_EXT_FEATURE_4WAY_HANDSHAKE_STA_PSK);
	/* The library uses management frame protection when the access point offers it. */
	wiphy_ext_feature_set(wiphy, NL80211_EXT_FEATURE_MFP_OPTIONAL);

	ret = wiphy_register(wiphy);
	if (ret)
		goto err_wiphy;

	ndev = alloc_netdev(0, "wlan%d", NET_NAME_ENUM, ether_setup);
	if (!ndev) {
		ret = -ENOMEM;
		goto err_unreg;
	}
	c->ndev = ndev;
	c->wdev.wiphy = wiphy;
	c->wdev.iftype = NL80211_IFTYPE_STATION;
	c->wdev.netdev = ndev;
	ndev->ieee80211_ptr = &c->wdev;
	ndev->netdev_ops = &s31c_netdev_ops;
	SET_NETDEV_DEV(ndev, wiphy_dev(wiphy));
	eth_hw_addr_set(ndev, mac);

	c->thread = kthread_create(s31c_thread, c, "s31r/cfg");
	if (IS_ERR(c->thread)) {
		ret = PTR_ERR(c->thread);
		goto err_ndev;
	}
	kthread_bind(c->thread, s31k_radio_cpu());
	c->data_thread = kthread_create(s31c_data_thread, c, "s31r/data");
	if (IS_ERR(c->data_thread)) {
		ret = PTR_ERR(c->data_thread);
		kthread_stop(c->thread);
		goto err_ndev;
	}
	/*
	 * Under traffic the Wi-Fi task and the radio interrupts fill the radio
	 * CPU, so the rest of the data path runs on another one: the transmit
	 * calls (ESP-IDF makes them from its TCP/IP task, on either core) and
	 * the NAPI thread. Measured with the transmit thread already moved:
	 * 11.1 Mbit/s of TCP download and 4.6 of upload with the NAPI thread
	 * here, 9.4 and 3.5 with it on the radio CPU.
	 */
	set_cpus_allowed_ptr(c->data_thread, cpumask_of(s31c_net_cpu()));
	/* The NAPI thread takes its name from the device: settle "wlan%d" first. */
	rtnl_lock();
	ret = dev_alloc_name(ndev, ndev->name);
	rtnl_unlock();
	if (ret < 0) {
		kthread_stop(c->thread);
		kthread_stop(c->data_thread);
		goto err_ndev;
	}
	netif_threaded_enable(ndev);
	netif_napi_add(ndev, &c->napi, s31c_poll);
	if (c->napi.thread)
		set_cpus_allowed_ptr(c->napi.thread, cpumask_of(s31c_net_cpu()));
	s31c = c;
	WRITE_ONCE(s31k_scan_frame_cb, s31c_scan_frame);
	WRITE_ONCE(s31k_sta_event_cb, s31c_sta_event);
	WRITE_ONCE(s31k_sta_rx_cb, s31c_sta_rx);
	wake_up_process(c->thread);
	wake_up_process(c->data_thread);

	ret = register_netdev(ndev);
	if (ret) {
		/* The threads stay, idle; nothing can queue work for them. */
		WRITE_ONCE(s31k_scan_frame_cb, NULL);
		WRITE_ONCE(s31k_sta_event_cb, NULL);
		WRITE_ONCE(s31k_sta_rx_cb, NULL);
		s31c = NULL;
		goto err_ndev;
	}
	netif_carrier_off(ndev);
	s31c_cool_register(c);
	pr_info("%s registered on %s, station address from eFuse\n", ndev->name,
		wiphy_name(wiphy));
	return 0;

err_ndev:
	free_netdev(ndev);
err_unreg:
	wiphy_unregister(wiphy);
err_wiphy:
	wiphy_free(wiphy);
err_pdev:
	platform_device_unregister(pdev);
	return ret;
}
