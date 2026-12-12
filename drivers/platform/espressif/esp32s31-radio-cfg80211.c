// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-S31 radio, stage 3: cfg80211 fullmac station interface, scan only.
 *
 * One wiphy and one station netdev (wlan0) on top of Espressif's Wi-Fi
 * library, which runs inside the kernel (esp32s31-radio.c, -osal.c):
 *
 *   ip link set wlan0 up     esp_wifi_init (first time), set_mode(STA), start
 *   iw dev wlan0 scan        esp_wifi_scan_start, results to cfg80211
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
 * Not implemented, on purpose: connect and disconnect return -EOPNOTSUPP
 * (stage 4), frames given to wlan0 are dropped, nothing is received.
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
 *   Abort (abort_scan, or ndo_stop while a scan runs or is queued) sets a bit
 *   and wakes the command thread, which calls esp_wifi_scan_stop(), collects
 *   what was found and reports the scan as aborted before the stop command
 *   that follows it is run. A second scan request while one is pending is
 *   refused by cfg80211 itself (-EBUSY) and again here.
 */
#define pr_fmt(fmt) "s31radio: cfg80211: " fmt

#include <linux/completion.h>
#include <linux/etherdevice.h>
#include <linux/ieee80211.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/math.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <net/cfg80211.h>

#include "esp32s31-radio.h"

#define S31C_MAX_FRAMES		96	/* kept per scan, one per BSS and frame type */
#define S31C_MAX_FRAME_LEN	1024
#define S31C_MAX_REC		48
#define S31C_SCAN_TIMEOUT_MS	15000
#define S31C_CMD_TIMEOUT	(30 * HZ)
#define S31C_STYPE_PRESP	5
#define S31C_STYPE_BEACON	8

enum { S31C_OPEN, S31C_STOP, S31C_SCAN };
enum { S31C_F_ABORT };

struct s31c_cmd {
	struct list_head node;
	int type;
	int ret;
	bool done, abandoned;
	struct completion comp;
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

	spinlock_t lock;		/* cmds, scan_req, cmd done/abandoned */
	struct list_head cmds;
	wait_queue_head_t wq;
	struct cfg80211_scan_request *scan_req;
	struct s31c_cmd scan_cmd;
	unsigned long flags;
	bool up;

	spinlock_t frame_lock;		/* frames, collecting and the counters below */
	struct list_head frames;
	unsigned int nframes;
	bool collecting;
	unsigned int rx_beacon, rx_presp, rx_type8, rx_weaker, rx_dropped, rx_atomic;

	bool synth_only, verbose;
	/* totals since boot */
	unsigned long opens, stops, scans, scans_ok, scans_aborted, scans_failed;
	unsigned long bss_frames, bss_synth, frames_total, tx_dropped;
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
	if (!s31r_wifi_started || test_bit(S31C_F_ABORT, &c->flags)) {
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

static void s31c_do_open(struct s31c *c, struct s31c_cmd *cmd)
{
	u8 mac[ETH_ALEN] = { }, cc[6] = { };
	int r;

	c->opens++;
	cmd->ret = s31r_wifi_up();
	if (cmd->ret)
		return;
	/* The address wlan0 got from eFuse must be the one the library uses. */
	r = s31w_get_mac(mac);
	pr_info("open: esp_wifi_get_mac %d, station address %s wlan0's\n", r,
		ether_addr_equal(mac, c->ndev->dev_addr) ? "equals" : "DIFFERS from");
	r = s31w_get_country(cc);
	pr_info("open: esp_wifi_get_country %d: \"%c%c\" start channel %u, %u channels, max tx power %d, policy %s\n",
		r, cc[0] ? cc[0] : '?', cc[1] ? cc[1] : '?', cc[2], cc[3], (s8)cc[4],
		cc[5] ? "manual" : "auto");
}

static long s31c_exec(void *arg)
{
	struct s31c_cmd *cmd = arg;
	struct s31c *c = s31c;

	switch (cmd->type) {
	case S31C_OPEN:
		s31c_do_open(c, cmd);
		break;
	case S31C_STOP:
		c->stops++;
		cmd->ret = s31r_wifi_down();
		break;
	case S31C_SCAN:
		s31c_do_scan(c);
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
		wait_event_idle(c->wq, !list_empty_careful(&c->cmds));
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
	if (c->scan_req) {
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

/* Stage 4 will fill these in. */
static int s31c_connect(struct wiphy *wiphy, struct net_device *dev,
			struct cfg80211_connect_params *sme)
{
	return -EOPNOTSUPP;
}

static int s31c_disconnect(struct wiphy *wiphy, struct net_device *dev, u16 reason_code)
{
	return -EOPNOTSUPP;
}

static const struct cfg80211_ops s31c_ops = {
	.scan = s31c_scan,
	.abort_scan = s31c_abort_scan,
	.connect = s31c_connect,
	.disconnect = s31c_disconnect,
};

/* ------------------------------------------------------------- netdev */

static int s31c_ndo_open(struct net_device *dev)
{
	struct s31c *c = wiphy_priv(dev->ieee80211_ptr->wiphy);
	int ret;

	ret = s31c_cmd_sync(c, S31C_OPEN);
	if (ret)
		return ret;
	c->up = true;
	netif_carrier_off(dev);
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
	return 0;
}

/* No data path yet (stage 4): the frame is dropped. */
static netdev_tx_t s31c_ndo_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct s31c *c = wiphy_priv(dev->ieee80211_ptr->wiphy);

	c->tx_dropped++;
	dev->stats.tx_dropped++;
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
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
	else
		return -EINVAL;
	pr_info("synth %d verbose %d\n", s31c->synth_only, s31c->verbose);
	return 0;
}

void s31c_stat(void)
{
	struct s31c *c = s31c;

	if (!c)
		return;
	pr_info("stat: wlan0 %s, opens %lu stops %lu, scans %lu (ok %lu, aborted %lu, not started %lu), scan pending %d\n",
		c->up ? "up" : "down", c->opens, c->stops, c->scans, c->scans_ok,
		c->scans_aborted, c->scans_failed, c->scan_req != NULL);
	pr_info("stat: frames received %lu, held now %u, bss reported from frames %lu, synthesised %lu, tx dropped %lu\n",
		c->frames_total, c->nframes, c->bss_frames, c->bss_synth, c->tx_dropped);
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
	s31c = c;
	WRITE_ONCE(s31k_scan_frame_cb, s31c_scan_frame);
	wake_up_process(c->thread);

	ret = register_netdev(ndev);
	if (ret) {
		/* The thread stays, idle; nothing can queue a command for it. */
		WRITE_ONCE(s31k_scan_frame_cb, NULL);
		s31c = NULL;
		goto err_ndev;
	}
	netif_carrier_off(ndev);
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
