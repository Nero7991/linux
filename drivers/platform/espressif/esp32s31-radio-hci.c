// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-S31 radio, stage 6b: the Bluetooth LE controller of the payload as a
 * standard HCI device (hci0).
 *
 * The controller is ESP-IDF's, running inside the kernel (esp32s31-radio.c,
 * stage 6a). It exchanges H4 packets through two calls: s31b_hci_send() into
 * the controller, s31k_bt_rx() out of it. This file puts the kernel's
 * Bluetooth core on top of them.
 *
 *   open   Initialises and enables the controller if that has not happened
 *          in this boot (about 20 ms, or 100 ms when the PHY has to be
 *          calibrated first), then routes received packets to the core.
 *   close  Routes received packets away from the core again and sends one
 *          HCI Reset, which stops scanning and puts the link layer in
 *          standby. The controller stays enabled:
 *          esp_bt_controller_disable() does not work under this OS layer
 *          (it needs task deletion). The memory the controller took at the
 *          first open stays allocated until reboot.
 *   send   Called by the core from its work queues. The payload may only be
 *          called from a radio task (its own stack, F registers), so the
 *          packet goes on a queue and one radio thread, "s31r/bt", passes it
 *          on. That thread also runs open and close.
 *   receive  s31k_bt_rx() is called from the controller task (or, should
 *          the library ever do so, from an interrupt handler). The packet is
 *          copied into a FIFO there and nothing else; a second thread,
 *          "s31r/btrx" on the other CPU, makes the skb and calls
 *          hci_recv_frame().
 *
 * Flow control. esp_vhci_host_send_packet() asserts when the controller has
 * no buffer for a command, and esp_vhci_host_check_send_available() is true
 * whenever the controller is enabled, so it says nothing. What the controller
 * does report is the command credit in every Command Complete and Command
 * Status event (Num_HCI_Command_Packets). The transmit thread keeps that
 * number and holds a command back while it is zero; a command that has
 * waited two seconds is dropped and counted, never forced. The core itself
 * sends one command at a time, so this only matters for a misbehaving raw
 * socket user or a controller that stopped answering. ACL data relies on the
 * core's own accounting against LE Read Buffer Size; no connection has been
 * made yet, so that path has never run.
 *
 * The public address is the one the controller reports (eFuse base address
 * plus one). The controller is LE only and says so in its features, so no
 * quirk is needed for that.
 */
#define pr_fmt(fmt) "s31radio: hci: " fmt

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/kfifo.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "esp32s31-radio.h"

#define S31H_REQ_NONE	0
#define S31H_REQ_OPEN	1
#define S31H_REQ_CLOSE	2
#define S31H_CREDIT_WAIT	(2 * HZ)
/* Largest H4 packet: type, ACL header, the controller's 517 byte buffers. */
#define S31H_MAX_PKT		1024
#define S31H_RXFIFO_SIZE	32768

struct s31h {
	struct hci_dev *hdev;
	struct task_struct *thread;
	wait_queue_head_t wq;
	struct sk_buff_head txq;
	struct mutex req_mutex;		/* one open or close at a time */
	struct completion req_done;
	int req, req_ret;
	bool running;			/* received packets go to the core */
	atomic_t credits;		/* commands the controller will take */
	unsigned long opens, closes, close_reset_failed;
	unsigned long tx_cmd, tx_acl, tx_err, tx_held, tx_dropped;
	struct task_struct *rx_thread;
	struct kfifo_rec_ptr_2 rxfifo;	/* H4 packets from the controller */
	spinlock_t rx_lock;
	unsigned long rx_evt, rx_acl, rx_bad, rx_nomem, rx_nop, rx_overrun, rx_stale;
	u64 rx_ns;			/* time spent in s31h_rx() */
	u32 rx_ns_max;
	bool start_evt_due;		/* this open enabled the controller */
};

static struct s31h *s31h;

bool s31h_running(void)
{
	return s31h && READ_ONCE(s31h->running);
}

/*
 * One H4 packet from the controller. True: taken, the raw path must not see
 * it. This runs in the controller task, between two radio events, so it only
 * copies the packet into a FIFO; s31h_rx_thread() on the other CPU makes the
 * skb and calls the core. Calling hci_recv_frame() from here took 420 us per
 * packet on average, this takes 210 us.
 */
bool s31h_rx(const u8 *p, u32 len)
{
	struct s31h *h = s31h;
	u64 t0;
	u32 ns;

	if (!h || !READ_ONCE(h->running))
		return false;
	t0 = ktime_get_ns();
	if (len < 3 || len > S31H_MAX_PKT ||
	    (p[0] != HCI_EVENT_PKT && p[0] != HCI_ACLDATA_PKT && p[0] != HCI_ISODATA_PKT)) {
		h->rx_bad++;
		h->hdev->stat.err_rx++;
		return true;
	}
	if (p[0] == HCI_EVENT_PKT) {
		/* Num_HCI_Command_Packets of Command Complete and Command Status. */
		if (p[1] == HCI_EV_CMD_COMPLETE && len >= 4) {
			atomic_set(&h->credits, p[3]);
			wake_up(&h->wq);
			/*
			 * When its task starts, once per boot, the controller
			 * sends a Command Complete for opcode 0 without a status
			 * byte. The core has no use for it and logs an error.
			 */
			if (len == 6 && !p[4] && !p[5] && h->start_evt_due) {
				h->start_evt_due = false;
				h->rx_nop++;
				return true;
			}
		} else if (p[1] == HCI_EV_CMD_STATUS && len >= 5) {
			atomic_set(&h->credits, p[4]);
			wake_up(&h->wq);
		}
		h->rx_evt++;
	} else {
		h->rx_acl++;
	}
	if (!kfifo_in_spinlocked(&h->rxfifo, p, len, &h->rx_lock)) {
		/* The host side has not run for a long time. */
		h->rx_overrun++;
		h->hdev->stat.err_rx++;
	}
	wake_up_process(h->rx_thread);
	ns = ktime_get_ns() - t0;
	h->rx_ns += ns;
	if (ns > h->rx_ns_max)
		h->rx_ns_max = ns;
	return true;
}

static int s31h_rx_thread(void *arg)
{
	struct s31h *h = arg;
	struct sk_buff *skb;
	unsigned int len;
	u8 *buf;

	buf = kmalloc(S31H_MAX_PKT, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	for (;;) {
		set_current_state(TASK_IDLE);
		if (kfifo_is_empty(&h->rxfifo))
			schedule();
		__set_current_state(TASK_RUNNING);
		while ((len = kfifo_out(&h->rxfifo, buf, S31H_MAX_PKT)) != 0) {
			/* Left over from before a close: not for the core. */
			if (!READ_ONCE(h->running)) {
				h->rx_stale++;
				continue;
			}
			skb = bt_skb_alloc(len - 1, GFP_KERNEL);
			if (!skb) {
				h->rx_nomem++;
				h->hdev->stat.err_rx++;
				continue;
			}
			hci_skb_pkt_type(skb) = buf[0];
			skb_put_data(skb, buf + 1, len - 1);
			h->hdev->stat.byte_rx += len;
			hci_recv_frame(h->hdev, skb);
		}
	}
	return 0;
}

/* With running off nothing new is queued and the receive thread discards. */
static void s31h_rx_drain(struct s31h *h)
{
	int tries = 200;

	while (!kfifo_is_empty(&h->rxfifo) && tries--) {
		wake_up_process(h->rx_thread);
		msleep(5);
	}
}

static void s31h_tx_one(struct s31h *h, struct sk_buff *skb)
{
	int r;

	if (!READ_ONCE(h->running) || skb_linearize(skb) || skb->len > 0xffff)
		goto drop;
	if (skb->data[0] == HCI_COMMAND_PKT) {
		if (atomic_read(&h->credits) <= 0) {
			h->tx_held++;
			wait_event_idle_timeout(h->wq, atomic_read(&h->credits) > 0 ||
						READ_ONCE(h->req), S31H_CREDIT_WAIT);
			if (atomic_read(&h->credits) <= 0) {
				pr_warn_ratelimited("command 0x%04x dropped: the controller gave no command credit\n",
						    skb->len >= 3 ? skb->data[1] | skb->data[2] << 8 : 0);
				goto drop;
			}
		}
		atomic_dec(&h->credits);
		h->tx_cmd++;
	} else {
		h->tx_acl++;
	}
	r = s31b_hci_send(skb->data, skb->len);
	if (r) {
		pr_warn_ratelimited("packet type %u of %u bytes not sent: 0x%x\n", skb->data[0],
				    skb->len, r);
		goto drop;
	}
	h->hdev->stat.byte_tx += skb->len;
	kfree_skb(skb);
	return;
drop:
	h->tx_err++;
	h->tx_dropped++;
	h->hdev->stat.err_tx++;
	kfree_skb(skb);
}

static int s31h_do_open(struct s31h *h)
{
	bool enables;
	int r;

	mutex_lock(&s31r_lock);
	enables = s31b_status() < 2;
	r = s31b_bringup();
	if (!r) {
		s31h_rx_drain(h);
		h->start_evt_due = enables;
		skb_queue_purge(&h->txq);
		/*
		 * One command may always be sent to a controller that is idle;
		 * the first Command Complete brings the real number.
		 */
		atomic_set(&h->credits, 1);
		WRITE_ONCE(h->running, true);
		h->opens++;
	}
	mutex_unlock(&s31r_lock);
	return r;
}

static int s31h_do_close(struct s31h *h)
{
	mutex_lock(&s31r_lock);
	WRITE_ONCE(h->running, false);
	skb_queue_purge(&h->txq);
	s31h_rx_drain(h);
	h->closes++;
	/* The controller cannot be disabled; a reset stops whatever it was doing. */
	if (s31b_reset_quiet()) {
		h->close_reset_failed++;
		pr_warn("HCI Reset at close failed; the controller may still be scanning\n");
	}
	mutex_unlock(&s31r_lock);
	return 0;
}

/* A radio task for good: every call into the controller is made from here. */
static long s31h_loop(void *arg)
{
	struct s31h *h = arg;
	struct sk_buff *skb;
	int req;

	for (;;) {
		wait_event_idle(h->wq, READ_ONCE(h->req) || !skb_queue_empty(&h->txq));
		req = READ_ONCE(h->req);
		if (req) {
			h->req_ret = req == S31H_REQ_OPEN ? s31h_do_open(h) : s31h_do_close(h);
			WRITE_ONCE(h->req, S31H_REQ_NONE);
			complete(&h->req_done);
			continue;
		}
		skb = skb_dequeue(&h->txq);
		if (skb)
			s31h_tx_one(h, skb);
		cond_resched();
	}
	return 0;
}

static int s31h_thread(void *arg)
{
	int ret = s31k_run(s31h_loop, arg, NULL);

	pr_err("transmit thread could not start (%d)\n", ret);
	return ret;
}

static int s31h_request(struct s31h *h, int req)
{
	int ret;

	mutex_lock(&h->req_mutex);
	reinit_completion(&h->req_done);
	WRITE_ONCE(h->req, req);
	wake_up(&h->wq);
	wait_for_completion(&h->req_done);
	ret = h->req_ret;
	mutex_unlock(&h->req_mutex);
	return ret;
}

static int s31h_open(struct hci_dev *hdev)
{
	return s31h_request(hci_get_drvdata(hdev), S31H_REQ_OPEN) ? -EIO : 0;
}

static int s31h_close(struct hci_dev *hdev)
{
	return s31h_request(hci_get_drvdata(hdev), S31H_REQ_CLOSE);
}

static int s31h_flush(struct hci_dev *hdev)
{
	struct s31h *h = hci_get_drvdata(hdev);

	skb_queue_purge(&h->txq);
	return 0;
}

/* Process context (the core's work queues), but not a radio task: queue only. */
static int s31h_send(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct s31h *h = hci_get_drvdata(hdev);
	u8 type = hci_skb_pkt_type(skb);

	switch (type) {
	case HCI_COMMAND_PKT:
		hdev->stat.cmd_tx++;
		break;
	case HCI_ACLDATA_PKT:
		hdev->stat.acl_tx++;
		break;
	default:
		/* No SCO in an LE controller; ISO is not wired up yet. */
		return -EILSEQ;
	}
	if (!READ_ONCE(h->running))
		return -ENETDOWN;
	memcpy(skb_push(skb, 1), &type, 1);
	skb_queue_tail(&h->txq, skb);
	wake_up(&h->wq);
	return 0;
}

void s31h_stat(void)
{
	struct s31h *h = s31h;

	if (!h)
		return;
	pr_info("stat: hci0 %s, %s, opens %lu, closes %lu (reset failed %lu), credits %d, tx queue %u\n",
		h->hdev ? "registered" : "not registered", h->running ? "open" : "closed",
		h->opens, h->closes, h->close_reset_failed, atomic_read(&h->credits),
		skb_queue_len(&h->txq));
	pr_info("stat: tx commands %lu, acl %lu, held for credit %lu, dropped %lu; rx events %lu, acl %lu, bad %lu, no memory %lu, fifo full %lu, discarded after close %lu, start-up event swallowed %lu\n",
		h->tx_cmd, h->tx_acl, h->tx_held, h->tx_dropped, h->rx_evt, h->rx_acl,
		h->rx_bad, h->rx_nomem, h->rx_overrun, h->rx_stale, h->rx_nop);
	pr_info("stat: time in the receive call: %llu us in all, %u us longest\n",
		div_u64(h->rx_ns, 1000), h->rx_ns_max / 1000);
}

/* Registering makes the core power the device on once: that runs open. */
int s31h_register(void)
{
	struct s31h *h = s31h;
	struct hci_dev *hdev;
	int ret;

	if (!h)
		return -ENODEV;
	if (h->hdev)
		return -EALREADY;
	hdev = hci_alloc_dev();
	if (!hdev)
		return -ENOMEM;
	hdev->bus = HCI_VIRTUAL;
	hci_set_drvdata(hdev, h);
	hdev->open = s31h_open;
	hdev->close = s31h_close;
	hdev->flush = s31h_flush;
	hdev->send = s31h_send;
	h->hdev = hdev;
	ret = hci_register_dev(hdev);
	if (ret < 0) {
		h->hdev = NULL;
		hci_free_dev(hdev);
		pr_err("hci_register_dev failed (%d)\n", ret);
		return ret;
	}
	pr_info("%s registered\n", hdev->name);
	return 0;
}

int s31h_init(void)
{
	struct s31h *h;
	unsigned int cpu;
	int ret;

	h = kzalloc(sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	init_waitqueue_head(&h->wq);
	skb_queue_head_init(&h->txq);
	mutex_init(&h->req_mutex);
	init_completion(&h->req_done);
	spin_lock_init(&h->rx_lock);
	ret = kfifo_alloc(&h->rxfifo, S31H_RXFIFO_SIZE, GFP_KERNEL);
	if (ret)
		goto err_free;
	h->thread = kthread_create(s31h_thread, h, "s31r/bt");
	if (IS_ERR(h->thread)) {
		ret = PTR_ERR(h->thread);
		goto err_fifo;
	}
	kthread_bind(h->thread, s31k_radio_cpu());
	h->rx_thread = kthread_create(s31h_rx_thread, h, "s31r/btrx");
	if (IS_ERR(h->rx_thread)) {
		ret = PTR_ERR(h->rx_thread);
		kthread_stop(h->thread);
		goto err_fifo;
	}
	/* Away from the radio CPU when there is another one. */
	cpu = cpumask_any_but(cpu_online_mask, s31k_radio_cpu());
	if (cpu < nr_cpu_ids)
		kthread_bind(h->rx_thread, cpu);
	s31h = h;
	wake_up_process(h->thread);
	wake_up_process(h->rx_thread);
	if (IS_ENABLED(CONFIG_ESP32S31_RADIO_BT_HCI_DEFER))
		return 0;
	return s31h_register();

err_fifo:
	kfifo_free(&h->rxfifo);
err_free:
	kfree(h);
	return ret;
}
