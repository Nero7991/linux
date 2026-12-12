/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The critical section of the ESP32-S31 radio libraries.
 *
 * The libraries (drivers/platform/espressif) access the analog I2C master
 * and a few shared analog blocks inside their own critical section. A driver
 * that touches the same hardware takes it through these helpers. Without the
 * radio driver nothing else uses that hardware and a local lock is enough.
 *
 * The section disables interrupts; keep it to a few register accesses.
 */
#ifndef _LINUX_SOC_ESPRESSIF_ESP32S31_CRIT_H
#define _LINUX_SOC_ESPRESSIF_ESP32S31_CRIT_H

#include <linux/kconfig.h>

#if IS_ENABLED(CONFIG_ESP32S31_RADIO)

void s31k_crit_enter(void);
void s31k_crit_exit(void);

static inline void esp32s31_crit_enter(void)
{
	s31k_crit_enter();
}

static inline void esp32s31_crit_exit(void)
{
	s31k_crit_exit();
}

#else

#include <linux/preempt.h>

/* Callers serialise among themselves; this only keeps the sequence short. */
static inline void esp32s31_crit_enter(void)
{
	preempt_disable();
}

static inline void esp32s31_crit_exit(void)
{
	preempt_enable();
}

#endif

#endif
