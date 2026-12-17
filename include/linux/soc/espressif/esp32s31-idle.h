/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_ESPRESSIF_ESP32S31_IDLE_H
#define __LINUX_SOC_ESPRESSIF_ESP32S31_IDLE_H

#include <linux/types.h>

#ifdef CONFIG_ESP32S31_CPUIDLE
void esp32s31_idlefreq_inhibit(bool on);
#else
static inline void esp32s31_idlefreq_inhibit(bool on) { }
#endif

#endif
