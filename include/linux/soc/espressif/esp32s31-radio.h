/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * What the ESP32-S31 radio driver (drivers/platform/espressif) offers to
 * other drivers.
 */
#ifndef _LINUX_SOC_ESPRESSIF_ESP32S31_RADIO_H
#define _LINUX_SOC_ESPRESSIF_ESP32S31_RADIO_H

#include <linux/kconfig.h>

#if IS_ENABLED(CONFIG_ESP32S31_RADIO_CFG80211)
/*
 * Critical temperature: close the Wi-Fi interface (transmitter and PHY off)
 * and keep it closed until the next boot. May sleep; takes rtnl.
 */
void esp32s31_radio_thermal_off(void);
#else
static inline void esp32s31_radio_thermal_off(void) { }
#endif

#endif
