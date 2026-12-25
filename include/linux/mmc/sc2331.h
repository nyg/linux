/* SPDX-License-Identifier: GPL-2.0 */
/* What the drivers of the Spreadtrum SC2331 WLAN/Bluetooth chip share */
#ifndef LINUX_MMC_SC2331_H
#define LINUX_MMC_SC2331_H

#include <linux/kconfig.h>

struct mmc_host;
struct serdev_device;

#if IS_REACHABLE(CONFIG_PWRSEQ_SC2331)
struct serdev_device *mmc_pwrseq_sc2331_uart(struct mmc_host *host);
#else
static inline struct serdev_device *mmc_pwrseq_sc2331_uart(struct mmc_host *host)
{
	return NULL;
}
#endif

#endif
