/* SPDX-License-Identifier: GPL-2.0 */
/* What the drivers of the Spreadtrum SC2331 WLAN/Bluetooth chip share */
#ifndef LINUX_MMC_SC2331_H
#define LINUX_MMC_SC2331_H

#include <linux/auxiliary_bus.h>
#include <linux/container_of.h>
#include <linux/kconfig.h>

struct mmc_host;
struct serdev_device;

/**
 * struct sc2331_bt - Bluetooth of the chip, there while its firmware runs
 * @adev: auxiliary device "sc2331.bt"
 * @uart: carries HCI, closed when the device appears
 * @wake: wakes the chip or keeps it awake for some 100 ms more, may sleep
 */
struct sc2331_bt {
	struct auxiliary_device adev;
	struct serdev_device *uart;
	int (*wake)(struct sc2331_bt *bt);
};

#define to_sc2331_bt(a) container_of(a, struct sc2331_bt, adev)

#if IS_REACHABLE(CONFIG_PWRSEQ_SC2331)
struct serdev_device *mmc_pwrseq_sc2331_uart(struct mmc_host *host);
#else
static inline struct serdev_device *mmc_pwrseq_sc2331_uart(struct mmc_host *host)
{
	return NULL;
}
#endif

#endif
