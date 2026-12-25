/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _SC2331_H
#define _SC2331_H

#include <linux/bits.h>
#include <linux/if_ether.h>
#include <linux/mutex.h>
#include <linux/types.h>

struct gpio_desc;
struct sc2331;
struct sc2331_bt;
struct sdio_func;

/* SDIO channels, named from the host's side; 0 to 2 are free for sending */
#define SC2331_CHN_CONFIG	0
#define SC2331_CHN_FW_TX	3
#define SC2331_CHN_WLAN_RX0	8
#define SC2331_CHN_WLAN_RX1	9
#define SC2331_CHN_FW_RX	12
#define SC2331_CHN_ASSERT	13

struct sc2331_sdio {
	struct sdio_func *func;
	struct gpio_desc *wake;		/* a rising edge wakes the chip */
	struct gpio_desc *wake_ack;	/* pulses once it is awake */
	unsigned long awake_until;	/* jiffies */
	struct mutex wake_lock;		/* WLAN and Bluetooth both wake it */
	int irq;
	u8 mac[ETH_ALEN];		/* zero without one in the device tree */
	struct sc2331 *wlan;
	struct sc2331_bt *bt;
};

int sc2331_chn_status(struct sc2331_sdio *sdio, u16 *status);
int sc2331_chn_len(struct sc2331_sdio *sdio, unsigned int chn);
int sc2331_chn_read(struct sc2331_sdio *sdio, unsigned int chn, void *buf, int len);
int sc2331_chn_write(struct sc2331_sdio *sdio, unsigned int chn, const void *buf,
		     int len);
int sc2331_wake(struct sc2331_sdio *sdio);

int sc2331_fw_start(struct sc2331_sdio *sdio);

struct sc2331 *sc2331_wlan_register(struct sc2331_sdio *sdio);
void sc2331_wlan_unregister(struct sc2331 *sc);
void sc2331_wlan_irq(struct sc2331 *sc);
void sc2331_wlan_suspend(struct sc2331 *sc);
void sc2331_wlan_resume(struct sc2331 *sc);

#endif
