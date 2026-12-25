// SPDX-License-Identifier: GPL-2.0
/*
 * SDIO side of the Spreadtrum SC2331 ("Marlin") WLAN/Bluetooth chip, after
 * the vendor's drivers/misc/sdiodev/sdio_dev.c.
 *
 * The chip exposes 16 numbered channels:
 *  - function 0, 0x840 and 0x841: bit n is set while channel n is active,
 *    that is, has something to read or a write in progress
 *  - function 0, 0x800 + 4n: 24-bit length of channel n
 *  - function 1: the data, with the channel number as the address of a FIFO
 *
 * It raises a GPIO of its own instead of the SDIO interrupt when it has
 * something to say, and sleeps when idle, see sc2331_wake().
 *
 * Bluetooth is in the same firmware but on the chip's UART. It has a driver of
 * its own, for the auxiliary device this one creates.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include <linux/mmc/sc2331.h>
#include <linux/mmc/sdio_func.h>
#include <linux/mmc/sdio_ids.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_net.h>
#include <linux/pm.h>
#include <linux/serdev.h>
#include <linux/slab.h>

#include "sc2331.h"

#define SC2331_BLOCK_SIZE	512
#define SC2331_AWAKE_MS		350

#define SC2331_REG_STATUS_LO	0x840
#define SC2331_REG_STATUS_HI	0x841
#define SC2331_REG_LEN(chn)	(0x800 + 4 * (chn))

/* A register byte of 0xff means that the chip did not answer */
static int sc2331_read_regs(struct sc2331_sdio *sdio, unsigned int reg, u8 *buf,
			    unsigned int n)
{
	unsigned int i;
	int ret = 0;

	sdio_claim_host(sdio->func);
	for (i = 0; i < n && !ret; i++) {
		buf[i] = sdio_f0_readb(sdio->func, reg + i, &ret);
		if (!ret && buf[i] == 0xff)
			ret = -EIO;
	}
	sdio_release_host(sdio->func);
	return ret;
}

int sc2331_chn_status(struct sc2331_sdio *sdio, u16 *status)
{
	u8 b[2];
	int ret;

	BUILD_BUG_ON(SC2331_REG_STATUS_HI != SC2331_REG_STATUS_LO + 1);
	ret = sc2331_read_regs(sdio, SC2331_REG_STATUS_LO, b, sizeof(b));
	if (!ret)
		*status = b[0] | b[1] << 8;
	return ret;
}

int sc2331_chn_len(struct sc2331_sdio *sdio, unsigned int chn)
{
	u8 b[3];
	int ret;

	ret = sc2331_read_regs(sdio, SC2331_REG_LEN(chn), b, sizeof(b));
	return ret ?: b[0] | b[1] << 8 | b[2] << 16;
}

int sc2331_chn_read(struct sc2331_sdio *sdio, unsigned int chn, void *buf, int len)
{
	int ret;

	sdio_claim_host(sdio->func);
	ret = sdio_readsb(sdio->func, buf, chn, len);
	sdio_release_host(sdio->func);
	return ret;
}

int sc2331_chn_write(struct sc2331_sdio *sdio, unsigned int chn, const void *buf,
		     int len)
{
	int ret;

	sdio_claim_host(sdio->func);
	ret = sdio_writesb(sdio->func, chn, (void *)buf, len);
	sdio_release_host(sdio->func);
	return ret;
}

/*
 * The chip goes to sleep on its own and does not answer on SDIO then. A rising
 * edge on "wake" keeps it awake for at least half a second, which it confirms
 * with a pulse on "wake-ack"; a high level on "wake" has no effect.
 */
int sc2331_wake(struct sc2331_sdio *sdio)
{
	int ack, ret;

	guard(mutex)(&sdio->wake_lock);

	if (time_before(jiffies, sdio->awake_until) ||
	    gpiod_get_value_cansleep(sdio->wake_ack))
		return 0;

	gpiod_set_value_cansleep(sdio->wake, 1);
	ret = read_poll_timeout(gpiod_get_value_cansleep, ack, ack, 200,
				100 * USEC_PER_MSEC, false, sdio->wake_ack);
	gpiod_set_value_cansleep(sdio->wake, 0);
	if (!ret)
		sdio->awake_until = jiffies + msecs_to_jiffies(SC2331_AWAKE_MS);
	return ret;
}

static int sc2331_bt_wake(struct sc2331_bt *bt)
{
	return sc2331_wake(dev_get_drvdata(bt->adev.dev.parent));
}

static void sc2331_bt_release(struct device *dev)
{
	struct sc2331_bt *bt = to_sc2331_bt(to_auxiliary_dev(dev));

	of_node_put(dev->of_node);
	kfree(bt);
}

/* WLAN works without Bluetooth, so nothing here is fatal */
static void sc2331_bt_register(struct sc2331_sdio *sdio)
{
	struct device *dev = &sdio->func->dev;
	struct serdev_device *uart;
	struct device_node *np;
	struct sc2331_bt *bt;
	int ret;

	uart = mmc_pwrseq_sc2331_uart(sdio->func->card->host);
	if (!uart)
		return;
	np = of_get_child_by_name(uart->dev.of_node, "bluetooth");
	if (!np)
		return;

	bt = kzalloc_obj(*bt);
	if (!bt) {
		of_node_put(np);
		return;
	}
	bt->uart = uart;
	bt->wake = sc2331_bt_wake;
	bt->adev.name = "bt";
	bt->adev.dev.parent = dev;
	bt->adev.dev.release = sc2331_bt_release;
	device_set_node(&bt->adev.dev, of_fwnode_handle(np));

	ret = auxiliary_device_init(&bt->adev);
	if (ret) {
		of_node_put(np);
		kfree(bt);
		goto err;
	}
	ret = auxiliary_device_add(&bt->adev);
	if (ret) {
		auxiliary_device_uninit(&bt->adev);
		goto err;
	}
	sdio->bt = bt;
	return;

err:
	dev_err(dev, "failed to add the Bluetooth device: %d\n", ret);
}

static void sc2331_bt_unregister(struct sc2331_sdio *sdio)
{
	if (!sdio->bt)
		return;
	auxiliary_device_delete(&sdio->bt->adev);
	auxiliary_device_uninit(&sdio->bt->adev);
}

static irqreturn_t sc2331_irq(int irq, void *data)
{
	struct sc2331_sdio *sdio = data;

	sc2331_wlan_irq(sdio->wlan);
	return IRQ_HANDLED;
}

static int sc2331_probe(struct sdio_func *func, const struct sdio_device_id *id)
{
	struct device *dev = &func->dev;
	struct sc2331_sdio *sdio;
	int ret;

	if (func->num != 1 || !dev->of_node)
		return -ENODEV;

	sdio = devm_kzalloc(dev, sizeof(*sdio), GFP_KERNEL);
	if (!sdio)
		return -ENOMEM;
	sdio->func = func;
	sdio->awake_until = jiffies;
	ret = devm_mutex_init(dev, &sdio->wake_lock);
	if (ret)
		return ret;
	sdio_set_drvdata(func, sdio);

	/* low until the firmware runs: it does not start with the line high */
	sdio->wake = devm_gpiod_get(dev, "wake", GPIOD_OUT_LOW);
	if (IS_ERR(sdio->wake))
		return dev_err_probe(dev, PTR_ERR(sdio->wake), "no wake GPIO\n");
	sdio->wake_ack = devm_gpiod_get(dev, "wake-ack", GPIOD_IN);
	if (IS_ERR(sdio->wake_ack))
		return dev_err_probe(dev, PTR_ERR(sdio->wake_ack), "no wake-ack GPIO\n");
	sdio->irq = of_irq_get(dev->of_node, 0);
	if (sdio->irq <= 0)
		return dev_err_probe(dev, sdio->irq ?: -ENXIO, "no interrupt\n");

	/* before the firmware starts: the chip takes it once per power-up */
	ret = of_get_mac_address(dev->of_node, sdio->mac);
	if (ret == -EPROBE_DEFER)
		return dev_err_probe(dev, ret, "no MAC address yet\n");

	/* the vendor kernel sends 512 bytes as a block, never in byte mode */
	func->card->quirks |= MMC_QUIRK_BROKEN_BYTE_MODE_512;

	sdio_claim_host(func);
	ret = sdio_enable_func(func);
	if (!ret)
		ret = sdio_set_block_size(func, SC2331_BLOCK_SIZE);
	sdio_release_host(func);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable the function\n");

	ret = sc2331_fw_start(sdio);
	if (ret)
		goto err_disable;

	sdio->wlan = sc2331_wlan_register(sdio);
	if (IS_ERR(sdio->wlan)) {
		ret = PTR_ERR(sdio->wlan);
		goto err_disable;
	}

	ret = request_irq(sdio->irq, sc2331_irq, 0, "sc2331", sdio);
	if (ret) {
		dev_err(dev, "failed to request the interrupt: %d\n", ret);
		goto err_unregister;
	}

	sc2331_bt_register(sdio);
	return 0;

err_unregister:
	sc2331_wlan_unregister(sdio->wlan);
err_disable:
	sdio_claim_host(func);
	sdio_disable_func(func);
	sdio_release_host(func);
	return ret;
}

static void sc2331_remove(struct sdio_func *func)
{
	struct sc2331_sdio *sdio = sdio_get_drvdata(func);

	sc2331_bt_unregister(sdio);
	free_irq(sdio->irq, sdio);
	sc2331_wlan_unregister(sdio->wlan);
	sdio_claim_host(func);
	sdio_disable_func(func);
	sdio_release_host(func);
}

static int sc2331_suspend(struct device *dev)
{
	struct sdio_func *func = dev_to_sdio_func(dev);
	struct sc2331_sdio *sdio = sdio_get_drvdata(func);
	int ret;

	/* without power the chip would lose its firmware */
	ret = sdio_set_host_pm_flags(func, MMC_PM_KEEP_POWER);
	if (ret) {
		dev_err(dev, "the host can't keep the chip powered: %d\n", ret);
		return ret;
	}

	disable_irq(sdio->irq);
	sc2331_wlan_suspend(sdio->wlan);
	return 0;
}

static int sc2331_resume(struct device *dev)
{
	struct sc2331_sdio *sdio = sdio_get_drvdata(dev_to_sdio_func(dev));

	sc2331_wlan_resume(sdio->wlan);
	enable_irq(sdio->irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sc2331_pm_ops, sc2331_suspend, sc2331_resume);

static const struct sdio_device_id sc2331_ids[] = {
	{ SDIO_DEVICE(0x0000, 0x2331) },
	{ }
};
MODULE_DEVICE_TABLE(sdio, sc2331_ids);

static struct sdio_driver sc2331_driver = {
	.name = "sc2331",
	.id_table = sc2331_ids,
	.probe = sc2331_probe,
	.remove = sc2331_remove,
	.drv = {
		.pm = pm_sleep_ptr(&sc2331_pm_ops),
	},
};
module_sdio_driver(sc2331_driver);

MODULE_DESCRIPTION("Spreadtrum SC2331 (Marlin) SDIO WLAN");
MODULE_LICENSE("GPL");
