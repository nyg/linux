// SPDX-License-Identifier: GPL-2.0
/*
 * Power sequence of the Spreadtrum SC2331 ("Marlin") WLAN/Bluetooth chip.
 *
 * The chip shows up on its SDIO bus only once a small first-stage loader
 * (FDL1) runs on it. After a reset its boot ROM takes that loader over the
 * UART, in the Spreadtrum BSL protocol: frames of
 *
 *	0x7e, be16 type, be16 length, payload, be16 CRC, 0x7e
 *
 * with 0x7e and 0x7d escaped in between, each answered with an ACK frame.
 * The WLAN driver loads the main firmware through FDL1 over SDIO. That firmware
 * uses the same UART for Bluetooth, see mmc_pwrseq_sc2331_uart().
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/crc-itu-t.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/mmc/host.h>
#include <linux/mmc/sc2331.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/serdev.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>

#include "pwrseq.h"

#define BSL_FLAG		0x7e
#define BSL_ESCAPE		0x7d
#define BSL_ESCAPE_XOR		0x20

#define BSL_CMD_CONNECT		0x00
#define BSL_CMD_START_DATA	0x01
#define BSL_CMD_MIDST_DATA	0x02
#define BSL_CMD_END_DATA	0x03
#define BSL_CMD_EXEC_DATA	0x04
#define BSL_REP_ACK		0x80
#define BSL_REP_VER		0x81

#define BSL_HDR_LEN		4
#define BSL_CRC_LEN		2
#define BSL_MAX_DATA		512
#define BSL_RAW_LEN		(BSL_HDR_LEN + BSL_MAX_DATA + BSL_CRC_LEN)

#define SC2331_BAUD		115200
#define SC2331_SYNC_RETRIES	100
#define SC2331_SYNC_MS		10
#define SC2331_ACK_MS		1000

/* FDL1 is linked to this address in the chip's RAM */
#define SC2331_FDL_ADDR		0x80000000
#define SC2331_FDL_MAX_SIZE	SZ_64K
#define SC2331_FDL_NAME		"sprd/sc2331-fdl.bin"

struct mmc_pwrseq_sc2331 {
	struct mmc_pwrseq pwrseq;
	struct serdev_device *serdev;
	struct gpio_desc *reset;
	struct clk *clk;
	struct regulator_bulk_data supplies[2];
	const char *fdl_name;
	bool on;

	/* rx_lock: the received frame, filled by the UART's receive callback */
	spinlock_t rx_lock;
	struct completion rx_done;
	unsigned int rx_len;
	bool rx_active, rx_escaped, rx_ready;
	u8 rx[BSL_RAW_LEN];

	u8 raw[BSL_RAW_LEN];
	u8 tx[2 * BSL_RAW_LEN + 2];
};

#define to_pwrseq_sc2331(p) container_of(p, struct mmc_pwrseq_sc2331, pwrseq)

static size_t sc2331_receive_buf(struct serdev_device *serdev, const u8 *data,
				 size_t count)
{
	struct mmc_pwrseq_sc2331 *seq = serdev_device_get_drvdata(serdev);
	unsigned long flags;
	size_t i;

	spin_lock_irqsave(&seq->rx_lock, flags);
	for (i = 0; i < count && !seq->rx_ready; i++) {
		u8 byte = data[i];

		if (byte == BSL_FLAG) {
			if (seq->rx_active && seq->rx_len) {
				seq->rx_ready = true;
				complete(&seq->rx_done);
			}
			seq->rx_active = true;
			seq->rx_escaped = false;
			if (!seq->rx_ready)
				seq->rx_len = 0;
			continue;
		}
		if (!seq->rx_active)
			continue;
		if (byte == BSL_ESCAPE) {
			seq->rx_escaped = true;
			continue;
		}
		if (seq->rx_escaped) {
			byte ^= BSL_ESCAPE_XOR;
			seq->rx_escaped = false;
		}
		if (seq->rx_len == sizeof(seq->rx)) {
			seq->rx_active = false;
			seq->rx_len = 0;
			continue;
		}
		seq->rx[seq->rx_len++] = byte;
	}
	spin_unlock_irqrestore(&seq->rx_lock, flags);

	return count;
}

static const struct serdev_device_ops sc2331_serdev_ops = {
	.receive_buf = sc2331_receive_buf,
	.write_wakeup = serdev_device_write_wakeup,
};

static void sc2331_rx_reset(struct mmc_pwrseq_sc2331 *seq)
{
	unsigned long flags;

	spin_lock_irqsave(&seq->rx_lock, flags);
	seq->rx_len = 0;
	seq->rx_active = false;
	seq->rx_escaped = false;
	seq->rx_ready = false;
	reinit_completion(&seq->rx_done);
	spin_unlock_irqrestore(&seq->rx_lock, flags);
}

/* The type of the frame the chip answered with, or a negative error */
static int sc2331_wait_reply(struct mmc_pwrseq_sc2331 *seq, unsigned int ms)
{
	unsigned int len;

	if (!wait_for_completion_timeout(&seq->rx_done, msecs_to_jiffies(ms)))
		return -ETIMEDOUT;

	/* the receive callback leaves the frame alone while rx_ready is set */
	len = seq->rx_len;
	if (len < BSL_HDR_LEN + BSL_CRC_LEN ||
	    len != BSL_HDR_LEN + get_unaligned_be16(seq->rx + 2) + BSL_CRC_LEN ||
	    crc_itu_t(0, seq->rx, len - BSL_CRC_LEN) !=
	    get_unaligned_be16(seq->rx + len - BSL_CRC_LEN))
		return -EBADMSG;

	return get_unaligned_be16(seq->rx);
}

static int sc2331_write(struct mmc_pwrseq_sc2331 *seq, const u8 *buf, size_t len)
{
	ssize_t ret;

	ret = serdev_device_write(seq->serdev, buf, len, HZ);
	if (ret < 0)
		return ret;
	if (ret != len)
		return -EIO;
	serdev_device_wait_until_sent(seq->serdev, HZ);
	return 0;
}

static int sc2331_command(struct mmc_pwrseq_sc2331 *seq, u16 type,
			  const void *data, u16 len)
{
	unsigned int raw_len = BSL_HDR_LEN + len, tx_len = 0, i;
	int ret;

	put_unaligned_be16(type, seq->raw);
	put_unaligned_be16(len, seq->raw + 2);
	if (len)
		memcpy(seq->raw + BSL_HDR_LEN, data, len);
	put_unaligned_be16(crc_itu_t(0, seq->raw, raw_len), seq->raw + raw_len);
	raw_len += BSL_CRC_LEN;

	seq->tx[tx_len++] = BSL_FLAG;
	for (i = 0; i < raw_len; i++) {
		u8 byte = seq->raw[i];

		if (byte == BSL_FLAG || byte == BSL_ESCAPE) {
			seq->tx[tx_len++] = BSL_ESCAPE;
			byte ^= BSL_ESCAPE_XOR;
		}
		seq->tx[tx_len++] = byte;
	}
	seq->tx[tx_len++] = BSL_FLAG;

	sc2331_rx_reset(seq);
	ret = sc2331_write(seq, seq->tx, tx_len);
	if (!ret)
		ret = sc2331_wait_reply(seq, SC2331_ACK_MS);
	if (ret >= 0 && ret != BSL_REP_ACK) {
		dev_err(&seq->serdev->dev, "command %u refused: %#x\n", type, ret);
		return -EREMOTEIO;
	}
	return ret < 0 ? ret : 0;
}

/* The boot ROM measures the baud rate on the flags and answers with its version */
static int sc2331_sync(struct mmc_pwrseq_sc2331 *seq)
{
	const u8 flag = BSL_FLAG;
	int i, ret;

	sc2331_rx_reset(seq);
	for (i = 0; i < SC2331_SYNC_RETRIES; i++) {
		ret = sc2331_write(seq, &flag, 1);
		if (ret)
			return ret;
		ret = sc2331_wait_reply(seq, SC2331_SYNC_MS);
		if (ret == BSL_REP_VER)
			return 0;
		/* the version may still be on its way after a timeout */
		if (ret != -ETIMEDOUT)
			sc2331_rx_reset(seq);
	}
	return -ETIMEDOUT;
}

static int sc2331_load_fdl(struct mmc_pwrseq_sc2331 *seq)
{
	const struct firmware *fw;
	size_t pos, chunk;
	__be32 start[2];
	int ret;

	ret = request_firmware(&fw, seq->fdl_name, &seq->serdev->dev);
	if (ret)
		return ret;
	if (!fw->size || fw->size > SC2331_FDL_MAX_SIZE) {
		ret = -EINVAL;
		goto out;
	}

	ret = sc2331_sync(seq);
	if (!ret)
		ret = sc2331_command(seq, BSL_CMD_CONNECT, NULL, 0);
	start[0] = cpu_to_be32(SC2331_FDL_ADDR);
	start[1] = cpu_to_be32(fw->size);
	if (!ret)
		ret = sc2331_command(seq, BSL_CMD_START_DATA, start, sizeof(start));
	for (pos = 0; !ret && pos < fw->size; pos += chunk) {
		chunk = min_t(size_t, fw->size - pos, BSL_MAX_DATA);
		ret = sc2331_command(seq, BSL_CMD_MIDST_DATA, fw->data + pos, chunk);
	}
	if (!ret)
		ret = sc2331_command(seq, BSL_CMD_END_DATA, NULL, 0);
	if (!ret)
		ret = sc2331_command(seq, BSL_CMD_EXEC_DATA, NULL, 0);
out:
	release_firmware(fw);
	return ret;
}

static void mmc_pwrseq_sc2331_post_power_on(struct mmc_host *host)
{
	struct mmc_pwrseq_sc2331 *seq = to_pwrseq_sc2331(host->pwrseq);
	struct device *dev = &seq->serdev->dev;
	int ret;

	if (seq->on)
		return;

	ret = regulator_bulk_enable(ARRAY_SIZE(seq->supplies), seq->supplies);
	if (ret) {
		dev_err(dev, "failed to enable the supplies: %d\n", ret);
		return;
	}
	ret = clk_prepare_enable(seq->clk);
	if (ret) {
		dev_err(dev, "failed to enable the 32 kHz clock: %d\n", ret);
		regulator_bulk_disable(ARRAY_SIZE(seq->supplies), seq->supplies);
		return;
	}
	seq->on = true;

	/* the vendor's reset: released, asserted, released, 1 ms each */
	gpiod_set_value_cansleep(seq->reset, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(seq->reset, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(seq->reset, 0);
	usleep_range(1000, 2000);

	/* the Bluetooth driver leaves its own behind */
	serdev_device_set_drvdata(seq->serdev, seq);
	serdev_device_set_client_ops(seq->serdev, &sc2331_serdev_ops);
	ret = serdev_device_open(seq->serdev);
	if (ret) {
		dev_err(dev, "failed to open the UART: %d\n", ret);
		return;
	}
	serdev_device_set_baudrate(seq->serdev, SC2331_BAUD);
	serdev_device_set_flow_control(seq->serdev, false);
	ret = sc2331_load_fdl(seq);
	serdev_device_close(seq->serdev);
	if (ret) {
		dev_err(dev, "failed to start %s: %d\n", seq->fdl_name, ret);
		return;
	}

	dev_info(dev, "%s started\n", seq->fdl_name);
	/* until FDL1 has set up the SDIO side */
	msleep(100);
}

static void mmc_pwrseq_sc2331_power_off(struct mmc_host *host)
{
	struct mmc_pwrseq_sc2331 *seq = to_pwrseq_sc2331(host->pwrseq);

	if (!seq->on)
		return;

	gpiod_set_value_cansleep(seq->reset, 1);
	clk_disable_unprepare(seq->clk);
	regulator_bulk_disable(ARRAY_SIZE(seq->supplies), seq->supplies);
	seq->on = false;
}

static const struct mmc_pwrseq_ops mmc_pwrseq_sc2331_ops = {
	.post_power_on = mmc_pwrseq_sc2331_post_power_on,
	.power_off = mmc_pwrseq_sc2331_power_off,
};

/**
 * mmc_pwrseq_sc2331_uart() - the UART of the SC2331 on an SDIO host
 * @host: the host
 *
 * The caller may use it with its own client ops and driver data while the chip
 * is powered, that is, as long as the SDIO card is there.
 *
 * Return: the serdev device, or NULL if the host's chip is another one.
 */
struct serdev_device *mmc_pwrseq_sc2331_uart(struct mmc_host *host)
{
	if (!host->pwrseq || host->pwrseq->ops != &mmc_pwrseq_sc2331_ops)
		return NULL;
	return to_pwrseq_sc2331(host->pwrseq)->serdev;
}
EXPORT_SYMBOL_GPL(mmc_pwrseq_sc2331_uart);

static void mmc_pwrseq_sc2331_unregister(void *pwrseq)
{
	mmc_pwrseq_unregister(pwrseq);
}

static int mmc_pwrseq_sc2331_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct mmc_pwrseq_sc2331 *seq;
	int ret;

	seq = devm_kzalloc(dev, sizeof(*seq), GFP_KERNEL);
	if (!seq)
		return -ENOMEM;

	seq->serdev = serdev;
	spin_lock_init(&seq->rx_lock);
	init_completion(&seq->rx_done);

	seq->fdl_name = SC2331_FDL_NAME;
	of_property_read_string(dev->of_node, "firmware-name", &seq->fdl_name);

	seq->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(seq->reset))
		return dev_err_probe(dev, PTR_ERR(seq->reset), "no reset GPIO\n");

	seq->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(seq->clk))
		return dev_err_probe(dev, PTR_ERR(seq->clk), "no 32 kHz clock\n");

	seq->supplies[0].supply = "vddcon";
	seq->supplies[1].supply = "vddwifipa";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(seq->supplies), seq->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "no supplies\n");

	seq->pwrseq.dev = dev;
	seq->pwrseq.ops = &mmc_pwrseq_sc2331_ops;
	seq->pwrseq.owner = THIS_MODULE;
	ret = mmc_pwrseq_register(&seq->pwrseq);
	if (ret)
		return ret;
	return devm_add_action_or_reset(dev, mmc_pwrseq_sc2331_unregister,
					&seq->pwrseq);
}

static const struct of_device_id mmc_pwrseq_sc2331_of_match[] = {
	{ .compatible = "sprd,sc2331-pwrseq" },
	{ }
};
MODULE_DEVICE_TABLE(of, mmc_pwrseq_sc2331_of_match);

static struct serdev_device_driver mmc_pwrseq_sc2331_driver = {
	.probe = mmc_pwrseq_sc2331_probe,
	.driver = {
		.name = "pwrseq_sc2331",
		.of_match_table = mmc_pwrseq_sc2331_of_match,
	},
};
module_serdev_device_driver(mmc_pwrseq_sc2331_driver);

MODULE_DESCRIPTION("Power sequence for the Spreadtrum SC2331 WLAN/Bluetooth chip");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(SC2331_FDL_NAME);
