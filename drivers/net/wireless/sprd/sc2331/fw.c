// SPDX-License-Identifier: GPL-2.0
/*
 * Start of the Spreadtrum SC2331's main firmware.
 *
 * FDL1, the loader that runs on the chip after its power sequence, takes the
 * firmware over SDIO: messages of a struct sc2331_fw_hdr and a payload, each
 * answered with be16 0x0080, be16 0, le16 checksum. It waits for as many bytes
 * as the next message has to have, so the image is always SC2331_FW_CHUNKS full
 * chunks.
 *
 * The running firmware then wants the board's settings, and calibrates its
 * radio unless they contain the result of an earlier calibration.
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mmc/sdio_func.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "sc2331.h"

#define SC2331_FW_NAME		"sprd/sc2331.bin"

#define SC2331_FW_CMD_START	1
#define SC2331_FW_CMD_DATA	2
#define SC2331_FW_CMD_END	3
#define SC2331_FW_CMD_EXEC	4
#define SC2331_FW_ACK		0x0080

#define SC2331_FW_ADDR		0x100000
#define SC2331_FW_CHUNK		SZ_128K
#define SC2331_FW_CHUNKS	6
#define SC2331_FW_SIZE		(SC2331_FW_CHUNKS * SC2331_FW_CHUNK)

#define SC2331_CONFIG_SIZE	SZ_4K
#define SC2331_CONFIG_CALIBRATED	0x269

#define SC2331_FW_REPLY_MS	1000
#define SC2331_FW_BOOT_MS	5000
#define SC2331_FW_CALIBRATE_MS	5000

struct sc2331_fw_hdr {
	__le16 len;
	__le16 cmd;			/* bits 15 to 8: bits 23 to 16 of len */
	__le16 payload_sum;		/* not checked by FDL1 */
	__le16 hdr_sum;
} __packed;

static u16 sc2331_fw_sum(const void *data, unsigned int len)
{
	const u8 *p = data;
	u32 sum = 0;

	for (; len > 1; len -= 2, p += 2)
		sum += get_unaligned_le16(p);
	if (len)
		sum += *p;
	sum = (sum >> 16) + (sum & 0xffff);
	sum += sum >> 16;
	return ~sum;
}

static int sc2331_fw_rx_len(struct sc2331_sdio *sdio)
{
	u16 status;
	int ret;

	ret = sc2331_chn_status(sdio, &status);
	if (ret || !(status & BIT(SC2331_CHN_FW_RX)))
		return ret;
	return sc2331_chn_len(sdio, SC2331_CHN_FW_RX);
}

/*
 * The length of what the chip has to say on the firmware channel. After a large
 * message it reads as 0xfffffa for some milliseconds although the status bit is
 * set already, so an error does not end the wait.
 */
static int sc2331_fw_wait_rx(struct sc2331_sdio *sdio, unsigned int ms)
{
	int ret, len;

	ret = read_poll_timeout(sc2331_fw_rx_len, len, len > 0, 500,
				ms * USEC_PER_MSEC, false, sdio);
	return ret ?: len;
}

/* buf: the message with room for the header before the payload */
static int sc2331_fw_send(struct sc2331_sdio *sdio, u8 cmd, void *buf,
			  unsigned int payload_len)
{
	unsigned int len = sizeof(struct sc2331_fw_hdr) + payload_len;
	struct sc2331_fw_hdr *hdr = buf;
	int ret, room;

	hdr->len = cpu_to_le16(payload_len & 0xffff);
	hdr->cmd = cpu_to_le16(cmd | (payload_len >> 16) << 8);
	hdr->payload_sum = cmd == SC2331_FW_CMD_DATA ? 0 :
			   cpu_to_le16(sc2331_fw_sum(hdr + 1, payload_len));
	hdr->hdr_sum = cpu_to_le16(sc2331_fw_sum(hdr, 6));

	ret = read_poll_timeout(sc2331_chn_len, room, room >= (int)len, 500,
				SC2331_FW_REPLY_MS * USEC_PER_MSEC, false, sdio,
				SC2331_CHN_FW_TX);
	if (ret)
		return ret;
	ret = sc2331_chn_write(sdio, SC2331_CHN_FW_TX, buf, len);
	if (ret)
		return ret;

	ret = sc2331_fw_wait_rx(sdio, SC2331_FW_REPLY_MS);
	dev_dbg(&sdio->func->dev, "message %u of %u bytes sent, reply: %d\n", cmd,
		len, ret);
	if (ret < 0)
		return ret;
	if (ret < 2 || ret > SC2331_FW_CHUNK)
		return -EPROTO;
	ret = sc2331_chn_read(sdio, SC2331_CHN_FW_RX, buf, ret);
	if (ret)
		return ret;
	if (get_unaligned_be16(buf) != SC2331_FW_ACK) {
		dev_err(&sdio->func->dev, "firmware message %u refused: %*ph\n",
			cmd, 6, buf);
		return -EREMOTEIO;
	}
	return 0;
}

static int sc2331_fw_load(struct sc2331_sdio *sdio)
{
	struct device *dev = &sdio->func->dev;
	const struct firmware *fw;
	unsigned int pos, len;
	u8 *buf, *payload;
	int ret;

	ret = request_firmware(&fw, SC2331_FW_NAME, dev);
	if (ret)
		return ret;
	if (fw->size > SC2331_FW_SIZE) {
		ret = -EFBIG;
		goto out_release;
	}
	buf = kmalloc(sizeof(struct sc2331_fw_hdr) + SC2331_FW_CHUNK, GFP_KERNEL);
	if (!buf) {
		ret = -ENOMEM;
		goto out_release;
	}
	payload = buf + sizeof(struct sc2331_fw_hdr);

	put_unaligned_be32(SC2331_FW_ADDR, payload);
	put_unaligned_be32(SC2331_FW_SIZE, payload + 4);
	ret = sc2331_fw_send(sdio, SC2331_FW_CMD_START, buf, 8);
	for (pos = 0; !ret && pos < SC2331_FW_SIZE; pos += SC2331_FW_CHUNK) {
		len = pos < fw->size ?
		      min_t(size_t, fw->size - pos, SC2331_FW_CHUNK) : 0;
		memcpy(payload, fw->data + pos, len);
		memset(payload + len, 0xff, SC2331_FW_CHUNK - len);
		ret = sc2331_fw_send(sdio, SC2331_FW_CMD_DATA, buf, SC2331_FW_CHUNK);
	}
	if (!ret) {
		put_unaligned_be32(0, payload);
		ret = sc2331_fw_send(sdio, SC2331_FW_CMD_END, buf, 4);
	}
	if (!ret) {
		put_unaligned_be32(SC2331_FW_ADDR, payload);
		ret = sc2331_fw_send(sdio, SC2331_FW_CMD_EXEC, buf, 4);
	}
	kfree(buf);
out_release:
	release_firmware(fw);
	return ret;
}

static irqreturn_t sc2331_fw_irq(int irq, void *data)
{
	complete(data);
	return IRQ_HANDLED;
}

/*
 * The firmware reports its start with a pulse on the wake-ack line. Until the
 * end of it the SDIO side of the chip must be left alone.
 */
static int sc2331_fw_boot(struct sc2331_sdio *sdio)
{
	DECLARE_COMPLETION_ONSTACK(started);
	int irq, ack, ret;

	irq = gpiod_to_irq(sdio->wake_ack);
	if (irq < 0)
		return irq;
	ret = request_irq(irq, sc2331_fw_irq, IRQF_TRIGGER_RISING, "sc2331-boot",
			  &started);
	if (ret)
		return ret;

	ret = sc2331_fw_load(sdio);
	if (ret)
		dev_err(&sdio->func->dev, "failed to load %s: %d\n",
			SC2331_FW_NAME, ret);
	else if (!wait_for_completion_timeout(&started,
					      msecs_to_jiffies(SC2331_FW_BOOT_MS)))
		ret = -ETIMEDOUT;
	free_irq(irq, &started);
	return ret ?: read_poll_timeout(gpiod_get_value_cansleep, ack, !ack, 1000,
					SC2331_FW_BOOT_MS * USEC_PER_MSEC, false,
					sdio->wake_ack);
}

static int sc2331_fw_configure(struct sc2331_sdio *sdio)
{
	struct device *dev = &sdio->func->dev;
	const struct firmware *fw;
	const char *name;
	u8 *buf;
	int ret;

	ret = of_property_read_string(dev->of_node, "firmware-name", &name);
	if (ret)
		return ret;
	ret = request_firmware(&fw, name, dev);
	if (ret)
		return ret;
	if (fw->size != SC2331_CONFIG_SIZE) {
		release_firmware(fw);
		return -EINVAL;
	}
	buf = kmemdup(fw->data, SC2331_CONFIG_SIZE, GFP_KERNEL);
	release_firmware(fw);
	if (!buf)
		return -ENOMEM;

	ret = sc2331_chn_write(sdio, SC2331_CHN_CONFIG, buf, SC2331_CONFIG_SIZE);
	if (!ret && !buf[SC2331_CONFIG_CALIBRATED]) {
		/* the same settings back, with the result of the calibration */
		ret = sc2331_fw_wait_rx(sdio, SC2331_FW_CALIBRATE_MS);
		if (ret > SC2331_CONFIG_SIZE)
			ret = -EMSGSIZE;
		else if (ret > 0)
			ret = sc2331_chn_read(sdio, SC2331_CHN_FW_RX, buf, ret);
	}
	kfree(buf);
	return ret;
}

int sc2331_fw_start(struct sc2331_sdio *sdio)
{
	struct device *dev = &sdio->func->dev;
	int ret;

	ret = sc2331_fw_boot(sdio);
	if (ret)
		return dev_err_probe(dev, ret, "the firmware did not start\n");
	ret = sc2331_fw_configure(sdio);
	if (ret)
		return dev_err_probe(dev, ret, "failed to configure the firmware\n");
	return 0;
}

MODULE_FIRMWARE(SC2331_FW_NAME);
