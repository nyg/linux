// SPDX-License-Identifier: GPL-2.0
/*
 * Bluetooth of the Spreadtrum SC2331 ("Marlin") WLAN/Bluetooth chip
 *
 * HCI over a UART with H:4 framing and flow control. The chip's WLAN driver
 * loads the firmware, which serves both, and creates the auxiliary device for
 * this one. Before anything else the firmware wants the settings of the board,
 * in a vendor command that also carries the device's address.
 */

#include <linux/auxiliary_bus.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/mmc/sc2331.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/serdev.h>
#include <linux/skbuff.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>
#include <net/bluetooth/hci_h4.h>

/* at another speed the first byte hangs the firmware, WLAN included */
#define BTSC2331_BAUDRATE	3250000
#define BTSC2331_TX_TIMEOUT	HZ
/* after a reset the firmware loses what it gets for 30 to 50 ms */
#define BTSC2331_RESET_MS	100

#define BTSC2331_OP_SETTINGS	0xfca0
#define BTSC2331_SETTINGS_SIZE	196
#define BTSC2331_SETTINGS_ADDR	76

/* octets of the supported commands the firmware fills in */
#define BTSC2331_COMMANDS	28

struct btsc2331 {
	struct sc2331_bt *bt;
	struct hci_dev *hdev;
	struct sk_buff_head txq;
	struct work_struct tx_work;
	struct sk_buff *rx_skb;
	u8 settings[BTSC2331_SETTINGS_SIZE];
};

static bool btsc2331_is_reset(const struct sk_buff *skb)
{
	return skb->len >= 3 && skb->data[0] == HCI_COMMAND_PKT &&
	       get_unaligned_le16(&skb->data[1]) == HCI_OP_RESET;
}

static void btsc2331_tx_work(struct work_struct *work)
{
	struct btsc2331 *data = container_of(work, struct btsc2331, tx_work);
	struct hci_dev *hdev = data->hdev;
	struct sk_buff *skb;
	int ret;

	while ((skb = skb_dequeue(&data->txq))) {
		/* asleep it holds the data back with CTS, so try it anyway */
		ret = data->bt->wake(data->bt);
		if (ret)
			bt_dev_warn_ratelimited(hdev, "no answer to the wake-up");

		ret = serdev_device_write(data->bt->uart, skb->data, skb->len,
					  BTSC2331_TX_TIMEOUT);
		if (ret == skb->len) {
			hdev->stat.byte_tx += skb->len;
		} else {
			bt_dev_err(hdev, "sent %d of %u bytes", ret, skb->len);
			hdev->stat.err_tx++;
		}
		if (btsc2331_is_reset(skb))
			msleep(BTSC2331_RESET_MS);
		kfree_skb(skb);
	}
}

static int btsc2331_recv_event(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct hci_ev_cmd_complete *ev = (void *)(skb->data + HCI_EVENT_HDR_SIZE);
	struct hci_rp_read_local_commands *rp = (void *)(ev + 1);

	/* the rest is left over from earlier events */
	if (hci_event_hdr(skb)->evt == HCI_EV_CMD_COMPLETE &&
	    skb->len >= HCI_EVENT_HDR_SIZE + sizeof(*ev) + sizeof(*rp) &&
	    le16_to_cpu(ev->opcode) == HCI_OP_READ_LOCAL_COMMANDS)
		memset(&rp->commands[BTSC2331_COMMANDS], 0,
		       sizeof(rp->commands) - BTSC2331_COMMANDS);

	return hci_recv_frame(hdev, skb);
}

static const struct h4_recv_pkt btsc2331_recv_pkts[] = {
	{ H4_RECV_ACL,		.recv = hci_recv_frame },
	{ H4_RECV_SCO,		.recv = hci_recv_frame },
	{ H4_RECV_EVENT,	.recv = btsc2331_recv_event },
};

static size_t btsc2331_receive_buf(struct serdev_device *uart, const u8 *buf,
				   size_t count)
{
	struct btsc2331 *data = serdev_device_get_drvdata(uart);
	struct hci_dev *hdev = data->hdev;

	data->rx_skb = h4_recv_skb(hdev, NULL, NULL, data->rx_skb, buf, count,
				   btsc2331_recv_pkts,
				   ARRAY_SIZE(btsc2331_recv_pkts));
	if (IS_ERR(data->rx_skb)) {
		bt_dev_err_ratelimited(hdev, "frame reassembly failed: %ld",
				       PTR_ERR(data->rx_skb));
		hdev->stat.err_rx++;
		data->rx_skb = NULL;
	}
	hdev->stat.byte_rx += count;
	return count;
}

static const struct serdev_device_ops btsc2331_serdev_ops = {
	.receive_buf = btsc2331_receive_buf,
	.write_wakeup = serdev_device_write_wakeup,
};

static int btsc2331_open(struct hci_dev *hdev)
{
	struct btsc2331 *data = hci_get_priv(hdev);
	struct serdev_device *uart = data->bt->uart;
	unsigned int baudrate;
	int ret;

	serdev_device_set_drvdata(uart, data);
	serdev_device_set_client_ops(uart, &btsc2331_serdev_ops);
	ret = serdev_device_open(uart);
	if (ret) {
		bt_dev_err(hdev, "failed to open the UART: %d", ret);
		return ret;
	}

	baudrate = serdev_device_set_baudrate(uart, BTSC2331_BAUDRATE);
	if (baudrate != BTSC2331_BAUDRATE)
		bt_dev_warn(hdev, "the UART runs at %u baud", baudrate);
	serdev_device_set_flow_control(uart, true);
	return 0;
}

static int btsc2331_flush(struct hci_dev *hdev)
{
	struct btsc2331 *data = hci_get_priv(hdev);

	skb_queue_purge(&data->txq);
	cancel_work_sync(&data->tx_work);
	serdev_device_write_flush(data->bt->uart);
	return 0;
}

static int btsc2331_close(struct hci_dev *hdev)
{
	struct btsc2331 *data = hci_get_priv(hdev);

	btsc2331_flush(hdev);
	serdev_device_close(data->bt->uart);
	kfree_skb(data->rx_skb);
	data->rx_skb = NULL;
	return 0;
}

static int btsc2331_send(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btsc2331 *data = hci_get_priv(hdev);

	switch (hci_skb_pkt_type(skb)) {
	case HCI_COMMAND_PKT:
		hdev->stat.cmd_tx++;
		break;
	case HCI_ACLDATA_PKT:
		hdev->stat.acl_tx++;
		break;
	case HCI_SCODATA_PKT:
		hdev->stat.sco_tx++;
		break;
	default:
		return -EILSEQ;
	}

	*(u8 *)skb_push(skb, 1) = hci_skb_pkt_type(skb);
	skb_queue_tail(&data->txq, skb);
	schedule_work(&data->tx_work);
	return 0;
}

/* The firmware takes the settings only once, so they wait for the address */
static int btsc2331_set_bdaddr(struct hci_dev *hdev, const bdaddr_t *bdaddr)
{
	struct btsc2331 *data = hci_get_priv(hdev);
	struct sk_buff *skb;

	memcpy(&data->settings[BTSC2331_SETTINGS_ADDR], bdaddr, sizeof(*bdaddr));
	skb = __hci_cmd_sync(hdev, BTSC2331_OP_SETTINGS, sizeof(data->settings),
			     data->settings, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		bt_dev_err(hdev, "failed to send the settings: %ld", PTR_ERR(skb));
		return PTR_ERR(skb);
	}
	kfree_skb(skb);
	return 0;
}

static int btsc2331_load_settings(struct device *dev, struct btsc2331 *data)
{
	const struct firmware *fw;
	const char *name;
	int ret;

	ret = device_property_read_string(dev, "firmware-name", &name);
	if (ret)
		return dev_err_probe(dev, ret, "no firmware-name\n");
	ret = request_firmware(&fw, name, dev);
	if (ret)
		return dev_err_probe(dev, ret, "no settings\n");
	if (fw->size == sizeof(data->settings))
		memcpy(data->settings, fw->data, fw->size);
	else
		ret = dev_err_probe(dev, -EINVAL, "%s has %zu bytes, not %zu\n",
				    name, fw->size, sizeof(data->settings));
	release_firmware(fw);
	return ret;
}

static int btsc2331_probe(struct auxiliary_device *adev,
			  const struct auxiliary_device_id *id)
{
	struct device *dev = &adev->dev;
	struct btsc2331 *data;
	struct hci_dev *hdev;
	int ret;

	hdev = hci_alloc_dev_priv(sizeof(*data));
	if (!hdev)
		return -ENOMEM;
	data = hci_get_priv(hdev);
	data->bt = to_sc2331_bt(adev);
	data->hdev = hdev;
	skb_queue_head_init(&data->txq);
	INIT_WORK(&data->tx_work, btsc2331_tx_work);

	ret = btsc2331_load_settings(dev, data);
	if (ret)
		goto err_free;

	hdev->bus = HCI_UART;
	hdev->open = btsc2331_open;
	hdev->close = btsc2331_close;
	hdev->flush = btsc2331_flush;
	hdev->send = btsc2331_send;
	hdev->set_bdaddr = btsc2331_set_bdaddr;
	SET_HCIDEV_DEV(hdev, dev);
	/* the chip has no address of its own */
	hci_set_quirk(hdev, HCI_QUIRK_USE_BDADDR_PROPERTY);
	hci_set_quirk(hdev, HCI_QUIRK_RESET_ON_CLOSE);

	ret = hci_register_dev(hdev);
	if (ret < 0) {
		dev_err_probe(dev, ret, "failed to register the HCI device\n");
		goto err_free;
	}
	auxiliary_set_drvdata(adev, data);
	return 0;

err_free:
	hci_free_dev(hdev);
	return ret;
}

static void btsc2331_remove(struct auxiliary_device *adev)
{
	struct btsc2331 *data = auxiliary_get_drvdata(adev);

	hci_unregister_dev(data->hdev);
	hci_free_dev(data->hdev);
}

static const struct auxiliary_device_id btsc2331_ids[] = {
	{ .name = "sc2331.bt" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, btsc2331_ids);

static struct auxiliary_driver btsc2331_driver = {
	.probe = btsc2331_probe,
	.remove = btsc2331_remove,
	.id_table = btsc2331_ids,
};
module_auxiliary_driver(btsc2331_driver);

MODULE_DESCRIPTION("Spreadtrum SC2331 (Marlin) Bluetooth driver");
MODULE_LICENSE("GPL");
