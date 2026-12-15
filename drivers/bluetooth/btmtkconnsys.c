// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bluetooth HCI driver for the MediaTek CONNSYS connectivity subsystem
 *
 * The controller is a function of CONNSYS (MT6765 and similar SoCs); its
 * H:4 stream runs on a channel of the CONNSYS core's STP link. The core
 * loads the firmware; this driver powers the Bluetooth function with the
 * HCI device and configures the controller with its per-unit factory data
 * at every power-on.
 *
 * The factory data (address and RF settings) is not in the hardware: it
 * comes from the factory partition, which userspace reads and writes to
 * the factory_config attribute of this device. The HCI device registers
 * once it has been written, so the controller never runs without it.
 */

#include <linux/auxiliary_bus.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/skbuff.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>
#include <linux/soc/mediatek/mtk-connsys.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#define VERSION "1.0"

/* MediaTek vendor commands */
#define MTK_OP_SET_BDADDR		0xfc1a
#define MTK_OP_SET_RADIO		0xfc79
#define MTK_OP_SET_SLEEP		0xfc7a
#define MTK_OP_SET_TX_POWER_OFFSET	0xfc93

/*
 * factory_config: the factory data, as the vendor commands take it
 *
 *   0  BD address, least significant octet first (bdaddr_t)
 *   6  radio settings (8)
 *   14 TX power offsets (16)
 *   30 sleep settings (7)
 */
struct btmtkconnsys_cfg {
	bdaddr_t bdaddr;
	u8 radio[8];
	u8 tx_power_offset[16];
	u8 sleep[7];
} __packed;

#define FACTORY_CONFIG_SIZE	sizeof(struct btmtkconnsys_cfg)

struct btmtkconnsys {
	struct device *dev;
	struct mtk_connsys *cs;
	struct hci_dev *hdev;
	struct notifier_block nb;

	struct mutex lock;		/* cfg, registered */
	struct btmtkconnsys_cfg cfg;
	bool registered;

	/* H:4 receive state, used from the core's receive path only */
	struct sk_buff *rx_skb;
	unsigned int rx_hdr_len;
	bool rx_have_len;
};

static void btmtkconnsys_rx_reset(struct btmtkconnsys *bdev)
{
	kfree_skb(bdev->rx_skb);
	bdev->rx_skb = NULL;
}

static int btmtkconnsys_open(struct hci_dev *hdev)
{
	struct btmtkconnsys *bdev = hci_get_drvdata(hdev);

	/*
	 * The controller sends nothing while its function is off, so a
	 * packet cut short by the last power-off is all that can be left.
	 */
	btmtkconnsys_rx_reset(bdev);

	return mtk_connsys_power_on(bdev->cs, MTK_CONNSYS_FUNC_BT);
}

static int btmtkconnsys_close(struct hci_dev *hdev)
{
	struct btmtkconnsys *bdev = hci_get_drvdata(hdev);

	mtk_connsys_power_off(bdev->cs, MTK_CONNSYS_FUNC_BT);

	return 0;
}

static int btmtkconnsys_send(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmtkconnsys *bdev = hci_get_drvdata(hdev);
	u8 type = hci_skb_pkt_type(skb);
	unsigned int len = skb->len;
	int ret;

	switch (type) {
	case HCI_COMMAND_PKT:
	case HCI_ACLDATA_PKT:
	case HCI_SCODATA_PKT:
	case HCI_ISODATA_PKT:
		break;
	default:
		kfree_skb(skb);
		return -EILSEQ;
	}

	if (!skb_headroom(skb)) {
		struct sk_buff *nskb = skb_realloc_headroom(skb, 1);

		kfree_skb(skb);
		if (!nskb)
			return -ENOMEM;
		skb = nskb;
	}
	*(u8 *)skb_push(skb, 1) = type;

	ret = mtk_connsys_bt_send(bdev->cs, skb);
	if (ret) {
		hdev->stat.err_tx++;
		return ret;
	}

	switch (type) {
	case HCI_COMMAND_PKT:
		hdev->stat.cmd_tx++;
		break;
	case HCI_ACLDATA_PKT:
		hdev->stat.acl_tx++;
		break;
	case HCI_SCODATA_PKT:
		hdev->stat.sco_tx++;
		break;
	}
	hdev->stat.byte_tx += len;

	return 0;
}

static int btmtkconnsys_cmd(struct hci_dev *hdev, u16 opcode, u32 len,
			    const void *param, const char *what)
{
	struct sk_buff *skb;
	u8 status;

	skb = __hci_cmd_sync(hdev, opcode, len, param, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		bt_dev_err(hdev, "setting the %s failed (%ld)", what,
			   PTR_ERR(skb));
		return PTR_ERR(skb);
	}

	status = skb->len ? skb->data[0] : 0;
	kfree_skb(skb);
	if (status) {
		bt_dev_err(hdev, "setting the %s failed (status %#x)", what,
			   status);
		return -bt_to_errno(status);
	}

	return 0;
}

static int btmtkconnsys_set_bdaddr(struct hci_dev *hdev,
				   const bdaddr_t *bdaddr)
{
	return btmtkconnsys_cmd(hdev, MTK_OP_SET_BDADDR, sizeof(*bdaddr),
				bdaddr, "address");
}

/* Runs at every power-on: the controller forgets it all when off. */
static int btmtkconnsys_setup(struct hci_dev *hdev)
{
	struct btmtkconnsys *bdev = hci_get_drvdata(hdev);
	struct btmtkconnsys_cfg cfg;
	struct sk_buff *skb;
	int ret;

	mutex_lock(&bdev->lock);
	cfg = bdev->cfg;
	mutex_unlock(&bdev->lock);

	ret = btmtkconnsys_set_bdaddr(hdev, &cfg.bdaddr);
	if (ret)
		return ret;
	ret = btmtkconnsys_cmd(hdev, MTK_OP_SET_RADIO, sizeof(cfg.radio),
			       cfg.radio, "radio settings");
	if (ret)
		return ret;
	ret = btmtkconnsys_cmd(hdev, MTK_OP_SET_TX_POWER_OFFSET,
			       sizeof(cfg.tx_power_offset),
			       cfg.tx_power_offset, "TX power offsets");
	if (ret)
		return ret;
	ret = btmtkconnsys_cmd(hdev, MTK_OP_SET_SLEEP, sizeof(cfg.sleep),
			       cfg.sleep, "sleep settings");
	if (ret)
		return ret;

	/* the settings take effect with a reset */
	skb = __hci_cmd_sync(hdev, HCI_OP_RESET, 0, NULL, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		bt_dev_err(hdev, "reset failed (%ld)", PTR_ERR(skb));
		return PTR_ERR(skb);
	}
	kfree_skb(skb);

	return 0;
}

static int btmtkconnsys_flush(struct hci_dev *hdev)
{
	return 0;
}

/* H:4 header length of a packet type, 0 if unknown */
static unsigned int h4_hdr_len(u8 type)
{
	switch (type) {
	case HCI_EVENT_PKT:
		return HCI_EVENT_HDR_SIZE;
	case HCI_ACLDATA_PKT:
		return HCI_ACL_HDR_SIZE;
	case HCI_SCODATA_PKT:
		return HCI_SCO_HDR_SIZE;
	case HCI_ISODATA_PKT:
		return HCI_ISO_HDR_SIZE;
	default:
		return 0;
	}
}

static unsigned int h4_payload_len(u8 type, const u8 *hdr)
{
	switch (type) {
	case HCI_EVENT_PKT:
		return hdr[1];
	case HCI_ACLDATA_PKT:
		return get_unaligned_le16(&hdr[2]);
	case HCI_SCODATA_PKT:
		return hdr[2];
	default:	/* ISO */
		return get_unaligned_le16(&hdr[2]) & 0x3fff;
	}
}

static void btmtkconnsys_rx_packet(struct btmtkconnsys *bdev,
				   struct sk_buff *skb)
{
	struct hci_dev *hdev = bdev->hdev;

	hdev->stat.byte_rx += skb->len;
	hci_recv_frame(hdev, skb);
}

/*
 * Receive callback of the core: H:4 bytes from the controller, called
 * with a spinlock held. The firmware sends one packet per STP frame, but
 * the reassembly does not rely on it.
 */
static void btmtkconnsys_rx(void *priv, const u8 *data, size_t len)
{
	struct btmtkconnsys *bdev = priv;
	struct hci_dev *hdev = READ_ONCE(bdev->hdev);
	struct sk_buff *skb;
	unsigned int need;
	size_t n;

	/* the HCI device opens (and so asks for data) once it exists */
	if (!hdev)
		return;

	while (len) {
		if (!bdev->rx_skb) {
			unsigned int hdr_len = h4_hdr_len(data[0]);

			if (!hdr_len) {
				bt_dev_err_ratelimited(hdev, "unknown packet type %#x",
						       data[0]);
				hdev->stat.err_rx++;
				return;
			}

			skb = bt_skb_alloc(HCI_MAX_FRAME_SIZE, GFP_ATOMIC);
			if (!skb) {
				hdev->stat.err_rx++;
				return;
			}
			hci_skb_pkt_type(skb) = data[0];
			bdev->rx_skb = skb;
			bdev->rx_hdr_len = hdr_len;
			bdev->rx_have_len = false;
			data++;
			len--;
			continue;
		}

		/* rx_hdr_len: the header, then the whole packet */
		skb = bdev->rx_skb;
		need = bdev->rx_hdr_len - skb->len;

		n = min_t(size_t, len, need);
		if (n > skb_tailroom(skb)) {
			bt_dev_err_ratelimited(hdev, "packet too long");
			hdev->stat.err_rx++;
			btmtkconnsys_rx_reset(bdev);
			return;
		}
		skb_put_data(skb, data, n);
		data += n;
		len -= n;

		if (skb->len < bdev->rx_hdr_len)
			continue;

		if (!bdev->rx_have_len) {
			bdev->rx_have_len = true;
			bdev->rx_hdr_len += h4_payload_len(hci_skb_pkt_type(skb),
							   skb->data);
			if (skb->len < bdev->rx_hdr_len)
				continue;
		}

		bdev->rx_skb = NULL;
		btmtkconnsys_rx_packet(bdev, skb);
	}
}

static int btmtkconnsys_notify(struct notifier_block *nb,
			       unsigned long event, void *data)
{
	struct btmtkconnsys *bdev = container_of(nb, struct btmtkconnsys, nb);

	if (event != MTK_CONNSYS_EVENT_RESET_DONE)
		return NOTIFY_DONE;

	/*
	 * The controller lost its state: report a hardware error, upon
	 * which the stack restarts it.
	 */
	mutex_lock(&bdev->lock);
	if (bdev->registered) {
		bt_dev_err(bdev->hdev, "controller restarted");
		hci_reset_dev(bdev->hdev);
	}
	mutex_unlock(&bdev->lock);

	return NOTIFY_OK;
}

static int btmtkconnsys_register(struct btmtkconnsys *bdev)
{
	struct hci_dev *hdev;
	int ret;

	hdev = hci_alloc_dev();
	if (!hdev)
		return -ENOMEM;

	hdev->bus = HCI_UART;
	hci_set_drvdata(hdev, bdev);
	hdev->open = btmtkconnsys_open;
	hdev->close = btmtkconnsys_close;
	hdev->flush = btmtkconnsys_flush;
	hdev->setup = btmtkconnsys_setup;
	hdev->send = btmtkconnsys_send;
	hdev->set_bdaddr = btmtkconnsys_set_bdaddr;
	hdev->manufacturer = 70;	/* MediaTek */
	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);
	/*
	 * Feature page 2 announces the synchronization train, whose
	 * commands the firmware then rejects as unknown.
	 */
	hci_set_quirk(hdev, HCI_QUIRK_BROKEN_LOCAL_EXT_FEATURES_PAGE_2);
	SET_HCIDEV_DEV(hdev, bdev->dev);

	WRITE_ONCE(bdev->hdev, hdev);
	ret = hci_register_dev(hdev);
	if (ret < 0) {
		dev_err(bdev->dev, "failed to register the HCI device (%d)\n",
			ret);
		WRITE_ONCE(bdev->hdev, NULL);
		hci_free_dev(hdev);
		return ret;
	}

	return 0;
}

static ssize_t factory_config_write(struct file *file, struct kobject *kobj,
				    const struct bin_attribute *attr,
				    char *buf, loff_t off, size_t count)
{
	struct device *dev = kobj_to_dev(kobj);
	struct btmtkconnsys *bdev = dev_get_drvdata(dev);
	int ret;

	if (off || count != FACTORY_CONFIG_SIZE)
		return -EINVAL;

	mutex_lock(&bdev->lock);
	memcpy(&bdev->cfg, buf, FACTORY_CONFIG_SIZE);
	if (!bdev->registered) {
		ret = btmtkconnsys_register(bdev);
		if (ret) {
			mutex_unlock(&bdev->lock);
			return ret;
		}
		bdev->registered = true;
		dev_info(dev, "factory data set, address %pMR\n",
			 &bdev->cfg.bdaddr);
	}
	mutex_unlock(&bdev->lock);

	return count;
}

static const BIN_ATTR_WO(factory_config, FACTORY_CONFIG_SIZE);

static const struct bin_attribute *const btmtkconnsys_bin_attrs[] = {
	&bin_attr_factory_config,
	NULL
};

static const struct attribute_group btmtkconnsys_group = {
	.bin_attrs = btmtkconnsys_bin_attrs,
};
__ATTRIBUTE_GROUPS(btmtkconnsys);

static int btmtkconnsys_probe(struct auxiliary_device *adev,
			      const struct auxiliary_device_id *id)
{
	struct device *dev = &adev->dev;
	struct btmtkconnsys *bdev;
	int ret;

	bdev = devm_kzalloc(dev, sizeof(*bdev), GFP_KERNEL);
	if (!bdev)
		return -ENOMEM;

	bdev->dev = dev;
	bdev->cs = dev_get_platdata(dev);
	if (!bdev->cs)
		return -ENODEV;
	mutex_init(&bdev->lock);
	dev_set_drvdata(dev, bdev);

	ret = mtk_connsys_bt_attach(bdev->cs, btmtkconnsys_rx, bdev);
	if (ret)
		return ret;

	bdev->nb.notifier_call = btmtkconnsys_notify;
	ret = mtk_connsys_register_notifier(bdev->cs, &bdev->nb);
	if (ret) {
		mtk_connsys_bt_detach(bdev->cs);
		return ret;
	}

	return 0;
}

static void btmtkconnsys_remove(struct auxiliary_device *adev)
{
	struct btmtkconnsys *bdev = dev_get_drvdata(&adev->dev);

	mtk_connsys_unregister_notifier(bdev->cs, &bdev->nb);

	mutex_lock(&bdev->lock);
	if (bdev->registered) {
		hci_unregister_dev(bdev->hdev);
		bdev->registered = false;
	}
	mutex_unlock(&bdev->lock);

	mtk_connsys_bt_detach(bdev->cs);
	btmtkconnsys_rx_reset(bdev);
	if (bdev->hdev)
		hci_free_dev(bdev->hdev);
}

static const struct auxiliary_device_id btmtkconnsys_id_table[] = {
	{ .name = "mtk_connsys.bt" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, btmtkconnsys_id_table);

static struct auxiliary_driver btmtkconnsys_driver = {
	.probe = btmtkconnsys_probe,
	.remove = btmtkconnsys_remove,
	.id_table = btmtkconnsys_id_table,
	.driver = {
		.dev_groups = btmtkconnsys_groups,
	},
};
module_auxiliary_driver(btmtkconnsys_driver);

MODULE_DESCRIPTION("MediaTek CONNSYS Bluetooth driver ver " VERSION);
MODULE_VERSION(VERSION);
MODULE_LICENSE("GPL");
