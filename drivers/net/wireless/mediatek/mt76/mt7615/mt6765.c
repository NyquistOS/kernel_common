// SPDX-License-Identifier: ISC
/*
 * MediaTek MT6765 WMAC
 *
 * The Wi-Fi function of the MT6765 CONNSYS is an MT7663 core that the host
 * reaches over AXI through a window into the CONNSYS address space. The
 * CONNSYS core driver powers the subsystem and loads the MCU patches
 * (including the Wi-Fi ROM patch); this glue takes a power reference only
 * while mac80211 runs the device, loads the Wi-Fi RAM code (part of it into
 * the CONNSYS memory, the EMI) and hands the firmware the factory NVRAM
 * record. Userspace provides that record, and the address to fall back on
 * when the unit has no factory address, through the "factory_data"
 * attribute of the device; the wiphy is registered once they have arrived.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/inetdevice.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/mediatek/mtk-connsys.h>
#include <linux/swiotlb.h>

#include "mt7615.h"
#include "mcu.h"

/* WIFI_CFG_PARAM_STRUCT, the factory record kept by the NVRAM partition */
#define MT6765_NVRAM_SIZE		2048
#define MT6765_NVRAM_MAC		0x004
#define MT6765_NVRAM_SUPPORT_5G		0x0c9
#define MT6765_NVRAM_ENABLE_5G		0x0f6

/* MCU address of the CONNSYS memory (EMI) */
#define MT6765_EMI_MCU_BASE		0xf0000000

#define MT6765_VCN33_UV			3300000

/* time for the network stack to take what woke the system up */
#define MT6765_WAKE_MS			500

/* the interrupt line is off until the tasklet has served it */
#define MT6765_IRQ_MASKED		0
#define MT6765_IRQ_WAKEUP		1	/* only wakes the system up */

/*
 * A scratch register of the WFDMA. It reads its reset value once the radio
 * slept deep enough for the engine to lose its state.
 */
#define MT6765_HIF_SCRATCH		MT_HIF(0x0a8)
#define MT6765_HIF_SCRATCH_RESET	0x0f
#define MT6765_HIF_SCRATCH_MAGIC	0x13

struct mt6765_wmac {
	struct mt7615_dev *dev;
	struct device *pdev;
	struct mtk_connsys *cs;
	struct regulator *vcn33;
	struct notifier_block reset_nb;
	int irq;
	unsigned long irq_flags;	/* MT6765_IRQ_* */
	u32 rfcr;			/* RX filter to restore at resume */
	bool irq_wake;

	/*
	 * The CONNSYS power reference and the PA supply. The core blocks
	 * power and awake calls during a reset, while its notifier needs
	 * @lock: they are only made under this lock, never under @lock.
	 */
	struct mutex power_lock;
	bool power_ref;		/* holds a CONNSYS Wi-Fi power reference */
	bool pa_on;		/* PA supply enabled */

	/* the WMAC state, the factory data and the reset path */
	struct mutex lock;
	bool hw_up;		/* WMAC initialised, firmware running */
	bool dma_ready;		/* rings allocated by the first power-up */
	bool rings_dirty;	/* rings still hold buffers of a lost WMAC */
	bool started;		/* mac80211 runs the device */
	bool in_reset;		/* CONNSYS is being reset */
	bool reset_failed;	/* ... and did not come back */
	bool registered;
	bool hung;		/* only a reset of CONNSYS stops the WMAC */

	/* factory data from userspace */
	bool have_factory_data;
	bool have_nvram;
	u8 nvram[MT6765_NVRAM_SIZE];
	u8 fallback_macaddr[ETH_ALEN];
	const char *mac_origin;

	/* capabilities reported by the firmware */
	bool fw_single_sku;	/* takes the cfg80211 channels and limits */
	bool fw_has_5ghz;
	bool fw_ldpc;
	u8 fw_nss;
	u8 fw_macaddr[ETH_ALEN];

	struct work_struct reset_work;
	int (*mac80211_start)(struct ieee80211_hw *hw);
	void (*mac80211_stop)(struct ieee80211_hw *hw, bool suspend);
};

/* CONNAC1 bus layout of the window: MT7663E but with the MT7615 remap */
static const u32 mt6765_reg_map[] = {
	[MT_TOP_CFG_BASE]	= 0x01000,
	[MT_HW_BASE]		= 0x02000,
	[MT_DMA_SHDL_BASE]	= 0x06000,
	[MT_PCIE_REMAP_2]	= 0x02504,
	[MT_ARB_BASE]		= 0x20c00,
	[MT_HIF_BASE]		= 0x04000,
	[MT_CSR_BASE]		= 0x07000,
	[MT_PLE_BASE]		= 0x08000,
	[MT_PSE_BASE]		= 0x0c000,
	[MT_PP_BASE]		= 0x0e000,
	[MT_CFG_BASE]		= 0x20000,
	[MT_AGG_BASE]		= 0x22000,
	[MT_TMAC_BASE]		= 0x24000,
	[MT_RMAC_BASE]		= 0x25000,
	[MT_DMA_BASE]		= 0x27000,
	[MT_PF_BASE]		= 0x28000,
	[MT_WTBL_BASE_ON]	= 0x29000,
	[MT_WTBL_BASE_OFF]	= 0x29800,
	[MT_LPON_BASE]		= 0x2b000,
	[MT_MIB_BASE]		= 0x2d000,
	[MT_WTBL_BASE_ADDR]	= 0x30000,
	[MT_PCIE_REMAP_BASE2]	= 0x80000,
	[MT_TOP_MISC_BASE]	= 0xc0000,
};

static struct mt6765_wmac *mt6765_wmac(struct mt7615_dev *dev)
{
	return dev->soc_priv;
}

static int mt6765_emi_write(struct mt7615_dev *dev, u32 addr,
			    const void *data, size_t len)
{
	struct mt6765_wmac *wmac = mt6765_wmac(dev);

	if (addr < MT6765_EMI_MCU_BASE)
		return -ERANGE;

	return mtk_connsys_emi_write(wmac->cs, addr - MT6765_EMI_MCU_BASE,
				     data, len);
}

static void mt6765_mcu_timeout(struct mt7615_dev *dev)
{
	struct mt6765_wmac *wmac = mt6765_wmac(dev);

	/* a firmware that stopped answering only recovers with CONNSYS */
	if (test_bit(MT76_STATE_MCU_RUNNING, &dev->mphy.state) &&
	    !test_bit(MT76_MCU_RESET, &dev->mphy.state))
		mtk_connsys_trigger_reset(wmac->cs, "Wi-Fi firmware timeout");
}

/*
 * The regulatory domain for a firmware without single-SKU support: the
 * allowed channels as subbands of consecutive channels, then the same for
 * the channels that may only be scanned passively (CMD_SET_DOMAIN_INFO).
 */
#define MT6765_DOMAIN_SUBBANDS		6

struct mt6765_domain_subband {
	u8 reg_class;
	u8 band;		/* 1: 2.4 GHz, 2: 5 GHz */
	u8 span;		/* channel number step, in 5 MHz */
	u8 first_chan;
	u8 n_chan;
	u8 dfs;
	u8 rsv[2];
} __packed;

struct mt6765_domain_info {
	__le16 country;		/* first letter in the high byte */
	__le16 passive;		/* the subbands are the passive scan ones */
	struct mt6765_domain_subband sb[MT6765_DOMAIN_SUBBANDS];
	u8 bw_2g;		/* 0: 20/40 MHz */
	u8 bw_5g;		/* 2: 20/40/80 MHz */
	u8 rsv[2];
} __packed;

/* operating class of a channel (IEEE 802.11 Annex E, global) */
static u8 mt6765_reg_class(enum nl80211_band band, u16 chan)
{
	if (band == NL80211_BAND_2GHZ)
		return chan == 14 ? 82 : 81;
	if (chan <= 48)
		return 115;
	if (chan <= 64)
		return 118;
	if (chan <= 144)
		return 121;
	return 125;
}

static void mt6765_domain_add_band(struct mt6765_wmac *wmac,
				   struct mt6765_domain_info *req, int *n,
				   struct ieee80211_supported_band *sband,
				   bool passive)
{
	u8 step = sband->band == NL80211_BAND_2GHZ ? 1 : 4;
	struct mt6765_domain_subband *sb = NULL;
	int i;

	for (i = 0; i < sband->n_channels; i++) {
		struct ieee80211_channel *ch = &sband->channels[i];
		u8 class = mt6765_reg_class(sband->band, ch->hw_value);
		bool dfs = ch->flags & IEEE80211_CHAN_RADAR;

		if (ch->flags & IEEE80211_CHAN_DISABLED)
			continue;
		if (passive && !(ch->flags & IEEE80211_CHAN_NO_IR))
			continue;

		if (sb && sb->reg_class == class && sb->dfs == dfs &&
		    ch->hw_value == sb->first_chan + sb->n_chan * step) {
			sb->n_chan++;
			continue;
		}

		if (*n == MT6765_DOMAIN_SUBBANDS) {
			dev_warn_once(wmac->pdev,
				      "channel %u and up left out of the domain\n",
				      ch->hw_value);
			return;
		}

		sb = &req->sb[(*n)++];
		sb->reg_class = class;
		sb->band = sband->band == NL80211_BAND_2GHZ ? 1 : 2;
		sb->span = step;
		sb->first_chan = ch->hw_value;
		sb->n_chan = 1;
		sb->dfs = dfs;
	}
}

static int mt6765_send_domain_info(struct mt6765_wmac *wmac, bool passive)
{
	struct mt7615_dev *dev = wmac->dev;
	struct mt76_phy *mphy = &dev->mphy;
	const char *alpha2 = dev->mt76.alpha2;
	struct mt6765_domain_info req = {
		.passive = cpu_to_le16(passive),
		.bw_2g = 0,
		.bw_5g = 2,
	};
	int n = 0;

	/* "00", the world domain, until cfg80211 names one */
	if (!alpha2[0])
		alpha2 = "00";
	req.country = cpu_to_le16(alpha2[0] << 8 | alpha2[1]);

	if (mphy->cap.has_2ghz)
		mt6765_domain_add_band(wmac, &req, &n, &mphy->sband_2g.sband,
				       passive);
	if (mphy->cap.has_5ghz)
		mt6765_domain_add_band(wmac, &req, &n, &mphy->sband_5g.sband,
				       passive);

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_CHAN_DOMAIN),
				 &req, sizeof(req), false);
}

static int mt6765_set_channel_domain(struct mt7615_phy *phy)
{
	struct mt6765_wmac *wmac = mt6765_wmac(phy->dev);
	int ret;

	if (wmac->fw_single_sku)
		return mt76_connac_mcu_set_channel_domain(phy->mt76);

	/* as gen4m: the passive scan channels first */
	ret = mt6765_send_domain_info(wmac, true);
	if (ret)
		return ret;

	return mt6765_send_domain_info(wmac, false);
}

/*
 * Without single-SKU support the firmware takes one power limit table for
 * the country (CMD_SET_COUNTRY_POWER_LIMIT): per channel, a limit for CCK
 * and for the low and high MCS of each bandwidth, in 0.5 dBm.
 */
#define MT6765_POWER_LIMIT_TABLE		4
#define MT6765_POWER_LIMIT_CHANNELS		61
#define MT6765_POWER_LIMIT_MAX			63	/* 31.5 dBm */

struct mt6765_chan_power_limit {
	u8 chan;
	s8 cck;
	s8 mcs[8];		/* 20, 40, 80 and 160 MHz; low and high MCS */
	u8 flag;
	u8 rsv;
} __packed;

struct mt6765_power_limit_req {
	__le16 country;		/* first letter in the high byte */
	u8 category;
	u8 n_chan;
	u8 keep;		/* add to the table sent before */
	u8 band_idx;
	u8 type;		/* 0: CCK and 11ac rates */
	u8 version;
	struct mt6765_chan_power_limit chan[MT6765_POWER_LIMIT_CHANNELS];
} __packed;

static int mt6765_send_power_limits(struct mt6765_wmac *wmac,
				    struct mt6765_power_limit_req *req)
{
	struct mt7615_dev *dev = wmac->dev;
	int ret;

	ret = mt76_mcu_send_msg(&dev->mt76,
				MCU_CE_CMD(SET_COUNTRY_POWER_LIMIT),
				req, sizeof(*req), false);
	req->keep = 1;
	req->n_chan = 0;
	memset(req->chan, 0, sizeof(req->chan));

	return ret;
}

static int mt6765_set_power_limits(struct mt6765_wmac *wmac)
{
	struct mt7615_dev *dev = wmac->dev;
	struct mt76_phy *mphy = &dev->mphy;
	struct ieee80211_supported_band *sbands[] = {
		mphy->cap.has_2ghz ? &mphy->sband_2g.sband : NULL,
		mphy->cap.has_5ghz ? &mphy->sband_5g.sband : NULL,
	};
	const char *alpha2 = dev->mt76.alpha2;
	struct mt6765_power_limit_req *req;
	int tx_power, b, i, ret = 0;

	req = kzalloc(sizeof(*req), GFP_KERNEL);
	if (!req)
		return -ENOMEM;

	if (!alpha2[0])
		alpha2 = "00";
	req->country = cpu_to_le16(alpha2[0] << 8 | alpha2[1]);
	req->category = MT6765_POWER_LIMIT_TABLE;
	req->version = 1;

	/* the user limit, 0 when none is set */
	tx_power = 2 * mphy->hw->conf.power_level;
	if (!tx_power)
		tx_power = 127;

	for (b = 0; b < ARRAY_SIZE(sbands); b++) {
		struct ieee80211_supported_band *sband = sbands[b];

		for (i = 0; sband && i < sband->n_channels; i++) {
			struct ieee80211_channel *ch = &sband->channels[i];
			struct mt6765_chan_power_limit *lim;
			s8 power;

			if (ch->flags & IEEE80211_CHAN_DISABLED)
				continue;

			if (req->n_chan == MT6765_POWER_LIMIT_CHANNELS) {
				ret = mt6765_send_power_limits(wmac, req);
				if (ret)
					goto out;
			}

			/* the regulatory limit, then the SAR one */
			power = mt76_connac_get_ch_power(mphy, ch, tx_power);
			power = mt76_get_sar_power(mphy, ch, power);
			power = min_t(s8, power, MT6765_POWER_LIMIT_MAX);

			lim = &req->chan[req->n_chan++];
			lim->chan = ch->hw_value;
			lim->cck = power;
			memset(lim->mcs, power, sizeof(lim->mcs));
		}
	}

	if (req->n_chan || !req->keep)
		ret = mt6765_send_power_limits(wmac, req);
out:
	kfree(req);

	return ret;
}

static int mt6765_set_rate_txpower(struct mt7615_phy *phy)
{
	struct mt6765_wmac *wmac = mt6765_wmac(phy->dev);

	if (wmac->fw_single_sku)
		return mt76_connac_mcu_set_rate_txpower(phy->mt76);

	return mt6765_set_power_limits(wmac);
}

/*
 * The firmware gave the WMAC back. If the radio went to deep sleep, the
 * WFDMA starts over at the first descriptor of its TX rings. Nothing was in
 * flight there: the firmware only gets the WMAC once the rings are empty.
 */
static void mt6765_awake(struct mt7615_dev *dev)
{
	const struct mt76_bus_ops *bus = dev->bus_ops;
	int i;

	if (bus->rr(&dev->mt76, MT6765_HIF_SCRATCH) != MT6765_HIF_SCRATCH_RESET)
		return;

	/* this also takes over the index of the engine */
	for (i = 0; i < __MT_TXQ_MAX; i++)
		mt76_queue_tx_cleanup(dev, dev->mphy.q_tx[i], true);

	for (i = 0; i < __MT_MCUQ_MAX; i++)
		mt76_queue_tx_cleanup(dev, dev->mt76.q_mcu[i], true);

	bus->wr(&dev->mt76, MT6765_HIF_SCRATCH, MT6765_HIF_SCRATCH_MAGIC);
	dev->pm.stats.lp_wake++;
}

static const struct mt7615_soc_ops mt6765_soc_ops = {
	.awake = mt6765_awake,
	.emi_write = mt6765_emi_write,
	.mcu_timeout = mt6765_mcu_timeout,
	.set_channel_domain = mt6765_set_channel_domain,
	.set_rate_txpower = mt6765_set_rate_txpower,
};

static int mt6765_drv_own(struct mt7615_dev *dev)
{
	mt76_wr(dev, MT_CONN_HIF_ON_LPCTL, MT_CFG_LPCR_HOST_DRV_OWN);
	if (!mt76_poll_msec(dev, MT_CONN_HIF_ON_LPCTL,
			    MT_CFG_LPCR_HOST_FW_OWN, 0, 3000)) {
		dev_err(dev->mt76.dev, "driver own failed\n");
		return -ETIMEDOUT;
	}

	return 0;
}

static int mt6765_mcu_set_nvram(struct mt6765_wmac *wmac)
{
	struct mt7615_dev *dev = wmac->dev;

	if (!wmac->have_nvram)
		return 0;

	/* CMD_ID_SET_NVRAM_SETTINGS: the whole record, not acknowledged */
	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_NVRAM),
				 wmac->nvram, sizeof(wmac->nvram), false);
}

static void mt6765_parse_phy_cap(struct mt6765_wmac *wmac, const void *data,
				 int len)
{
	const struct {
		u8 ht;
		u8 vht;
		u8 has_5ghz;
		u8 max_bw;
		u8 nss;
		u8 dbdc;
		u8 tx_ldpc;
		u8 rx_ldpc;
		u8 tx_stbc;
		u8 rx_stbc;
	} *cap = data;

	if (len < sizeof(*cap))
		return;

	wmac->fw_has_5ghz = cap->has_5ghz;
	wmac->fw_ldpc = cap->tx_ldpc && cap->rx_ldpc;
	if (cap->nss)
		wmac->fw_nss = cap->nss;
}

static void mt6765_parse_mac_cap(struct mt6765_wmac *wmac, const void *data,
				 int len)
{
	const struct {
		u8 hw_bss;
		u8 wmm_sets;
		u8 wtbl_entries;
		u8 sw_bss;
	} *cap = data;

	if (len < sizeof(*cap))
		return;

	dev_dbg(wmac->dev->mt76.dev, "%u BSS, %u WMM sets, %u stations\n",
		cap->hw_bss, cap->wmm_sets, cap->wtbl_entries);

	if (cap->wmm_sets)
		wmac->dev->fw_wmm_sets = min(cap->wmm_sets, MT7615_MAX_WMM_SETS);
}

static int mt6765_mcu_get_nic_capability(struct mt6765_wmac *wmac)
{
	struct mt7615_dev *dev = wmac->dev;
	struct {
		__le16 n_element;
		u8 rsv[2];
	} __packed *hdr;
	struct sk_buff *skb;
	int ret, i;

	dev->fw_wmm_sets = 1;

	ret = mt76_mcu_send_and_get_msg(&dev->mt76, MCU_CE_QUERY(GET_NIC_CAPAB),
					NULL, 0, true, &skb);
	if (ret)
		return ret;

	/* the event payload follows the MCU RX descriptor */
	skb_pull(skb, sizeof(struct mt7615_mcu_rxd));

	hdr = (void *)skb->data;
	if (skb->len < sizeof(*hdr)) {
		ret = -EINVAL;
		goto out;
	}
	skb_pull(skb, sizeof(*hdr));

	for (i = 0; i < le16_to_cpu(hdr->n_element); i++) {
		struct {
			__le32 type;
			__le32 len;
		} __packed *tlv = (void *)skb->data;
		u32 len;

		if (skb->len < sizeof(*tlv))
			break;
		skb_pull(skb, sizeof(*tlv));

		len = le32_to_cpu(tlv->len);
		if (skb->len < len)
			break;

		switch (le32_to_cpu(tlv->type)) {
		case MT_NIC_CAP_MAC_ADDR:
			if (len >= ETH_ALEN)
				ether_addr_copy(wmac->fw_macaddr, skb->data);
			break;
		case MT_NIC_CAP_PHY:
			mt6765_parse_phy_cap(wmac, skb->data, len);
			break;
		case MT_NIC_CAP_MAC:
			mt6765_parse_mac_cap(wmac, skb->data, len);
			break;
		case MT_NIC_CAP_SINGLE_SKU:
			wmac->fw_single_sku = true;
			break;
		default:
			break;
		}
		skb_pull(skb, len);
	}

out:
	dev_kfree_skb(skb);

	return ret;
}

static void mt6765_napi_enable(struct mt7615_dev *dev)
{
	int i;

	mt76_worker_enable(&dev->mt76.tx_worker);
	napi_enable(&dev->mt76.tx_napi);
	mt76_for_each_q_rx(&dev->mt76, i)
		napi_enable(&dev->mt76.napi[i]);
	tasklet_enable(&dev->mt76.irq_tasklet);
}

/*
 * While the firmware owns the WMAC, its interrupt mask is out of reach: mask
 * the line instead, until the WMAC is back and the tasklet served it.
 */
static irqreturn_t mt6765_irq_handler(int irq, void *data)
{
	struct mt6765_wmac *wmac = data;

	disable_irq_nosync(irq);
	set_bit(MT6765_IRQ_MASKED, &wmac->irq_flags);

	/* mac80211 takes no frames before it resumes the device */
	if (test_bit(MT6765_IRQ_WAKEUP, &wmac->irq_flags))
		pm_wakeup_hard_event(wmac->pdev);
	else
		tasklet_schedule(&wmac->dev->mt76.irq_tasklet);

	return IRQ_HANDLED;
}

static void mt6765_irq_tasklet(struct tasklet_struct *t)
{
	struct mt7615_dev *dev = from_tasklet(dev, t, mt76.irq_tasklet);
	struct mt6765_wmac *wmac = mt6765_wmac(dev);

	/* the suspend set the interrupts up: leave them to the resume */
	if (test_bit(MT6765_IRQ_WAKEUP, &wmac->irq_flags))
		return;

	/* the polls that end the wake-up schedule the tasklet again */
	if (!mt76_connac_pm_ref(&dev->mphy, &dev->pm)) {
		queue_work(dev->mt76.wq, &dev->pm.wake_work);
		return;
	}

	mt7615_mmio_irq_poll(dev);
	mt76_connac_pm_unref(&dev->mphy, &dev->pm);

	if (test_and_clear_bit(MT6765_IRQ_MASKED, &wmac->irq_flags))
		enable_irq(wmac->irq);
}

/* Give the WMAC to the firmware whenever it is idle, or keep it */
static void mt6765_pm_enable(struct mt7615_dev *dev, bool enable)
{
	mt7615_mutex_acquire(dev);
	dev->pm.enable = enable && dev->pm.enable_user;
	mt7615_mutex_release(dev);
}

/* the interrupt line is off already */
static void mt6765_napi_disable(struct mt7615_dev *dev)
{
	struct mt6765_wmac *wmac = mt6765_wmac(dev);
	int i;

	mt76_for_each_q_rx(&dev->mt76, i)
		napi_disable(&dev->mt76.napi[i]);
	napi_disable(&dev->mt76.tx_napi);
	mt76_worker_disable(&dev->mt76.tx_worker);

	/*
	 * A completing poll unmasks its interrupt through the tasklet: let
	 * the last one run, a disabled tasklet left scheduled never does.
	 */
	tasklet_kill(&dev->mt76.irq_tasklet);
	tasklet_disable(&dev->mt76.irq_tasklet);

	/* it left the line masked if the firmware owned the WMAC */
	if (test_and_clear_bit(MT6765_IRQ_MASKED, &wmac->irq_flags))
		enable_irq(wmac->irq);
}

static int mt6765_power_up(struct mt6765_wmac *wmac)
{
	int ret = 0;

	mutex_lock(&wmac->power_lock);

	if (!wmac->power_ref) {
		ret = mtk_connsys_power_on(wmac->cs, MTK_CONNSYS_FUNC_WIFI);
		if (ret) {
			dev_err(wmac->pdev, "CONNSYS power on failed: %d\n",
				ret);
			goto out;
		}
		wmac->power_ref = true;
	}

	if (!wmac->pa_on) {
		ret = regulator_enable(wmac->vcn33);
		if (ret) {
			dev_err(wmac->pdev, "PA supply failed: %d\n", ret);
			goto out;
		}
		wmac->pa_on = true;
	}
out:
	mutex_unlock(&wmac->power_lock);

	return ret;
}

static void mt6765_power_down(struct mt6765_wmac *wmac)
{
	mutex_lock(&wmac->power_lock);

	if (wmac->pa_on) {
		regulator_disable(wmac->vcn33);
		wmac->pa_on = false;
	}

	if (wmac->power_ref) {
		mtk_connsys_power_off(wmac->cs, MTK_CONNSYS_FUNC_WIFI);
		wmac->power_ref = false;

		/*
		 * Bluetooth may keep CONNSYS powered, and with it a WMAC that
		 * did not stop: its receiver would stay on and keep the SoC
		 * from its deep sleep, for as long as nobody starts it again.
		 */
		if (xchg(&wmac->hung, false))
			mtk_connsys_trigger_reset(wmac->cs,
						  "Wi-Fi did not stop");
	}

	mutex_unlock(&wmac->power_lock);
}

/*
 * Keep the CONNSYS MCU out of its power-save sleep while the host takes the
 * WMAC up or down: it runs the Wi-Fi firmware and cannot answer a sleep
 * request in the middle of a download or a shutdown. Returns whether a
 * reference was taken, for mt6765_awake_put().
 */
static bool mt6765_awake_get(struct mt6765_wmac *wmac)
{
	bool awake;

	mutex_lock(&wmac->power_lock);
	awake = wmac->power_ref;
	if (awake)
		mtk_connsys_awake_get(wmac->cs);
	mutex_unlock(&wmac->power_lock);

	return awake;
}

static void mt6765_awake_put(struct mt6765_wmac *wmac, bool awake)
{
	if (awake)
		mtk_connsys_awake_put(wmac->cs);
}

/*
 * Program the DMA of the powered WMAC and run the firmware. The caller holds
 * a power reference (mt6765_power_up()).
 */
static int mt6765_hw_up(struct mt6765_wmac *wmac)
{
	struct mt7615_dev *dev = wmac->dev;
	int ret;

	lockdep_assert_held(&wmac->lock);

	if (wmac->hw_up)
		return 0;
	/* CONNSYS is going down or coming back: wait for its end */
	if (wmac->in_reset)
		return -EBUSY;

	clear_bit(MT76_STATE_POWER_OFF, &dev->mphy.state);
	clear_bit(MT76_MCU_RESET, &dev->mphy.state);
	clear_bit(MT76_STATE_PM, &dev->mphy.state);

	ret = mt6765_drv_own(dev);
	if (ret)
		goto err_dma;
	/* back to the normal AXI flow control, forced off by a reset */
	mt76_clear(dev, MT_PDMA_SLP_PROT, MT_PDMA_AXI_RREADY_FORCE_HIGH);

	/* give back what the rings held when CONNSYS was reset */
	if (wmac->rings_dirty) {
		mt6765_dma_stop(dev);
		wmac->rings_dirty = false;
	}

	if (!wmac->dma_ready) {
		ret = mt7615_dma_init(dev);
		if (ret)
			goto err_dma;
		wmac->dma_ready = true;
	} else {
		ret = mt6765_dma_restart(dev);
		if (ret)
			goto err_dma;
		mt6765_napi_enable(dev);
	}

	mt76_wr(dev, MT6765_HIF_SCRATCH, MT6765_HIF_SCRATCH_MAGIC);

	set_bit(MT76_STATE_INITIALIZED, &dev->mphy.state);
	enable_irq(wmac->irq);

	ret = mt7615_mcu_init(dev);
	if (ret)
		goto err_irq;

	ret = mt6765_mcu_set_nvram(wmac);
	if (ret)
		goto err_mcu;

	wmac->hw_up = true;

	return 0;

err_mcu:
	clear_bit(MT76_STATE_MCU_RUNNING, &dev->mphy.state);
err_irq:
	disable_irq(wmac->irq);
	clear_bit(MT76_STATE_INITIALIZED, &dev->mphy.state);
	mt6765_napi_disable(dev);
	mt6765_dma_stop(dev);
err_dma:
	WRITE_ONCE(wmac->hung, true);
	set_bit(MT76_STATE_POWER_OFF, &dev->mphy.state);

	return ret;
}

/*
 * Quiesce the host side. Unless CONNSYS is being reset, stop the firmware
 * and the DMA engine first. The caller then drops its power reference.
 */
static void mt6765_hw_down(struct mt6765_wmac *wmac)
{
	struct mt7615_dev *dev = wmac->dev;

	lockdep_assert_held(&wmac->lock);

	if (!wmac->hw_up)
		return;

	if (!wmac->in_reset &&
	    test_bit(MT76_STATE_MCU_RUNNING, &dev->mphy.state)) {
		/* CMD_ID_NIC_POWER_CTRL: back to the download state */
		mt76_connac_mcu_restart(&dev->mt76);
		if (!mt76_poll_msec(dev, MT_CONN_ON_MISC,
				    MT_TOP_MISC2_FW_N9_RDY, 0, 1000)) {
			dev_warn(dev->mt76.dev, "firmware did not stop\n");
			WRITE_ONCE(wmac->hung, true);
		}
	}
	clear_bit(MT76_STATE_MCU_RUNNING, &dev->mphy.state);

	disable_irq(wmac->irq);
	clear_bit(MT76_STATE_INITIALIZED, &dev->mphy.state);
	mt6765_napi_disable(dev);

	if (!wmac->in_reset) {
		mt6765_dma_stop(dev);
		/*
		 * Bluetooth may keep CONNSYS powered. Its MCU only lets the
		 * radio and the 26 MHz clock sleep while no host owns the
		 * WMAC. The next power-up takes it back.
		 */
		mt76_wr(dev, MT_CONN_HIF_ON_LPCTL, MT_CFG_LPCR_HOST_FW_OWN);
		set_bit(MT76_STATE_POWER_OFF, &dev->mphy.state);
	} else {
		/*
		 * CONNSYS loses power once the notifier returns: the bus
		 * master must be idle by then. Commands in flight hold the
		 * device or the MCU mutex and give up on MT76_MCU_RESET: let
		 * them finish, then keep everyone off the registers. The next
		 * power-up gives the buffers back.
		 */
		if (!test_bit(MT76_STATE_POWER_OFF, &dev->mphy.state)) {
			mt6765_dma_halt(dev);
			/*
			 * The power-off engages the bus protection of
			 * CONNSYS: keep the WFDMA accepting read data, so
			 * that a read still in flight cannot block it. The
			 * power-off resets the bit.
			 */
			mt76_set(dev, MT_PDMA_SLP_PROT,
				 MT_PDMA_AXI_RREADY_FORCE_HIGH);
		}
		mutex_lock(&dev->mt76.mutex);
		mutex_lock(&dev->mt76.mcu.mutex);
		set_bit(MT76_STATE_POWER_OFF, &dev->mphy.state);
		mutex_unlock(&dev->mt76.mcu.mutex);
		mutex_unlock(&dev->mt76.mutex);
		wmac->rings_dirty = true;
	}

	skb_queue_purge(&dev->mt76.mcu.res_q);
	wmac->hw_up = false;
}

static int mt6765_try_start(struct ieee80211_hw *hw)
{
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	struct mt6765_wmac *wmac = mt6765_wmac(dev);
	bool awake;
	int ret;

	ret = mt6765_power_up(wmac);
	if (ret)
		goto err;

	awake = mt6765_awake_get(wmac);
	mutex_lock(&wmac->lock);

	ret = mt6765_hw_up(wmac);
	if (ret)
		goto err_unlock;

	mt7615_init_hw_config(dev);

	ret = wmac->mac80211_start(hw);
	if (ret) {
		mt6765_hw_down(wmac);
		goto err_unlock;
	}

	wmac->started = true;
	mutex_unlock(&wmac->lock);
	mt6765_awake_put(wmac, awake);

	mt6765_pm_enable(dev, true);

	return 0;

err_unlock:
	mutex_unlock(&wmac->lock);
	mt6765_awake_put(wmac, awake);
err:
	mt6765_power_down(wmac);

	return ret;
}

/*
 * mac80211 shuts the interfaces down for good if the device does not start
 * again after a reset. The failed start had CONNSYS reset, or powered off if
 * nobody else uses it: the second one finds a WMAC in its initial state.
 */
static int mt6765_start(struct ieee80211_hw *hw)
{
	int ret = mt6765_try_start(hw);

	if (ret) {
		dev_warn(mt7615_hw_dev(hw)->mt76.dev,
			 "start failed (%d), trying again\n", ret);
		ret = mt6765_try_start(hw);
	}

	return ret;
}

static void mt6765_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	struct mt6765_wmac *wmac = mt6765_wmac(dev);
	bool awake;

	awake = mt6765_awake_get(wmac);

	mt6765_pm_enable(dev, false);
	wmac->mac80211_stop(hw, suspend);

	cancel_work_sync(&dev->reset_work);
	cancel_delayed_work_sync(&dev->coredump.work);

	mutex_lock(&wmac->lock);
	wmac->started = false;
	mt6765_hw_down(wmac);
	mutex_unlock(&wmac->lock);

	mt6765_awake_put(wmac, awake);
	mt6765_power_down(wmac);
}

#ifdef CONFIG_PM
/*
 * System suspend with the station associated: the firmware keeps the
 * association, answers ARP requests and wakes the system up for the frames
 * the packet filter lets through.
 */
#define MT6765_FILTER_DIRECTED		BIT(0)
#define MT6765_FILTER_MULTICAST		BIT(1)	/* the listed groups */
#define MT6765_FILTER_ALL_MULTICAST	BIT(2)
#define MT6765_FILTER_BROADCAST		BIT(3)

#define MT6765_MAX_MCAST		32
#define MT6765_MAX_IPV4			4

struct mt6765_suspend_vif {
	struct ieee80211_vif *sta;
	bool other;
};

static void mt6765_suspend_vif_iter(void *data, u8 *mac,
				    struct ieee80211_vif *vif)
{
	struct mt6765_suspend_vif *ctx = data;

	if (vif->type == NL80211_IFTYPE_P2P_DEVICE)
		return;

	if (vif->type == NL80211_IFTYPE_STATION && !vif->p2p &&
	    vif->cfg.assoc && !ctx->sta)
		ctx->sta = vif;
	else
		ctx->other = true;
}

static int mt6765_set_rx_filter(struct mt7615_dev *dev, u32 filter)
{
	struct {
		__le32 filter;
		u8 rsv[64];
	} __packed req = {
		.filter = cpu_to_le32(filter),
	};

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_RX_FILTER), &req,
				 sizeof(req), false);
}

/* The groups IPv6 needs to keep its addresses and to be found */
static int mt6765_set_suspend_mcast(struct mt7615_dev *dev,
				    struct ieee80211_vif *vif)
{
	struct mt76_vif_link *mvif = (struct mt76_vif_link *)vif->drv_priv;
	static const u8 solicited[] = { 0x33, 0x33, 0xff };
	static const u8 all_nodes[ETH_ALEN] = { 0x33, 0x33, 0, 0, 0, 1 };
	struct net_device *ndev = ieee80211_vif_to_wdev(vif)->netdev;
	struct {
		__le32 count;
		u8 bss_idx;
		u8 rsv[3];
		u8 addr[MT6765_MAX_MCAST][ETH_ALEN];
	} __packed *req;
	struct netdev_hw_addr *ha;
	int ret, n = 0;

	req = kzalloc(sizeof(*req), GFP_KERNEL);
	if (!req)
		return -ENOMEM;

	netif_addr_lock_bh(ndev);
	netdev_for_each_mc_addr(ha, ndev) {
		if (memcmp(ha->addr, solicited, sizeof(solicited)) &&
		    !ether_addr_equal(ha->addr, all_nodes))
			continue;
		if (n == MT6765_MAX_MCAST)
			break;
		ether_addr_copy(req->addr[n++], ha->addr);
	}
	netif_addr_unlock_bh(ndev);

	req->count = cpu_to_le32(n);
	req->bss_idx = mvif->idx;
	ret = mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_MCAST_ADDR), req,
				sizeof(*req), false);
	kfree(req);

	return ret;
}

/* The IPv4 addresses the firmware answers ARP requests for, or none */
static int mt6765_set_arp_offload(struct mt7615_dev *dev,
				  struct ieee80211_vif *vif, bool enable)
{
	struct mt76_vif_link *mvif = (struct mt76_vif_link *)vif->drv_priv;
	struct net_device *ndev = ieee80211_vif_to_wdev(vif)->netdev;
	struct {
		u8 bss_idx;
		u8 count;
		u8 version;
		u8 rsv;
		struct {
			__be32 addr;
			__be32 mask;
		} __packed ip[MT6765_MAX_IPV4];
	} __packed req = {
		.bss_idx = mvif->idx,
		.version = 1,
	};
	const struct in_ifaddr *ifa;
	struct in_device *in_dev;

	rcu_read_lock();
	in_dev = enable ? __in_dev_get_rcu(ndev) : NULL;
	if (in_dev) {
		in_dev_for_each_ifa_rcu(ifa, in_dev) {
			if (req.count == MT6765_MAX_IPV4)
				break;
			req.ip[req.count].addr = ifa->ifa_local;
			req.ip[req.count].mask = ifa->ifa_mask;
			req.count++;
		}
	}
	rcu_read_unlock();

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_IP_ADDRESS), &req,
				 struct_size_t(typeof(req), ip, 0) +
				 max_t(int, req.count, 1) * sizeof(req.ip[0]),
				 false);
}

/* The firmware carries this command out without an answer */
static int mt6765_set_suspend_mode(struct mt7615_dev *dev,
				   struct ieee80211_vif *vif, bool suspend)
{
	struct mt76_vif_link *mvif = (struct mt76_vif_link *)vif->drv_priv;
	struct {
		u8 bss_idx;
		u8 suspend;
		u8 mdtim;	/* listen to every n-th DTIM beacon */
		u8 wow;
		u8 rsv[64];
	} __packed req = {
		.bss_idx = mvif->idx,
		.suspend = suspend,
		.mdtim = 1,
	};

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_SUSPEND_MODE),
				 &req, sizeof(req), false);
}

/* Wait until the DMA has handed every queued command to the firmware */
static int mt6765_mcu_flush(struct mt7615_dev *dev)
{
	struct mt76_queue *q = dev->mt76.q_mcu[MT_MCUQ_WM];
	u32 idx;

	return readl_poll_timeout(&q->regs->dma_idx, idx,
				  idx == READ_ONCE(q->head), 20, 100000);
}

static void mt6765_leave_suspend(struct mt7615_dev *dev,
				 struct ieee80211_vif *vif)
{
	struct mt6765_wmac *wmac = mt6765_wmac(dev);

	mt6765_set_suspend_mode(dev, vif, false);
	mt6765_set_arp_offload(dev, vif, false);
	mt6765_set_rx_filter(dev, MT6765_FILTER_DIRECTED |
				  MT6765_FILTER_ALL_MULTICAST |
				  MT6765_FILTER_BROADCAST);
	mt76_wr(dev, MT_WF_RFCR(0), wmac->rfcr);
}

/*
 * Give the WMAC to the firmware until the resume. From here on, an interrupt
 * wakes the system up, so what the driver itself caused must be over: the
 * polls that taking the WMAC back started, whose end unmasks their interrupt,
 * and the interrupts for the commands that went out.
 */
static int mt6765_suspend_fw_own(struct mt7615_dev *dev)
{
	struct mt6765_wmac *wmac = mt6765_wmac(dev);
	int i, ret;

	lockdep_assert_held(&wmac->lock);
	lockdep_assert_held(&dev->mt76.mutex);

	dev->pm.suspended = true;
	cancel_delayed_work_sync(&dev->pm.ps_work);
	cancel_work_sync(&dev->pm.wake_work);

	disable_irq(wmac->irq);
	set_bit(MT6765_IRQ_WAKEUP, &wmac->irq_flags);

	/* wait for a tasklet that began before, then for what it started */
	tasklet_disable(&dev->mt76.irq_tasklet);
	tasklet_enable(&dev->mt76.irq_tasklet);
	mt76_for_each_q_rx(&dev->mt76, i)
		napi_synchronize(&dev->mt76.napi[i]);
	napi_synchronize(&dev->mt76.tx_napi);
	tasklet_kill(&dev->mt76.irq_tasklet);

	if (test_and_clear_bit(MT6765_IRQ_MASKED, &wmac->irq_flags))
		enable_irq(wmac->irq);

	mt76_wr(dev, MT_INT_MASK_CSR,
		dev->mt76.mmio.irqmask & ~MT_INT_TX_DONE_ALL);
	mt76_wr(dev, MT_INT_SOURCE_CSR, MT_INT_TX_DONE_ALL);

	ret = dev->mcu_ops->set_fw_ctrl(dev);
	if (!ret && !test_bit(MT76_STATE_PM, &dev->mphy.state))
		ret = -EBUSY;
	if (ret) {
		clear_bit(MT6765_IRQ_WAKEUP, &wmac->irq_flags);
		dev->pm.suspended = false;
		tasklet_schedule(&dev->mt76.irq_tasklet);
	}

	/* a frame that came in meanwhile interrupts now */
	enable_irq(wmac->irq);

	return ret;
}

static int mt6765_suspend(struct ieee80211_hw *hw,
			  struct cfg80211_wowlan *wowlan)
{
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	struct mt6765_wmac *wmac = mt6765_wmac(dev);
	struct mt76_phy *mphy = &dev->mphy;
	struct mt6765_suspend_vif ctx = {};
	int ret;

	/*
	 * Even when falling back to a full stop, mac80211 is quiescing.
	 * Removing an interface can wake the radio to talk to firmware.
	 * Prevent that wake from queuing the periodic MAC work again.
	 */
	clear_bit(MT76_STATE_RUNNING, &mphy->state);
	cancel_delayed_work_sync(&dev->phy.scan_work);
	cancel_delayed_work_sync(&mphy->mac_work);

	/* without an association to keep, mac80211 stops the device */
	ieee80211_iterate_active_interfaces_mtx(hw, IEEE80211_IFACE_ITER_NORMAL,
						mt6765_suspend_vif_iter, &ctx);
	if (!ctx.sta || ctx.other || !dev->pm.enable)
		return 1;

	mt7615_mutex_acquire(dev);
	wmac->rfcr = mt76_rr(dev, MT_WF_RFCR(0));
	ret = mt6765_set_suspend_mcast(dev, ctx.sta);
	/*
	 * Broadcasts have to stay: without them, the firmware does not wake
	 * the system for directed frames either, nor does it answer ARP.
	 */
	if (!ret)
		ret = mt6765_set_rx_filter(dev, MT6765_FILTER_DIRECTED |
						MT6765_FILTER_MULTICAST |
						MT6765_FILTER_BROADCAST);
	if (!ret)
		ret = mt6765_set_arp_offload(dev, ctx.sta, true);
	if (!ret)
		ret = mt6765_set_suspend_mode(dev, ctx.sta, true);
	if (!ret)
		ret = mt6765_mcu_flush(dev);
	mt7615_mutex_release(dev);
	if (ret)
		goto err;

	/* the firmware only takes the WMAC once its last frames went out */
	if (!wait_event_timeout(dev->mt76.tx_wait, !dev->mt76.token_count,
				HZ / 5)) {
		ret = -EBUSY;
		goto err;
	}

	/*
	 * The firmware may have taken the WMAC since: get it back. The lock
	 * keeps a CONNSYS reset from disabling the polls being waited for.
	 */
	mutex_lock(&wmac->lock);
	mt7615_mutex_acquire(dev);
	ret = wmac->hw_up ? mt6765_suspend_fw_own(dev) : -EIO;
	mt7615_mutex_release(dev);
	mutex_unlock(&wmac->lock);
	if (ret)
		goto err;

	wmac->irq_wake = !enable_irq_wake(wmac->irq);

	return 0;

err:
	set_bit(MT76_STATE_RUNNING, &mphy->state);
	mt7615_mutex_acquire(dev);
	mt6765_leave_suspend(dev, ctx.sta);
	mt7615_mutex_release(dev);

	return ret;
}

static int mt6765_resume(struct ieee80211_hw *hw)
{
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	struct mt6765_wmac *wmac = mt6765_wmac(dev);
	struct mt6765_suspend_vif ctx = {};

	if (wmac->irq_wake)
		disable_irq_wake(wmac->irq);
	wmac->irq_wake = false;

	if (test_bit(MT6765_IRQ_MASKED, &wmac->irq_flags))
		pm_wakeup_event(wmac->pdev, MT6765_WAKE_MS);

	clear_bit(MT6765_IRQ_WAKEUP, &wmac->irq_flags);
	dev->pm.suspended = false;
	set_bit(MT76_STATE_RUNNING, &dev->mphy.state);

	ieee80211_iterate_active_interfaces_mtx(hw,
						IEEE80211_IFACE_ITER_RESUME_ALL,
						mt6765_suspend_vif_iter, &ctx);

	mt7615_mutex_acquire(dev);
	if (ctx.sta)
		mt6765_leave_suspend(dev, ctx.sta);
	mt7615_mutex_release(dev);

	return 0;
}

static const struct wiphy_wowlan_support mt6765_wowlan = {
	.flags = WIPHY_WOWLAN_ANY,
};

/* Stay associated in system suspend unless userspace sets something else */
static int mt6765_wowlan_init(struct wiphy *wiphy)
{
	struct cfg80211_wowlan *config;

	config = kzalloc(sizeof(*config), GFP_KERNEL);
	if (!config)
		return -ENOMEM;

	config->any = true;
	wiphy->wowlan = &mt6765_wowlan;
	wiphy->wowlan_config = config;	/* cfg80211 frees it */

	return 0;
}
#endif /* CONFIG_PM */

/*
 * mac80211 adds its interfaces and stations again when it restarts the
 * device: forget those of before the reset, the channel the firmware held
 * for one of them, and the scan it did not finish.
 */
static void mt6765_reset_state(struct mt7615_dev *dev)
{
	struct cfg80211_scan_info info = {
		.aborted = true,
	};
	struct mt7615_phy *phy = &dev->phy;

	cancel_delayed_work_sync(&phy->scan_work);
	skb_queue_purge(&phy->scan_event_list);
	clear_bit(MT76_HW_SCHED_SCANNING, &phy->mt76->state);
	if (test_and_clear_bit(MT76_HW_SCANNING, &phy->mt76->state))
		ieee80211_scan_completed(phy->mt76->hw, &info);

	timer_delete_sync(&phy->roc_timer);
	cancel_work_sync(&phy->roc_work);

	mutex_lock(&dev->mt76.mutex);
	phy->roc_join = false;
	clear_bit(MT76_STATE_ROC, &phy->mt76->state);
	dev->omac_mask = 0;
	phy->omac_mask = 0;
	mt76_reset_device(&dev->mt76);
	mutex_unlock(&dev->mt76.mutex);
}

static void mt6765_reconfig_vif_iter(void *priv, u8 *mac,
				     struct ieee80211_vif *vif)
{
	if (vif->type == NL80211_IFTYPE_STATION && vif->cfg.assoc)
		ieee80211_hw_restart_disconnect(vif);
}

/*
 * The hardware numbers the encrypted frames and starts over after a reset:
 * an access point drops them all as replayed until the station connects anew.
 */
static void mt6765_reconfig_complete(struct ieee80211_hw *hw,
				     enum ieee80211_reconfig_type type)
{
	if (type != IEEE80211_RECONFIG_TYPE_RESTART)
		return;

	ieee80211_iterate_active_interfaces_mtx(hw,
						IEEE80211_IFACE_ITER_RESUME_ALL,
						mt6765_reconfig_vif_iter, NULL);
}

static void mt6765_reset_work(struct work_struct *work)
{
	struct mt6765_wmac *wmac = container_of(work, struct mt6765_wmac,
						reset_work);
	struct mt7615_dev *dev = wmac->dev;
	bool restart, failed;

	mutex_lock(&wmac->lock);
	restart = wmac->started && !wmac->hw_up;
	failed = wmac->reset_failed;
	wmac->reset_failed = false;
	/* the reset got in the way of the first power-up */
	if (!wmac->registered && wmac->have_factory_data)
		schedule_work(&dev->mcu_work);
	mutex_unlock(&wmac->lock);

	/*
	 * CONNSYS stayed off with our reference: drop it, the next power-up
	 * brings the subsystem up again.
	 */
	if (failed)
		mt6765_power_down(wmac);

	/* mac80211 starts the device again and replays its state */
	if (restart) {
		mt6765_reset_state(dev);
		ieee80211_restart_hw(mt76_hw(dev));
	}
}

/*
 * CONNSYS goes down. If its firmware owns the WMAC, it won't give it back:
 * the registers stay out of reach until the next power-up, and those who
 * wait for them go on to fail.
 */
static void mt6765_pm_reset(struct mt7615_dev *dev)
{
	dev->pm.enable = false;
	cancel_delayed_work_sync(&dev->pm.ps_work);
	cancel_work_sync(&dev->pm.wake_work);

	mutex_lock(&dev->pm.mutex);
	if (test_bit(MT76_STATE_PM, &dev->mphy.state)) {
		set_bit(MT76_STATE_POWER_OFF, &dev->mphy.state);
		clear_bit(MT76_STATE_PM, &dev->mphy.state);
	}
	mutex_unlock(&dev->pm.mutex);
	wake_up(&dev->pm.wait);
}

static int mt6765_reset_event(struct notifier_block *nb, unsigned long event,
			      void *data)
{
	struct mt6765_wmac *wmac = container_of(nb, struct mt6765_wmac,
						reset_nb);
	struct mt7615_dev *dev = wmac->dev;

	switch (event) {
	case MTK_CONNSYS_EVENT_RESET_START:
		dev_warn(wmac->pdev, "CONNSYS reset\n");
		/*
		 * Commands waiting for an answer give up, and until the
		 * firmware runs again, new ones fail at once.
		 */
		set_bit(MT76_MCU_RESET, &dev->mphy.state);
		wake_up(&dev->mt76.mcu.wait);

		mt6765_pm_reset(dev);

		mutex_lock(&wmac->lock);
		wmac->in_reset = true;
		mt6765_hw_down(wmac);
		WRITE_ONCE(wmac->hung, false);
		mutex_unlock(&wmac->lock);
		break;
	case MTK_CONNSYS_EVENT_RESET_DONE:
	case MTK_CONNSYS_EVENT_RESET_FAILED:
		mutex_lock(&wmac->lock);
		wmac->in_reset = false;
		wmac->reset_failed = event == MTK_CONNSYS_EVENT_RESET_FAILED;
		mutex_unlock(&wmac->lock);

		queue_work(system_long_wq, &wmac->reset_work);
		break;
	default:
		break;
	}

	return NOTIFY_OK;
}

/* The factory record, then the eFuse, then the fallback from userspace */
static void mt6765_select_macaddr(struct mt6765_wmac *wmac)
{
	struct mt76_phy *mphy = &wmac->dev->mphy;

	if (wmac->have_nvram &&
	    is_valid_ether_addr(wmac->nvram + MT6765_NVRAM_MAC)) {
		ether_addr_copy(mphy->macaddr, wmac->nvram + MT6765_NVRAM_MAC);
		wmac->mac_origin = "nvram";
	} else if (is_valid_ether_addr(wmac->fw_macaddr)) {
		ether_addr_copy(mphy->macaddr, wmac->fw_macaddr);
		wmac->mac_origin = "efuse";
	} else if (is_valid_ether_addr(wmac->fallback_macaddr)) {
		ether_addr_copy(mphy->macaddr, wmac->fallback_macaddr);
		wmac->mac_origin = "fallback";
	} else {
		dev_warn(wmac->pdev, "no MAC address, using a random one\n");
		eth_random_addr(mphy->macaddr);
		wmac->mac_origin = "random";
	}
}

static void mt6765_set_caps(struct mt6765_wmac *wmac)
{
	struct mt7615_dev *dev = wmac->dev;
	struct mt76_phy *mphy = &dev->mphy;
	struct wiphy *wiphy = mphy->hw->wiphy;
	bool has_5ghz = wmac->fw_has_5ghz;

	/* gen4m: ucEnable5GBand && ucSupport5GBand && !fgIsHw5GBandDisabled */
	if (wmac->have_nvram)
		has_5ghz &= wmac->nvram[MT6765_NVRAM_ENABLE_5G] &&
			    wmac->nvram[MT6765_NVRAM_SUPPORT_5G];

	mphy->cap.has_2ghz = true;
	mphy->cap.has_5ghz = has_5ghz;
	/* advertised without a decoder, an AP finds no HT rate that works */
	mphy->cap.no_ldpc = !wmac->fw_ldpc;

	dev->chainmask = BIT(clamp_t(u8, wmac->fw_nss, 1, 2)) - 1;
	mphy->antenna_mask = dev->chainmask;
	mphy->chainmask = dev->chainmask;
	wiphy->available_antennas_tx = dev->chainmask;
	wiphy->available_antennas_rx = dev->chainmask;
}

/* First power-up: learn what the firmware reports, then register. */
static void mt6765_register_work(struct work_struct *work)
{
	struct mt7615_dev *dev = container_of(work, struct mt7615_dev,
					      mcu_work);
	struct mt6765_wmac *wmac = mt6765_wmac(dev);
	bool awake;
	int ret;

	if (wmac->registered)
		return;

	ret = mt6765_power_up(wmac);
	if (ret)
		goto err;

	awake = mt6765_awake_get(wmac);
	mutex_lock(&wmac->lock);

	ret = mt6765_hw_up(wmac);
	if (ret) {
		mutex_unlock(&wmac->lock);
		mt6765_awake_put(wmac, awake);
		mt6765_power_down(wmac);
		/* retried once CONNSYS is back */
		if (ret == -EBUSY)
			return;
		goto err;
	}

	mt7615_init_work(dev);

	ret = mt6765_mcu_get_nic_capability(wmac);
	if (ret)
		dev_warn(wmac->pdev, "no NIC capability: %d\n", ret);

	mt6765_hw_down(wmac);

	mt6765_select_macaddr(wmac);
	mt6765_set_caps(wmac);
#ifdef CONFIG_PM
	if (mt6765_wowlan_init(dev->mphy.hw->wiphy))
		dev_warn(wmac->pdev, "no wake-up from system suspend\n");
#endif

	mutex_unlock(&wmac->lock);
	mt6765_awake_put(wmac, awake);

	mt6765_power_down(wmac);

	ret = mt76_register_device(&dev->mt76, true, mt76_rates,
				   ARRAY_SIZE(mt76_rates));
	if (ret) {
		dev_err(wmac->pdev, "registration failed: %d\n", ret);
		return;
	}

	mt7615_init_txpower(dev, &dev->mphy.sband_2g.sband);
	mt7615_init_txpower(dev, &dev->mphy.sband_5g.sband);

	ret = mt7615_thermal_init(dev);
	if (ret)
		dev_warn(wmac->pdev, "no hwmon device: %d\n", ret);
	mt7615_init_debugfs(dev);

	mutex_lock(&wmac->lock);
	wmac->registered = true;
	mutex_unlock(&wmac->lock);

	dev_info(wmac->pdev, "%pM, %s%s\n", dev->mphy.macaddr,
		 dev->mphy.cap.has_5ghz ? "2.4 and 5 GHz" : "2.4 GHz",
		 wmac->fw_single_sku ? ", single SKU" : "");

	return;

err:
	dev_err(wmac->pdev, "bring-up failed: %d\n", ret);
}

/*
 * "factory_data": what the unit's factory data holds for Wi-Fi, written once
 * by userspace at boot, in one write at offset 0:
 *
 *   - the factory record (WIFI_CFG_PARAM_STRUCT, 2048 bytes) followed by
 *     the fallback MAC address (6 bytes), or
 *   - the fallback MAC address alone, when the unit has no record.
 *
 * The fallback address is used only when neither the record nor the eFuse
 * holds one; an all-zero fallback means there is none.
 */
static ssize_t factory_data_write(struct file *filp, struct kobject *kobj,
				  const struct bin_attribute *attr, char *buf,
				  loff_t off, size_t count)
{
	struct mt76_dev *mdev = dev_get_drvdata(kobj_to_dev(kobj));
	struct mt7615_dev *dev = container_of(mdev, struct mt7615_dev, mt76);
	struct mt6765_wmac *wmac = mt6765_wmac(dev);
	bool nvram = count == MT6765_NVRAM_SIZE + ETH_ALEN;
	const u8 *fallback = buf + (nvram ? MT6765_NVRAM_SIZE : 0);
	ssize_t ret = count;

	if (off != 0 || (!nvram && count != ETH_ALEN))
		return -EINVAL;

	mutex_lock(&wmac->lock);

	if (wmac->have_factory_data) {
		/* the wiphy has its address: only a repeat is accepted */
		if (nvram != wmac->have_nvram ||
		    (nvram && memcmp(wmac->nvram, buf, MT6765_NVRAM_SIZE)) ||
		    memcmp(wmac->fallback_macaddr, fallback, ETH_ALEN))
			ret = -EBUSY;
		goto out;
	}

	if (nvram)
		memcpy(wmac->nvram, buf, MT6765_NVRAM_SIZE);
	wmac->have_nvram = nvram;
	memcpy(wmac->fallback_macaddr, fallback, ETH_ALEN);
	wmac->have_factory_data = true;

	schedule_work(&dev->mcu_work);
out:
	mutex_unlock(&wmac->lock);

	return ret;
}
static const BIN_ATTR_WO(factory_data, MT6765_NVRAM_SIZE + ETH_ALEN);

/* "mac_origin": where the address of the wiphy comes from */
static ssize_t mac_origin_show(struct device *pdev,
			       struct device_attribute *attr, char *buf)
{
	struct mt76_dev *mdev = dev_get_drvdata(pdev);
	struct mt7615_dev *dev = container_of(mdev, struct mt7615_dev, mt76);
	struct mt6765_wmac *wmac = mt6765_wmac(dev);
	const char *origin;

	mutex_lock(&wmac->lock);
	origin = wmac->mac_origin;
	mutex_unlock(&wmac->lock);

	if (!origin)
		return -EAGAIN;

	return sysfs_emit(buf, "%s\n", origin);
}
static DEVICE_ATTR_RO(mac_origin);

static struct attribute *mt6765_attrs[] = {
	&dev_attr_mac_origin.attr,
	NULL,
};

static const struct bin_attribute *const mt6765_bin_attrs[] = {
	&bin_attr_factory_data,
	NULL,
};

static const struct attribute_group mt6765_group = {
	.attrs = mt6765_attrs,
	.bin_attrs = mt6765_bin_attrs,
};

static const struct attribute_group *mt6765_groups[] = {
	&mt6765_group,
	NULL,
};

static int mt6765_wmac_probe(struct platform_device *pdev)
{
	struct mt6765_wmac *wmac;
	struct mt7615_dev *dev;
	struct resource *res;
	void __iomem *base;
	int ret;

	wmac = devm_kzalloc(&pdev->dev, sizeof(*wmac), GFP_KERNEL);
	if (!wmac)
		return -ENOMEM;

	wmac->pdev = &pdev->dev;
	mutex_init(&wmac->power_lock);
	mutex_init(&wmac->lock);
	INIT_WORK(&wmac->reset_work, mt6765_reset_work);
	wmac->fw_has_5ghz = true;
	wmac->fw_nss = 1;

	wmac->cs = devm_mtk_connsys_get(&pdev->dev);
	if (IS_ERR(wmac->cs))
		return dev_err_probe(&pdev->dev, PTR_ERR(wmac->cs),
				     "no CONNSYS\n");

	wmac->vcn33 = devm_regulator_get(&pdev->dev, "vcn33");
	if (IS_ERR(wmac->vcn33))
		return dev_err_probe(&pdev->dev, PTR_ERR(wmac->vcn33),
				     "no PA supply\n");

	ret = regulator_set_voltage(wmac->vcn33, MT6765_VCN33_UV,
				    MT6765_VCN33_UV);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "PA supply voltage\n");

	wmac->irq = platform_get_irq(pdev, 0);
	if (wmac->irq < 0)
		return wmac->irq;

	/* the window is shared with the CONNSYS core: map, don't claim */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	base = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!base)
		return -ENOMEM;

	/*
	 * The WMAC may only reach its own bounce pool, which the OF core
	 * attaches through "memory-region".
	 */
	if (!is_swiotlb_for_alloc(&pdev->dev))
		return dev_err_probe(&pdev->dev, -ENODEV,
				     "no restricted DMA pool\n");

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	dev = mt7615_mmio_alloc(&pdev->dev, base, mt6765_reg_map);
	if (IS_ERR(dev))
		return PTR_ERR(dev);

	/* mt76 sets it only at registration, which comes later here */
	platform_set_drvdata(pdev, &dev->mt76);

	/* the firmware wakes the system up for the frames it lets through */
	ret = devm_device_init_wakeup(&pdev->dev);
	if (ret)
		goto err_free;

	wmac->dev = dev;
	dev->soc_ops = &mt6765_soc_ops;
	dev->soc_priv = wmac;
	dev->mt76.rev = 0x6765 << 16;
	dev->mt76.token_size = MT6765_TOKEN_SIZE;
	dev->chainmask = 1;
	set_bit(MT76_STATE_POWER_OFF, &dev->mphy.state);

	wmac->mac80211_start = dev->ops->start;
	wmac->mac80211_stop = dev->ops->stop;
	dev->ops->start = mt6765_start;
	dev->ops->stop = mt6765_stop;
	dev->ops->reconfig_complete = mt6765_reconfig_complete;
#ifdef CONFIG_PM
	dev->ops->suspend = mt6765_suspend;
	dev->ops->resume = mt6765_resume;
	/* the common rekey offload needs unified commands */
	dev->ops->set_rekey_data = NULL;
#endif

	/*
	 * No eFuse image: the firmware calibrates from the NVRAM record. The
	 * common code still reads a few flags from a zeroed EEPROM buffer.
	 */
	ret = mt76_eeprom_init(&dev->mt76, MT7663_EEPROM_SIZE);
	if (ret < 0)
		goto err_free;

	tasklet_setup(&dev->mt76.irq_tasklet, mt6765_irq_tasklet);
	ret = devm_request_irq(&pdev->dev, wmac->irq, mt6765_irq_handler,
			       IRQF_NO_AUTOEN, dev_name(&pdev->dev), wmac);
	if (ret)
		goto err_free;

	mt7615_init_device(dev);
	dev->pm.enable_user = true;
	INIT_WORK(&dev->reset_work, mt7615_mac_reset_work);
	INIT_WORK(&dev->mcu_work, mt6765_register_work);

	/* beacons and management frames use WTBL entry 0 */
	dev->mt76.global_wcid.idx = mt76_wcid_alloc(dev->mt76.wcid_mask,
						    MT7615_WTBL_STA - 1);
	dev->mt76.global_wcid.hw_key_idx = -1;
	rcu_assign_pointer(dev->mt76.wcid[dev->mt76.global_wcid.idx],
			   &dev->mt76.global_wcid);

	wmac->reset_nb.notifier_call = mt6765_reset_event;
	ret = mtk_connsys_register_notifier(wmac->cs, &wmac->reset_nb);
	if (ret)
		goto err_free;

	return 0;

err_free:
	mt76_free_device(&dev->mt76);

	return ret;
}

static void mt6765_wmac_remove(struct platform_device *pdev)
{
	struct mt76_dev *mdev = platform_get_drvdata(pdev);
	struct mt7615_dev *dev = container_of(mdev, struct mt7615_dev, mt76);
	struct mt6765_wmac *wmac = mt6765_wmac(dev);
	bool awake;

	mtk_connsys_unregister_notifier(wmac->cs, &wmac->reset_nb);
	cancel_work_sync(&wmac->reset_work);
	cancel_work_sync(&dev->mcu_work);

	if (wmac->registered)
		mt76_unregister_device(&dev->mt76);

	awake = mt6765_awake_get(wmac);
	mutex_lock(&wmac->lock);
	mt6765_hw_down(wmac);
	mutex_unlock(&wmac->lock);
	mt6765_awake_put(wmac, awake);

	/*
	 * Freeing the rings resets their registers: power the WMAC once
	 * more for it. The buffers themselves went back at power-down.
	 */
	if (wmac->dma_ready && !mt6765_power_up(wmac)) {
		awake = mt6765_awake_get(wmac);
		mutex_lock(&wmac->lock);
		clear_bit(MT76_STATE_POWER_OFF, &dev->mphy.state);
		if (!mt6765_drv_own(dev)) {
			if (wmac->rings_dirty)
				mt6765_dma_stop(dev);
			/*
			 * mt7615_dma_cleanup() disables the TX worker and
			 * NAPI itself; the RX NAPIs have to stay disabled.
			 */
			mt76_worker_enable(&dev->mt76.tx_worker);
			napi_enable(&dev->mt76.tx_napi);
			mt7615_dma_cleanup(dev);
			wmac->dma_ready = false;
		}
		set_bit(MT76_STATE_POWER_OFF, &dev->mphy.state);
		mutex_unlock(&wmac->lock);
		mt6765_awake_put(wmac, awake);
	}
	mt6765_power_down(wmac);
	if (wmac->dma_ready)
		dev_warn(&pdev->dev, "DMA rings not freed\n");

	tasklet_kill(&dev->mt76.irq_tasklet);

	mt76_free_device(&dev->mt76);
}

static const struct of_device_id mt6765_wmac_of_match[] = {
	{ .compatible = "mediatek,mt6765-wmac" },
	{},
};
MODULE_DEVICE_TABLE(of, mt6765_wmac_of_match);

struct platform_driver mt6765_wmac_driver = {
	.driver = {
		.name = "mt6765-wmac",
		.of_match_table = mt6765_wmac_of_match,
		.dev_groups = mt6765_groups,
	},
	.probe = mt6765_wmac_probe,
	.remove = mt6765_wmac_remove,
};

MODULE_FIRMWARE(MT6765_FIRMWARE_N9);
