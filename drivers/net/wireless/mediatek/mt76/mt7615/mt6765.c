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
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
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

struct mt6765_wmac {
	struct mt7615_dev *dev;
	struct device *pdev;
	struct mtk_connsys *cs;
	struct regulator *vcn33;
	struct notifier_block reset_nb;
	int irq;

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

	/* factory data from userspace */
	bool have_factory_data;
	bool have_nvram;
	u8 nvram[MT6765_NVRAM_SIZE];
	u8 fallback_macaddr[ETH_ALEN];
	const char *mac_origin;

	/* capabilities reported by the firmware */
	bool fw_single_sku;	/* takes the cfg80211 channels and limits */
	bool fw_has_5ghz;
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

static const struct mt7615_soc_ops mt6765_soc_ops = {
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

static void mt6765_parse_phy_cap(struct mt6765_wmac *wmac, const u8 *data,
				 int len)
{
	/* CAP_PHY_CAP: ht, vht, 5g, max bw, nss, dbdc, ... */
	if (len < 5)
		return;

	wmac->fw_has_5ghz = data[2];
	if (data[4])
		wmac->fw_nss = data[4];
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

/* the interrupt line is off already */
static void mt6765_napi_disable(struct mt7615_dev *dev)
{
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
				    MT_TOP_MISC2_FW_N9_RDY, 0, 1000))
			dev_warn(dev->mt76.dev, "firmware did not stop\n");
	}
	clear_bit(MT76_STATE_MCU_RUNNING, &dev->mphy.state);

	disable_irq(wmac->irq);
	clear_bit(MT76_STATE_INITIALIZED, &dev->mphy.state);
	mt6765_napi_disable(dev);

	if (!wmac->in_reset) {
		mt6765_dma_stop(dev);
		set_bit(MT76_STATE_POWER_OFF, &dev->mphy.state);
	} else {
		/*
		 * CONNSYS loses power once the notifier returns: the bus
		 * master must be idle by then. Commands in flight hold the
		 * device or the MCU mutex and give up on MT76_MCU_RESET: let
		 * them finish, then keep everyone off the registers. The next
		 * power-up gives the buffers back.
		 */
		mt6765_dma_halt(dev);
		/*
		 * The power-off engages the bus protection of CONNSYS: keep
		 * the WFDMA accepting read data, so that a read still in
		 * flight cannot block it. The power-off resets the bit.
		 */
		mt76_set(dev, MT_PDMA_SLP_PROT, MT_PDMA_AXI_RREADY_FORCE_HIGH);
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

static int mt6765_start(struct ieee80211_hw *hw)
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

	return 0;

err_unlock:
	mutex_unlock(&wmac->lock);
	mt6765_awake_put(wmac, awake);
err:
	mt6765_power_down(wmac);

	return ret;
}

static void mt6765_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	struct mt6765_wmac *wmac = mt6765_wmac(dev);
	bool awake;

	awake = mt6765_awake_get(wmac);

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

/*
 * mac80211 adds its interfaces and stations again when it restarts the
 * device: forget those of before the reset, and the channel the firmware
 * held for one of them.
 */
static void mt6765_reset_state(struct mt7615_dev *dev)
{
	struct mt7615_phy *phy = &dev->phy;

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

		mutex_lock(&wmac->lock);
		wmac->in_reset = true;
		mt6765_hw_down(wmac);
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
#ifdef CONFIG_PM
	/* wake-on-WLAN and the rekey offload need unified commands */
	dev->ops->suspend = NULL;
	dev->ops->resume = NULL;
	dev->ops->set_rekey_data = NULL;
#endif

	/*
	 * No eFuse image: the firmware calibrates from the NVRAM record. The
	 * common code still reads a few flags from a zeroed EEPROM buffer.
	 */
	ret = mt76_eeprom_init(&dev->mt76, MT7663_EEPROM_SIZE);
	if (ret < 0)
		goto err_free;

	ret = mt7615_mmio_request_irq(dev, wmac->irq, IRQF_NO_AUTOEN);
	if (ret)
		goto err_free;

	mt7615_init_device(dev);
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
