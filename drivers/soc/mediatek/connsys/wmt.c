// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek CONNSYS core: WMT, the management protocol of the CONNSYS MCU,
 * and the firmware it is brought up with.
 *
 * A WMT command is 0x01, opcode, 16-bit length, parameters; the firmware
 * answers every command with an event: 0x02, opcode, 16-bit length,
 * status, data. Both travel on STP channel 4.
 *
 * The firmware is in two parts. The RAM code of the MCU, Bluetooth and
 * Wi-Fi ("ram_*" files, 48-byte header) is copied into the CONNSYS memory
 * (EMI) while the MCU is held in reset, at the offset its header names.
 * Once the MCU runs, its patch ("patch_mcu", 28-byte header) is sent over
 * WMT: a PDA download command announces address and size, then the image
 * follows as raw bytes on the BTIF.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/regulator/consumer.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "connsys.h"

#define WMT_TIMEOUT_MS		2000
#define WMT_CAL_TIMEOUT_MS	5000

#define WMT_OP_PATCH		0x01
#define WMT_OP_TEST		0x02
#define WMT_OP_FUNC_CTRL	0x06
#define WMT_OP_STP		0x04
#define WMT_OP_STRAP		0x05
#define WMT_OP_RESET		0x07
#define WMT_OP_REG		0x08
#define WMT_OP_COEX		0x10
#define WMT_OP_CAL		0x14

/* Patch file headers */
#define RAM_HDR_LEN		48
#define RAM_HDR_SWVER		0x16	/* 16-bit, big endian */
#define RAM_HDR_ADDR		0x18
#define MCU_HDR_LEN		28
#define MCU_HDR_SWVER		0x16
#define MCU_HDR_ADDR		0x18
#define MCU_PATCH_CSUM_LEN	2

#define PDA_HDR_LEN		12
#define PDA_FRAG_LEN		1000

/* Calibration subcommands */
#define CAL_START		0x01
#define CAL_RESTORE		0x02
#define CAL_GET			0x03

void connsys_wmt_setup(struct mtk_connsys *cs)
{
	struct connsys_wmt *wmt = &cs->wmt;

	mutex_init(&wmt->lock);
	spin_lock_init(&wmt->evt_lock);
	init_completion(&wmt->done);
}

void connsys_wmt_event(struct mtk_connsys *cs, const u8 *evt, size_t len)
{
	struct connsys_wmt *wmt = &cs->wmt;
	unsigned long flags;

	spin_lock_irqsave(&wmt->evt_lock, flags);
	if (wmt->waiting) {
		wmt->evt_len = min(len, sizeof(wmt->evt));
		memcpy(wmt->evt, evt, wmt->evt_len);
		wmt->waiting = false;
		complete(&wmt->done);
	} else {
		dev_dbg(cs->dev, "WMT: unsolicited event %*ph\n",
			(int)min_t(size_t, len, 16), evt);
	}
	spin_unlock_irqrestore(&wmt->evt_lock, flags);
}

/*
 * Send a WMT command and wait for its event, which is copied to @evt.
 * A missing event is fatal for the firmware: the caller resets.
 */
int connsys_wmt_cmd(struct mtk_connsys *cs, const u8 *cmd, size_t len,
		    u8 *evt, size_t evt_max, size_t *evt_len,
		    unsigned int timeout_ms)
{
	struct connsys_wmt *wmt = &cs->wmt;
	struct sk_buff *skb;
	unsigned long flags;
	int ret;

	skb = alloc_skb(len + 8, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	skb_reserve(skb, 4);
	skb_put_data(skb, cmd, len);

	mutex_lock(&wmt->lock);

	spin_lock_irqsave(&wmt->evt_lock, flags);
	reinit_completion(&wmt->done);
	wmt->waiting = true;
	spin_unlock_irqrestore(&wmt->evt_lock, flags);

	ret = connsys_stp_send(cs, STP_TYPE_WMT, skb);
	if (ret)
		goto out;

	if (!wait_for_completion_timeout(&wmt->done,
					 msecs_to_jiffies(timeout_ms))) {
		dev_err(cs->dev, "WMT: no event for command %*ph\n",
			(int)min_t(size_t, len, 8), cmd);
		dev_err(cs->dev, "STP: mode %d, parser state %d, %u junk bytes\n",
			cs->stp.mode, cs->stp.pstate, cs->stp.junk);
		connsys_btif_dump(cs);
		ret = -ETIMEDOUT;
		goto out;
	}

	if (evt) {
		*evt_len = min(wmt->evt_len, evt_max);
		memcpy(evt, wmt->evt, *evt_len);
	}
out:
	spin_lock_irqsave(&wmt->evt_lock, flags);
	wmt->waiting = false;
	spin_unlock_irqrestore(&wmt->evt_lock, flags);
	mutex_unlock(&wmt->lock);

	return ret;
}

/* Send a command and check that the event starts with @expect. */
static int wmt_cmd_expect(struct mtk_connsys *cs, const char *what,
			  const u8 *cmd, size_t len,
			  const u8 *expect, size_t expect_len)
{
	u8 evt[64];
	size_t evt_len;
	int ret;

	ret = connsys_wmt_cmd(cs, cmd, len, evt, sizeof(evt), &evt_len,
			      WMT_TIMEOUT_MS);
	if (ret) {
		dev_err(cs->dev, "WMT: %s failed (%d)\n", what, ret);
		return ret;
	}

	if (evt_len < expect_len || memcmp(evt, expect, expect_len)) {
		dev_err(cs->dev, "WMT: %s: unexpected event %*ph\n", what,
			(int)evt_len, evt);
		return -EIO;
	}

	return 0;
}

#define WMT_EXPECT(cs, what, cmd, evt) \
	wmt_cmd_expect(cs, what, cmd, sizeof(cmd), evt, sizeof(evt))

static int wmt_reg_read(struct mtk_connsys *cs, u32 addr, u32 *val)
{
	u8 cmd[20] = { 0x01, WMT_OP_REG, 0x10, 0x00,
		       0x02,		/* read */
		       0x01,		/* register */
		       0x00,
		       0x01 };		/* one register */
	u8 evt[16];
	size_t evt_len;
	int ret;

	put_unaligned_le32(addr, &cmd[8]);
	put_unaligned_le32(0xffffffff, &cmd[16]);

	ret = connsys_wmt_cmd(cs, cmd, sizeof(cmd), evt, sizeof(evt),
			      &evt_len, WMT_TIMEOUT_MS);
	if (ret)
		return ret;

	if (evt_len < 16 || evt[1] != WMT_OP_REG || evt[4] != 0)
		return -EIO;

	*val = get_unaligned_le32(&evt[12]);
	return 0;
}

/*
 * Copy the RAM code of the MCU and of each function into EMI. Called
 * while the MCU is held in reset.
 */
int connsys_load_ram_patches(struct mtk_connsys *cs)
{
	const struct mtk_connsys_data *data = cs->data;
	const struct firmware *fw;
	unsigned int i;
	u32 off;
	u16 swver;
	int ret;

	for (i = 0; i < ARRAY_SIZE(data->ram_patches); i++) {
		const char *name = data->ram_patches[i];

		if (!name)
			continue;

		ret = request_firmware(&fw, name, cs->dev);
		if (ret) {
			dev_err(cs->dev, "failed to load %s (%d)\n", name, ret);
			return ret;
		}

		if (fw->size <= RAM_HDR_LEN) {
			ret = -EINVAL;
			goto bad;
		}

		swver = get_unaligned_be16(&fw->data[RAM_HDR_SWVER]);
		if ((swver & 0xff) != (cs->fw_id & 0xff))
			dev_warn(cs->dev, "%s is for ROM %#x, this is %#x\n",
				 name, swver & 0xff, cs->fw_id & 0xff);

		/*
		 * The address word holds the MCU address of the code
		 * (0xf0000000 and up, the EMI) above its low byte.
		 */
		off = get_unaligned_le32(&fw->data[RAM_HDR_ADDR]) & 0x00ffff00;
		ret = mtk_connsys_emi_write(cs, off, fw->data + RAM_HDR_LEN,
					    fw->size - RAM_HDR_LEN);
		if (ret) {
			dev_err(cs->dev, "%s does not fit the EMI at %#x\n",
				name, off);
			goto bad;
		}

		dev_dbg(cs->dev, "%s: %.16s, EMI %#x, %zu bytes\n", name,
			fw->data, off, fw->size - RAM_HDR_LEN);
		release_firmware(fw);
	}

	return 0;

bad:
	if (ret == -EINVAL)
		dev_err(cs->dev, "%s is invalid\n", data->ram_patches[i]);
	release_firmware(fw);
	return ret;
}

static int wmt_download_mcu_patch(struct mtk_connsys *cs)
{
	static const u8 pda_evt[] = { 0x02, WMT_OP_PATCH, 0x01, 0x00, 0x00 };
	u8 cmd[21] = { 0x01, WMT_OP_PATCH, 0x11, 0x00, 0x00 };
	u8 pda_hdr[PDA_HDR_LEN] = { };
	const struct firmware *fw;
	const u8 *body;
	size_t len, chunk;
	u32 addr;
	u16 swver;
	int ret;

	ret = request_firmware(&fw, cs->data->patch_mcu, cs->dev);
	if (ret) {
		dev_err(cs->dev, "failed to load %s (%d)\n",
			cs->data->patch_mcu, ret);
		return ret;
	}

	if (fw->size <= MCU_HDR_LEN + MCU_PATCH_CSUM_LEN) {
		ret = -EINVAL;
		goto out;
	}

	swver = get_unaligned_be16(&fw->data[MCU_HDR_SWVER]);
	if ((swver & 0xff) != (cs->fw_id & 0xff))
		dev_warn(cs->dev, "%s is for ROM %#x, this is %#x\n",
			 cs->data->patch_mcu, swver & 0xff, cs->fw_id & 0xff);

	/*
	 * The low byte of the address word holds the number of patches and
	 * the index of this one; a 2-byte checksum precedes the image.
	 */
	addr = get_unaligned_le32(&fw->data[MCU_HDR_ADDR]) & 0xffffff00;
	body = fw->data + MCU_HDR_LEN + MCU_PATCH_CSUM_LEN;
	len = fw->size - MCU_HDR_LEN - MCU_PATCH_CSUM_LEN;

	dev_info(cs->dev, "MCU patch %.16s, %zu bytes at %#x\n", fw->data,
		 len, addr);

	put_unaligned_le32(addr, &cmd[5]);
	put_unaligned_le32(len, &cmd[9]);
	/* no scrambling key; then the PDA configuration */
	cmd[17] = 0x2f;
	cmd[18] = 0x02;
	cmd[19] = 0x02;
	ret = WMT_EXPECT(cs, "PDA download", cmd, pda_evt);
	if (ret)
		goto out;

	put_unaligned_le32(len + PDA_HDR_LEN, pda_hdr);
	ret = connsys_btif_write_wait(cs, pda_hdr, sizeof(pda_hdr));
	while (!ret && len) {
		chunk = min_t(size_t, len, PDA_FRAG_LEN);
		ret = connsys_btif_write_wait(cs, body, chunk);
		body += chunk;
		len -= chunk;
	}
	if (!ret)
		ret = connsys_btif_drain(cs, 2000);
	if (ret)
		dev_err(cs->dev, "MCU patch download failed (%d)\n", ret);
out:
	if (ret == -EINVAL)
		dev_err(cs->dev, "%s is invalid\n", cs->data->patch_mcu);
	release_firmware(fw);
	return ret;
}

static int wmt_full_mode(struct mtk_connsys *cs)
{
	static const u8 query[] = { 0x01, WMT_OP_STP, 0x01, 0x00, 0x04 };
	static const u8 query_mand[] = { 0x02, WMT_OP_STP, 0x06, 0x00, 0x00,
					 0x04, 0x11, 0x00, 0x00, 0x00 };
	/* full mode, BTIF, with the default timeouts */
	static const u8 set[] = { 0x01, WMT_OP_STP, 0x05, 0x00, 0x03,
				  0xdb, 0x0e, 0x68, 0x01 };
	static const u8 set_evt[] = { 0x02, WMT_OP_STP, 0x02, 0x00, 0x00,
				      0x03 };
	static const u8 query_full[] = { 0x02, WMT_OP_STP, 0x06, 0x00, 0x00,
					 0x04, 0xdb, 0x0e, 0x68, 0x01 };
	int ret;

	ret = WMT_EXPECT(cs, "STP query", query, query_mand);
	if (ret)
		return ret;
	ret = WMT_EXPECT(cs, "STP full mode", set, set_evt);
	if (ret)
		return ret;

	connsys_stp_set_mode(cs, STP_MODE_FULL);
	usleep_range(10000, 11000);

	return WMT_EXPECT(cs, "STP query", query, query_full);
}

/*
 * Calibrate (unless the firmware just did, on a failed restore) and keep
 * the results, to restore them after a reset.
 */
static int wmt_calibrate(struct mtk_connsys *cs, bool start_cal)
{
	static const u8 start[] = { 0x01, WMT_OP_CAL, 0x01, 0x00, CAL_START };
	static const u8 get[] = { 0x01, WMT_OP_CAL, 0x01, 0x00, CAL_GET };
	u8 *evt, res[8];
	size_t evt_len, bt_len;
	u32 wifi_off, wifi_len;
	int ret;

	if (!start_cal)
		goto backup;

	ret = connsys_wmt_cmd(cs, start, sizeof(start), res, sizeof(res),
			      &evt_len, WMT_CAL_TIMEOUT_MS);
	if (ret)
		return ret;
	/*
	 * The event may carry the results after its status; like the
	 * reference driver, only check that it is the calibration's.
	 */
	if (evt_len < 6 || res[0] != 0x02 || res[1] != WMT_OP_CAL ||
	    res[5] != CAL_START) {
		dev_err(cs->dev, "WMT: calibration failed: %*ph\n",
			(int)evt_len, res);
		return -EIO;
	}

backup:
	kfree(cs->bt_cal);
	cs->bt_cal = NULL;
	kfree(cs->wifi_cal);
	cs->wifi_cal = NULL;

	evt = kmalloc(sizeof(cs->wmt.evt), GFP_KERNEL);
	if (!evt)
		return 0;

	ret = connsys_wmt_cmd(cs, get, sizeof(get), evt, sizeof(cs->wmt.evt),
			      &evt_len, WMT_TIMEOUT_MS);
	/* 02 14 len 00 03, BT size, BT data, 8, Wi-Fi offset, Wi-Fi size */
	if (ret || evt_len < 8 || evt[1] != WMT_OP_CAL || evt[4] ||
	    evt[5] != CAL_GET)
		goto nobackup;

	bt_len = get_unaligned_le16(&evt[6]);
	if (evt_len < 18 + bt_len)
		goto nobackup;
	wifi_off = get_unaligned_le32(&evt[10 + bt_len]);
	wifi_len = get_unaligned_le32(&evt[14 + bt_len]);
	if (!wifi_len || wifi_off + wifi_len > cs->emi_size)
		goto nobackup;

	cs->bt_cal = kmemdup(&evt[8], bt_len, GFP_KERNEL);
	cs->wifi_cal = kmalloc(wifi_len, GFP_KERNEL);
	if (!cs->bt_cal || !cs->wifi_cal)
		goto nobackup;
	mtk_connsys_emi_read(cs, wifi_off, cs->wifi_cal, wifi_len);
	cs->bt_cal_len = bt_len;
	cs->wifi_cal_off = wifi_off;
	cs->wifi_cal_len = wifi_len;
	kfree(evt);

	dev_dbg(cs->dev, "calibration saved: BT %zu bytes, Wi-Fi %u at %#x\n",
		bt_len, wifi_len, wifi_off);
	return 0;

nobackup:
	dev_warn(cs->dev, "could not save the calibration\n");
	kfree(cs->bt_cal);
	cs->bt_cal = NULL;
	kfree(cs->wifi_cal);
	cs->wifi_cal = NULL;
	kfree(evt);
	return 0;
}

/*
 * Restore the calibration of the previous run. The Wi-Fi part went back
 * into EMI before the MCU started. Returns 0 if restored, 1 if the
 * firmware calibrated anyway, negative to calibrate from scratch.
 */
static int wmt_restore_calibration(struct mtk_connsys *cs)
{
	static const u8 ok_evt[] = { 0x02, WMT_OP_CAL, 0x02, 0x00, 0x00,
				     CAL_RESTORE };
	static const u8 recal_evt[] = { 0x02, WMT_OP_CAL, 0x02, 0x00, 0x01,
					CAL_RESTORE };
	size_t len = 7 + cs->bt_cal_len;
	u8 evt[8], *cmd;
	size_t evt_len;
	int ret;

	if (!cs->bt_cal || !cs->wifi_cal)
		return -ENOENT;

	cmd = kmalloc(len, GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;
	cmd[0] = 0x01;
	cmd[1] = WMT_OP_CAL;
	put_unaligned_le16(cs->bt_cal_len + 3, &cmd[2]);
	cmd[4] = CAL_RESTORE;
	put_unaligned_le16(cs->bt_cal_len, &cmd[5]);
	memcpy(&cmd[7], cs->bt_cal, cs->bt_cal_len);

	ret = connsys_wmt_cmd(cs, cmd, len, evt, sizeof(evt), &evt_len,
			      WMT_CAL_TIMEOUT_MS);
	kfree(cmd);
	if (ret)
		return ret;

	if (evt_len == sizeof(ok_evt) && !memcmp(evt, ok_evt, evt_len))
		return 0;
	if (evt_len == sizeof(recal_evt) && !memcmp(evt, recal_evt, evt_len))
		return 1;

	return -EIO;
}

int connsys_wmt_func_ctrl(struct mtk_connsys *cs, u8 func, bool on)
{
	u8 cmd[] = { 0x01, WMT_OP_FUNC_CTRL, 0x02, 0x00, func, on };
	static const u8 evt[] = { 0x02, WMT_OP_FUNC_CTRL, 0x01, 0x00, 0x00 };

	return WMT_EXPECT(cs, on ? "function on" : "function off", cmd, evt);
}

/*
 * Bring the firmware up. On entry the MCU runs its ROM and STP is in
 * mandatory mode; on success STP is in full mode with power save on.
 */
int connsys_wmt_init(struct mtk_connsys *cs, bool restore)
{
	static const u8 reset[] = { 0x01, WMT_OP_RESET, 0x01, 0x00, 0x04 };
	static const u8 reset_evt[] = { 0x02, WMT_OP_RESET, 0x01, 0x00, 0x00 };
	static const u8 adie[] = { 0x01, WMT_OP_TEST, 0x01, 0x00, 0x12 };
	static const u8 status_ok[] = { 0x02, WMT_OP_TEST, 0x01, 0x00, 0x00 };
	static const u8 lte_coex[] = { 0x01, WMT_OP_COEX, 0x02, 0x00, 0x15,
				       0x01 };
	static const u8 coex_ok[] = { 0x02, WMT_OP_COEX, 0x01, 0x00, 0x00 };
	static const u8 strap[] = { 0x01, WMT_OP_STRAP, 0x02, 0x00, 0x02,
				    0x02 };
	static const u8 strap_evt[] = { 0x02, WMT_OP_STRAP, 0x02, 0x00, 0x00,
					0x02 };
	u8 chipid[] = { 0x01, WMT_OP_TEST, 0x05, 0x00, 0x11, 0, 0, 0, 0 };
	u8 tssi[] = { 0x01, WMT_OP_TEST, 0x04, 0x00, 0x10, 0, 0, 0 };
	u8 coex_adj[] = { 0x01, WMT_OP_COEX, 0x04, 0x00, 0x00, 0, 0, 0 };
	u32 hw_code, hw_ver, fw_ver;
	u8 evt[16];
	size_t evt_len;
	int ret, i;

	ret = wmt_reg_read(cs, 0x80000008, &hw_code);
	if (!ret)
		ret = wmt_reg_read(cs, 0x80000000, &hw_ver);
	if (!ret)
		ret = wmt_reg_read(cs, 0x80000004, &fw_ver);
	if (ret) {
		dev_err(cs->dev, "the MCU does not answer (%d)\n", ret);
		return ret;
	}
	dev_info(cs->dev, "chip %#x, HW %#x, ROM %#x\n", hw_code, hw_ver,
		 fw_ver);

	ret = wmt_download_mcu_patch(cs);
	if (ret)
		return ret;

	ret = WMT_EXPECT(cs, "reset", reset, reset_evt);
	if (ret)
		return ret;

	ret = wmt_full_mode(cs);
	if (ret)
		return ret;

	put_unaligned_le16(cs->data->chip_id, &chipid[5]);
	ret = WMT_EXPECT(cs, "set chip ID", chipid, status_ok);
	if (ret)
		return ret;

	ret = connsys_wmt_cmd(cs, adie, sizeof(adie), evt, sizeof(evt),
			      &evt_len, WMT_TIMEOUT_MS);
	if (ret || evt_len < 9 || evt[1] != WMT_OP_TEST || evt[4]) {
		dev_err(cs->dev, "no A-die found\n");
		return ret ?: -ENODEV;
	}
	cs->adie_id = get_unaligned_le32(&evt[5]);

	/* coexistence with an LTE modem */
	usleep_range(5000, 6000);
	ret = WMT_EXPECT(cs, "LTE coexistence", lte_coex, coex_ok);
	if (ret)
		return ret;

	/* Bluetooth transmit power control from the Wi-Fi TSSI */
	if (cs->bt_tssi_mode) {
		tssi[5] = cs->bt_tssi_mode;
		put_unaligned_le16(cs->bt_tssi_target, &tssi[6]);
		ret = WMT_EXPECT(cs, "BT TSSI", tssi, status_ok);
		if (ret)
			return ret;
	}

	/*
	 * A power-on calibrates the RF; after a reset, the results of the
	 * previous run are restored instead, which the firmware may refuse
	 * and calibrate anyway (1): its results are then to be kept.
	 */
	ret = -ENOENT;
	if (restore) {
		ret = wmt_restore_calibration(cs);
		if (ret < 0)
			dev_warn(cs->dev, "calibration not restored (%d)\n",
				 ret);
	}
	if (ret)
		ret = wmt_calibrate(cs, ret < 0);
	if (ret)
		return ret;

	/* the efuse supply is needed for the calibration only */
	if (cs->co_clock && cs->vcn28_on) {
		regulator_disable(cs->vcn28);
		cs->vcn28_on = false;
	}

	/* BT control, BT/Wi-Fi time ratio and BLE scan ratio: defaults */
	for (i = 0; i < 3; i++) {
		coex_adj[4] = 0x1e + i;
		ret = WMT_EXPECT(cs, "coexistence", coex_adj, coex_ok);
		if (ret)
			return ret;
	}

	return WMT_EXPECT(cs, "strap", strap, strap_evt);
}
