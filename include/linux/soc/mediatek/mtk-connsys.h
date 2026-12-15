/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek CONNSYS core: interface for the drivers of its functions.
 *
 * CONNSYS is the connectivity subsystem of MediaTek SoCs such as the
 * MT6765: an MCU with Bluetooth and Wi-Fi blocks, reached through the BTIF
 * byte stream and a memory window. The core powers it, loads its
 * firmware, runs the WMT management protocol over STP and hands the
 * function drivers what they need: a power reference, the firmware memory
 * (EMI) and, for Bluetooth, the HCI channel.
 */

#ifndef __SOC_MEDIATEK_MTK_CONNSYS_H
#define __SOC_MEDIATEK_MTK_CONNSYS_H

#include <linux/err.h>
#include <linux/types.h>

struct device;
struct mtk_connsys;
struct notifier_block;
struct sk_buff;

enum mtk_connsys_func {
	MTK_CONNSYS_FUNC_BT,
	MTK_CONNSYS_FUNC_WIFI,
	MTK_CONNSYS_FUNC_MAX,
};

/*
 * Events of the notifier chain (mtk_connsys_register_notifier()):
 *
 * MTK_CONNSYS_EVENT_RESET_START - the subsystem failed (firmware assert,
 *	watchdog, protocol failure or mtk_connsys_trigger_reset()) and is
 *	powered off once the callbacks return. Stop the function's DMA and
 *	every access to its registers before returning: cutting the power
 *	under a running bus master can hang the bus of the whole SoC.
 * MTK_CONNSYS_EVENT_RESET_DONE - the subsystem is up again with its
 *	firmware loaded and every function that held a power reference
 *	before is powered and enabled again. Restart the function (load its
 *	own firmware, reinitialise the controller).
 * MTK_CONNSYS_EVENT_RESET_FAILED - the subsystem could not be brought up
 *	again and stays off. Power references are kept; the next
 *	mtk_connsys_power_on() of any function tries the bring-up again.
 *
 * Power and awake references survive a reset. From RESET_START until
 * RESET_DONE or RESET_FAILED, mtk_connsys_power_on(), mtk_connsys_power_off(),
 * mtk_connsys_awake_get() and mtk_connsys_awake_put() wait for the reset to
 * end, so the notifier callbacks must not call them. A reset runs with the
 * tasks thawed: a failure during a system suspend aborts it, and the reset
 * follows the resume.
 */
enum mtk_connsys_event {
	MTK_CONNSYS_EVENT_RESET_START,
	MTK_CONNSYS_EVENT_RESET_DONE,
	MTK_CONNSYS_EVENT_RESET_FAILED,
};

#if IS_ENABLED(CONFIG_MTK_CONNSYS)

struct mtk_connsys *devm_mtk_connsys_get(struct device *dev);

int mtk_connsys_power_on(struct mtk_connsys *cs, enum mtk_connsys_func func);
void mtk_connsys_power_off(struct mtk_connsys *cs, enum mtk_connsys_func func);

void mtk_connsys_awake_get(struct mtk_connsys *cs);
void mtk_connsys_awake_put(struct mtk_connsys *cs);

size_t mtk_connsys_emi_size(struct mtk_connsys *cs);
int mtk_connsys_emi_write(struct mtk_connsys *cs, u32 offset,
			  const void *buf, size_t len);
int mtk_connsys_emi_read(struct mtk_connsys *cs, u32 offset,
			 void *buf, size_t len);

int mtk_connsys_register_notifier(struct mtk_connsys *cs,
				  struct notifier_block *nb);
void mtk_connsys_unregister_notifier(struct mtk_connsys *cs,
				     struct notifier_block *nb);
void mtk_connsys_trigger_reset(struct mtk_connsys *cs, const char *reason);

/*
 * Bluetooth channel, for the Bluetooth driver bound to the "bt" auxiliary
 * device of the core (its platform_data is the struct mtk_connsys).
 * Packets are H:4 framed: a packet type byte, then the HCI packet. The
 * receive callback runs in process context and may be handed partial or
 * several packets.
 */
typedef void (*mtk_connsys_bt_rx_t)(void *priv, const u8 *data, size_t len);

int mtk_connsys_bt_attach(struct mtk_connsys *cs, mtk_connsys_bt_rx_t rx,
			  void *priv);
void mtk_connsys_bt_detach(struct mtk_connsys *cs);
int mtk_connsys_bt_send(struct mtk_connsys *cs, struct sk_buff *skb);

#else

static inline struct mtk_connsys *devm_mtk_connsys_get(struct device *dev)
{
	return ERR_PTR(-ENODEV);
}

#endif

#endif /* __SOC_MEDIATEK_MTK_CONNSYS_H */
