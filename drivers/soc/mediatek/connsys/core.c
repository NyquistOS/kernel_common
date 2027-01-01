// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek CONNSYS core
 *
 * Powers the connectivity subsystem, loads its firmware, brings the MCU
 * up over WMT and shares it between the Bluetooth and Wi-Fi drivers.
 * Bluetooth binds to the "bt" auxiliary device of this driver; Wi-Fi
 * looks it up through its "mediatek,connsys" phandle.
 */

#include <linux/auxiliary_bus.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/suspend.h>

#include "connsys.h"

/* MCU configuration */
#define MCU_HW_ID			0x000
#define MCU_FW_ID			0x004
#define MCU_ROM_DELSEL			0x114
#define  MCU_ROM_DELSEL_MASK		GENMASK(15, 0)
#define  MCU_ROM_DELSEL_VAL		0x17
#define MCU_EMI_CTRL			0x150
#define  MCU_EMI_CTRL_EN		(BIT(0) | BIT(15) | BIT(21))
#define MCU_BOOT_STATUS			0x600
#define  MCU_BOOT_STATUS_READY		0x1d1e

/* TOP_MISC_OFF */
#define TOP_MISC_IP_VER			0x010

/* TOP_MISC_ON */
#define TOP_MISC_CLK_CTRL		0x204
#define  TOP_MISC_CLK_TCXO		BIT(0)

/* INFRACFG: the CONNSYS view of the AP memory, in 16 MiB pages */
#define INFRA_CONN_EMI_MAP		0x380
#define  INFRA_CONN_EMI_MAP_MASK	GENMASK(11, 0)
#define INFRA_CONN_PERI_MAP		0x388
#define  INFRA_CONN_PERI_MAP_MASK	GENMASK(27, 16)
#define PERICFG_BASE			0x10003000

/* EMI layout */
#define EMI_COREDUMP			0x68000
#define EMI_COREDUMP_HDR_LEN		0x400
#define EMI_PAGED_DUMP			(EMI_COREDUMP + 0x8400)
#define EMI_PAGED_DUMP_LEN		0x8000

/* WMT function IDs */
#define WMT_FUNC_BT			0

#define RESET_RETRIES			3
#define ASSERT_COLLECT_MS		200

static const char * const func_names[] = {
	[MTK_CONNSYS_FUNC_BT] = "Bluetooth",
	[MTK_CONNSYS_FUNC_WIFI] = "Wi-Fi",
};

static void connsys_emi_set(struct mtk_connsys *cs, u32 off, size_t len)
{
	memset(cs->emi + off, 0, len);
}

static void connsys_remap_emi(struct mtk_connsys *cs)
{
	regmap_update_bits(cs->infracfg, INFRA_CONN_EMI_MAP,
			   INFRA_CONN_EMI_MAP_MASK,
			   FIELD_PREP(INFRA_CONN_EMI_MAP_MASK,
				      cs->emi_phys >> 24));
	regmap_update_bits(cs->infracfg, INFRA_CONN_PERI_MAP,
			   INFRA_CONN_PERI_MAP_MASK,
			   FIELD_PREP(INFRA_CONN_PERI_MAP_MASK,
				      PERICFG_BASE >> 24));
}

static void connsys_hw_off(struct mtk_connsys *cs)
{
	pm_runtime_put_sync(cs->dev);
	reset_control_assert(cs->mcu_rst);
	if (cs->vcn28_on) {
		regulator_disable(cs->vcn28);
		cs->vcn28_on = false;
	}
	pinctrl_select_state(cs->pinctrl, cs->pins_off);
	regulator_disable(cs->vcn33_bt);
	regulator_disable(cs->vcn18);
}

/*
 * Power the subsystem and start its MCU with the RAM code in EMI. On
 * success the MCU runs its ROM and waits for WMT commands.
 */
static int connsys_hw_on(struct mtk_connsys *cs, bool restore)
{
	struct device *dev = cs->dev;
	bool pending;
	u32 val;
	int ret;

	connsys_emi_set(cs, EMI_COREDUMP, EMI_COREDUMP_HDR_LEN);
	connsys_emi_set(cs, EMI_PAGED_DUMP, EMI_PAGED_DUMP_LEN);

	ret = regulator_enable(cs->vcn18);
	if (ret)
		return ret;
	ret = regulator_enable(cs->vcn33_bt);
	if (ret)
		goto err_vcn18;

	ret = pinctrl_select_state(cs->pinctrl, cs->pins_on);
	if (ret)
		goto err_vcn33;
	usleep_range(150, 200);

	/* the efuse supply, for the calibration */
	ret = regulator_enable(cs->vcn28);
	if (ret)
		goto err_pins;
	cs->vcn28_on = true;

	ret = reset_control_assert(cs->mcu_rst);
	if (ret)
		goto err_vcn28;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		goto err_vcn28;
	usleep_range(10, 20);

	ret = readl_poll_timeout(cs->top_misc_off + TOP_MISC_IP_VER, val,
				 val == cs->data->ip_ver, 1000, 200000);
	if (ret) {
		dev_err(dev, "subsystem not powered (IP version %#x)\n", val);
		goto err_pd;
	}

	cs->hw_id = readl(cs->mcu + MCU_HW_ID);
	cs->fw_id = readl(cs->mcu + MCU_FW_ID);

	connsys_remap_emi(cs);
	ret = connsys_load_ram_patches(cs);
	if (ret)
		goto err_pd;
	if (restore && cs->wifi_cal)
		mtk_connsys_emi_write(cs, cs->wifi_cal_off, cs->wifi_cal,
				      cs->wifi_cal_len);

	val = readl(cs->mcu + MCU_ROM_DELSEL);
	val = (val & ~MCU_ROM_DELSEL_MASK) | MCU_ROM_DELSEL_VAL;
	writel(val, cs->mcu + MCU_ROM_DELSEL);

	/* with a shared crystal, the subsystem takes the TCXO clock */
	if (cs->co_clock) {
		val = readl(cs->top_misc_on + TOP_MISC_CLK_CTRL);
		writel(val & ~TOP_MISC_CLK_TCXO,
		       cs->top_misc_on + TOP_MISC_CLK_CTRL);
	}

	val = readl(cs->mcu + MCU_EMI_CTRL);
	writel(val | MCU_EMI_CTRL_EN, cs->mcu + MCU_EMI_CTRL);

	/*
	 * The distributor can restore a pending watchdog interrupt from a
	 * sleep before the active-low input was configured. The MCU is
	 * still in reset and the IRQ masked here. Clear the old event now
	 * so a real watchdog assertion during firmware boot is preserved.
	 */
	ret = irq_get_irqchip_state(cs->wdt_irq, IRQCHIP_STATE_PENDING, &pending);
	if (ret)
		goto err_pd;
	if (pending) {
		ret = irq_set_irqchip_state(cs->wdt_irq, IRQCHIP_STATE_PENDING, false);
		if (ret)
			goto err_pd;
		dev_info_once(dev, "cleared pending watchdog IRQ with MCU in reset\n");
	}

	/* make the RAM code visible to the MCU before it starts */
	wmb();
	ret = reset_control_deassert(cs->mcu_rst);
	if (ret)
		goto err_pd;

	ret = readl_poll_timeout(cs->mcu + MCU_BOOT_STATUS, val,
				 val == MCU_BOOT_STATUS_READY, 1000, 100000);
	if (ret) {
		dev_err(dev, "MCU did not start (%#x)\n", val);
		goto err_pd;
	}
	msleep(20);

	return 0;

err_pd:
	pm_runtime_put_sync(dev);
	reset_control_assert(cs->mcu_rst);
err_vcn28:
	regulator_disable(cs->vcn28);
	cs->vcn28_on = false;
err_pins:
	pinctrl_select_state(cs->pinctrl, cs->pins_off);
err_vcn33:
	regulator_disable(cs->vcn33_bt);
err_vcn18:
	regulator_disable(cs->vcn18);
	return ret;
}

static void connsys_down(struct mtk_connsys *cs)
{
	if (test_and_clear_bit(0, &cs->wdt_enabled))
		disable_irq(cs->wdt_irq);
	connsys_psm_stop(cs);
	connsys_stp_set_mode(cs, STP_MODE_OFF);
	connsys_btif_stop(cs);
	connsys_hw_off(cs);
	cs->powered = false;
}

/* Bring the subsystem up with its firmware. Called with cs->lock held. */
static int connsys_up(struct mtk_connsys *cs, bool restore)
{
	int ret;

	cs->initializing = true;

	ret = connsys_hw_on(cs, restore);
	if (ret)
		goto err_init;

	ret = connsys_btif_start(cs);
	if (ret)
		goto err_hw;
	connsys_stp_set_mode(cs, STP_MODE_MAND);

	ret = connsys_wmt_init(cs, restore);
	if (ret)
		goto err_stp;

	if (!cs->awake)
		connsys_psm_enable(cs);

	cs->initializing = false;
	cs->powered = true;
	cs->assert_len = 0;
	if (!test_and_set_bit(0, &cs->wdt_enabled))
		enable_irq(cs->wdt_irq);
	dev_info(cs->dev, "up: HW %#x, ROM %#x, A-die %#x\n", cs->hw_id,
		 cs->fw_id, cs->adie_id);

	return 0;

err_stp:
	connsys_psm_stop(cs);
	connsys_stp_set_mode(cs, STP_MODE_OFF);
	connsys_btif_stop(cs);
err_hw:
	connsys_hw_off(cs);
err_init:
	cs->initializing = false;
	return ret;
}

/* Enable or disable a function in the firmware. Lock held, powered. */
static int connsys_func_enable(struct mtk_connsys *cs,
			       enum mtk_connsys_func func, bool on)
{
	/* Wi-Fi needs no WMT command: its driver talks to the firmware */
	if (func != MTK_CONNSYS_FUNC_BT)
		return 0;

	return connsys_wmt_func_ctrl(cs, WMT_FUNC_BT, on);
}

/* Take cs->lock once no reset is in progress. */
static void connsys_lock(struct mtk_connsys *cs)
{
	for (;;) {
		mutex_lock(&cs->lock);
		if (!cs->resetting)
			return;
		mutex_unlock(&cs->lock);
		wait_event(cs->reset_wq, !READ_ONCE(cs->resetting));
	}
}

/*
 * A reset that was asked for is still to come. In a system sleep transition,
 * it only comes after the end: nobody can wait for it.
 */
static bool connsys_reset_due(struct mtk_connsys *cs)
{
	return atomic_read(&cs->reset_pending) &&
	       !READ_ONCE(cs->sleep_transition);
}

/* Take cs->lock once no reset is in progress or about to begin. */
static void connsys_lock_settled(struct mtk_connsys *cs)
{
	for (;;) {
		connsys_lock(cs);
		if (!connsys_reset_due(cs))
			return;
		mutex_unlock(&cs->lock);
		wait_event(cs->reset_wq, !connsys_reset_due(cs));
	}
}

static bool connsys_has_refs(struct mtk_connsys *cs)
{
	int i;

	for (i = 0; i < MTK_CONNSYS_FUNC_MAX; i++)
		if (cs->refs[i])
			return true;

	return false;
}

/*
 * The power-on sequence has to find the CONN domain off, and the domain
 * goes off only with the analog supplies at power-off. During a system
 * sleep transition, from the prepare phase of the devices to their complete
 * phase, it cannot: the PM core holds a runtime PM reference, and genpd
 * keeps a prepared domain on. A power-off then would leave the domain on,
 * without supplies, for a power-on in the resume phase. So the subsystem
 * stays up over a transition, its firmware asleep, and goes down at its
 * end if no function is left. Called with cs->lock held, powered.
 */
static void connsys_idle(struct mtk_connsys *cs)
{
	if (!cs->sleep_transition)
		connsys_down(cs);
}

static int connsys_pm_notify(struct notifier_block *nb, unsigned long action,
			     void *data)
{
	struct mtk_connsys *cs = container_of(nb, struct mtk_connsys, pm_nb);

	switch (action) {
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
	case PM_SUSPEND_PREPARE:
		mutex_lock(&cs->lock);
		cs->sleep_transition = true;
		mutex_unlock(&cs->lock);
		wake_up_all(&cs->reset_wq);
		break;
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
	case PM_POST_SUSPEND:
		connsys_lock(cs);
		cs->sleep_transition = false;
		if (cs->powered && !connsys_has_refs(cs))
			connsys_down(cs);
		mutex_unlock(&cs->lock);
		break;
	}

	return NOTIFY_DONE;
}

/**
 * mtk_connsys_power_on() - take a power reference for a function
 * @cs: the core
 * @func: the function
 *
 * Powers the subsystem and loads its firmware if needed, then enables the
 * function. May sleep; the first call takes about a second, and a call
 * during a subsystem reset, or after one was triggered, waits for its end.
 * Every successful call has to be balanced by mtk_connsys_power_off().
 *
 * Return: 0 on success, a negative error code otherwise.
 */
int mtk_connsys_power_on(struct mtk_connsys *cs, enum mtk_connsys_func func)
{
	int ret = 0;

	if (func >= MTK_CONNSYS_FUNC_MAX)
		return -EINVAL;

	connsys_lock_settled(cs);

	if (!cs->powered) {
		int f;

		ret = connsys_up(cs, false);
		if (ret)
			goto out;
		/* functions still referenced after a failed reset */
		for (f = 0; f < MTK_CONNSYS_FUNC_MAX; f++)
			if (cs->refs[f])
				connsys_func_enable(cs, f, true);
	}

	if (!cs->refs[func]) {
		ret = connsys_func_enable(cs, func, true);
		if (ret) {
			dev_err(cs->dev, "failed to enable %s (%d)\n",
				func_names[func], ret);
			if (!connsys_has_refs(cs))
				connsys_idle(cs);
			goto out;
		}
	}
	cs->refs[func]++;
out:
	mutex_unlock(&cs->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_connsys_power_on);

/**
 * mtk_connsys_power_off() - drop a power reference of a function
 * @cs: the core
 * @func: the function
 *
 * Disables the function with its last reference, and powers the
 * subsystem off when no function is left. A function driver may call it
 * from its system suspend callback: during a system sleep transition, the
 * subsystem stays up with its firmware asleep, and goes off when the
 * transition is over. May sleep.
 */
void mtk_connsys_power_off(struct mtk_connsys *cs, enum mtk_connsys_func func)
{
	if (func >= MTK_CONNSYS_FUNC_MAX)
		return;

	connsys_lock(cs);

	if (WARN_ON(!cs->refs[func]))
		goto out;

	if (--cs->refs[func])
		goto out;

	if (!cs->powered)
		goto out;
	if (connsys_has_refs(cs) || cs->sleep_transition)
		connsys_func_enable(cs, func, false);
	if (!connsys_has_refs(cs))
		connsys_idle(cs);
out:
	mutex_unlock(&cs->lock);
}
EXPORT_SYMBOL_GPL(mtk_connsys_power_off);

/**
 * mtk_connsys_awake_get() - keep the firmware out of power save
 * @cs: the core
 *
 * The firmware answers the power-save handshake only when it is idle. A
 * function driver keeps it awake around what occupies it for long, such
 * as downloading the function's firmware or shutting the function down,
 * with a reference taken here and dropped with mtk_connsys_awake_put().
 * The references outlast a reset of the subsystem, and a system suspend
 * fails with -EBUSY while one is held. Taking one does not count as a
 * wakeup event, so a function driver may do it from its suspend callback.
 * May sleep.
 */
void mtk_connsys_awake_get(struct mtk_connsys *cs)
{
	connsys_lock(cs);
	if (!cs->awake++ && cs->powered)
		connsys_psm_disable(cs);
	mutex_unlock(&cs->lock);
}
EXPORT_SYMBOL_GPL(mtk_connsys_awake_get);

/**
 * mtk_connsys_awake_put() - drop a reference of mtk_connsys_awake_get()
 * @cs: the core
 *
 * May sleep.
 */
void mtk_connsys_awake_put(struct mtk_connsys *cs)
{
	connsys_lock(cs);
	if (!WARN_ON(!cs->awake) && !--cs->awake && cs->powered)
		connsys_psm_enable(cs);
	mutex_unlock(&cs->lock);
}
EXPORT_SYMBOL_GPL(mtk_connsys_awake_put);

/**
 * mtk_connsys_emi_size() - size of the CONNSYS memory
 * @cs: the core
 *
 * Return: the size in bytes. Offsets in the CONNSYS memory are the MCU
 * addresses 0xf0000000 and up, less 0xf0000000.
 */
size_t mtk_connsys_emi_size(struct mtk_connsys *cs)
{
	return cs->emi_size;
}
EXPORT_SYMBOL_GPL(mtk_connsys_emi_size);

/**
 * mtk_connsys_emi_write() - write to the CONNSYS memory
 * @cs: the core
 * @offset: offset in the CONNSYS memory
 * @buf: data
 * @len: length of the data
 *
 * Return: 0 on success, -ERANGE if the range is outside the memory.
 */
int mtk_connsys_emi_write(struct mtk_connsys *cs, u32 offset,
			  const void *buf, size_t len)
{
	if (offset > cs->emi_size || len > cs->emi_size - offset)
		return -ERANGE;

	memcpy(cs->emi + offset, buf, len);
	/* the MCU reads it without snooping the CPU */
	wmb();

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_emi_write);

/**
 * mtk_connsys_emi_read() - read from the CONNSYS memory
 * @cs: the core
 * @offset: offset in the CONNSYS memory
 * @buf: buffer
 * @len: length to read
 *
 * Return: 0 on success, -ERANGE if the range is outside the memory.
 */
int mtk_connsys_emi_read(struct mtk_connsys *cs, u32 offset,
			 void *buf, size_t len)
{
	if (offset > cs->emi_size || len > cs->emi_size - offset)
		return -ERANGE;

	/* the MCU writes it without snooping the CPU */
	rmb();
	memcpy(buf, cs->emi + offset, len);

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_connsys_emi_read);

int mtk_connsys_register_notifier(struct mtk_connsys *cs,
				  struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&cs->notifier, nb);
}
EXPORT_SYMBOL_GPL(mtk_connsys_register_notifier);

void mtk_connsys_unregister_notifier(struct mtk_connsys *cs,
				     struct notifier_block *nb)
{
	blocking_notifier_chain_unregister(&cs->notifier, nb);
}
EXPORT_SYMBOL_GPL(mtk_connsys_unregister_notifier);

static void connsys_queue_reset(struct mtk_connsys *cs, const char *reason,
				unsigned int delay_ms)
{
	if (atomic_xchg(&cs->reset_pending, 1))
		return;

	/*
	 * A failure of the subsystem is a wakeup event: the system stays
	 * awake until the reset is over. The reset runs with the tasks
	 * thawed, as it loads firmware and restarts the functions.
	 */
	__pm_stay_awake(cs->reset_ws);
	strscpy(cs->reset_reason, reason, sizeof(cs->reset_reason));
	queue_delayed_work(system_freezable_wq, &cs->reset_work,
			   msecs_to_jiffies(delay_ms));
}

/*
 * The firmware or the link failed: restart the subsystem. Failures during
 * the bring-up are returned to its caller instead.
 */
void connsys_schedule_reset(struct mtk_connsys *cs, const char *reason)
{
	if (READ_ONCE(cs->initializing)) {
		dev_err(cs->dev, "%s during bring-up\n", reason);
		return;
	}

	connsys_queue_reset(cs, reason, 0);
}

/**
 * mtk_connsys_trigger_reset() - restart the whole subsystem
 * @cs: the core
 * @reason: why, for the log
 *
 * For a function driver whose firmware stopped answering. Returns at
 * once; the notifier chain reports the reset.
 */
void mtk_connsys_trigger_reset(struct mtk_connsys *cs, const char *reason)
{
	connsys_schedule_reset(cs, reason);
}
EXPORT_SYMBOL_GPL(mtk_connsys_trigger_reset);

static void connsys_reset_work(struct work_struct *work)
{
	struct mtk_connsys *cs = container_of(to_delayed_work(work),
					      struct mtk_connsys, reset_work);
	int ret = -EIO, i, f;

	mutex_lock(&cs->lock);
	/* kept up over a system sleep transition: nothing to restart */
	if (cs->powered && !connsys_has_refs(cs)) {
		dev_err(cs->dev, "%s: powering off\n", cs->reset_reason);
		connsys_down(cs);
	}
	if (!cs->powered) {
		atomic_set(&cs->reset_pending, 0);
		mutex_unlock(&cs->lock);
		wake_up_all(&cs->reset_wq);
		__pm_relax(cs->reset_ws);
		return;
	}
	dev_err(cs->dev, "subsystem reset: %s\n", cs->reset_reason);
	if (cs->assert_len)
		dev_err(cs->dev, "firmware assert: %.*s\n",
			(int)cs->assert_len, cs->assert_log);
	WRITE_ONCE(cs->resetting, true);
	mutex_unlock(&cs->lock);

	blocking_notifier_call_chain(&cs->notifier,
				     MTK_CONNSYS_EVENT_RESET_START, cs);

	mutex_lock(&cs->lock);
	connsys_down(cs);
	cs->assert_len = 0;
	atomic_set(&cs->reset_pending, 0);

	for (i = 0; i < RESET_RETRIES && ret; i++) {
		ret = connsys_up(cs, true);
		for (f = 0; !ret && f < MTK_CONNSYS_FUNC_MAX; f++) {
			if (cs->refs[f])
				ret = connsys_func_enable(cs, f, true);
		}
		if (ret && cs->powered)
			connsys_down(cs);
	}
	WRITE_ONCE(cs->resetting, false);
	mutex_unlock(&cs->lock);
	wake_up_all(&cs->reset_wq);

	if (ret)
		dev_err(cs->dev, "subsystem reset failed (%d)\n", ret);

	blocking_notifier_call_chain(&cs->notifier,
				     ret ? MTK_CONNSYS_EVENT_RESET_FAILED :
					   MTK_CONNSYS_EVENT_RESET_DONE, cs);
	__pm_relax(cs->reset_ws);
}

/* Firmware assert report: keep it for the log, then reset. */
static void connsys_fw_assert(struct mtk_connsys *cs, const u8 *data,
			      size_t len)
{
	size_t n;

	if (!cs->assert_log)
		return;

	n = min(len, PAGE_SIZE - 1 - cs->assert_len);
	memcpy(cs->assert_log + cs->assert_len, data, n);
	cs->assert_len += n;

	if (READ_ONCE(cs->initializing)) {
		dev_err(cs->dev, "firmware assert during bring-up: %.*s\n",
			(int)len, data);
		return;
	}

	/* the report comes in several packets: give it time to arrive */
	connsys_queue_reset(cs, "firmware assert", ASSERT_COLLECT_MS);
}

/* Received payload of a channel other than WMT. BTIF thread context. */
void connsys_deliver(struct mtk_connsys *cs, u8 type, const u8 *data,
		     size_t len)
{
	unsigned long flags;

	switch (type) {
	case STP_TYPE_BT:
		spin_lock_irqsave(&cs->bt_lock, flags);
		if (cs->bt_rx)
			cs->bt_rx(cs->bt_priv, data, len);
		spin_unlock_irqrestore(&cs->bt_lock, flags);
		break;
	case STP_TYPE_STP:
		connsys_fw_assert(cs, data, len);
		break;
	case STP_TYPE_INFO:
		dev_dbg(cs->dev, "firmware: %.*s\n", (int)len, data);
		break;
	default:
		dev_dbg_ratelimited(cs->dev, "dropped %zu bytes on channel %u\n",
				    len, type);
		break;
	}
}

/**
 * mtk_connsys_bt_attach() - connect the Bluetooth driver to the channel
 * @cs: the core
 * @rx: receive callback, called from the BTIF interrupt thread with a
 *	spinlock held; it must not sleep
 * @priv: its argument
 *
 * Return: 0, or -EBUSY if a driver is attached already.
 */
int mtk_connsys_bt_attach(struct mtk_connsys *cs, mtk_connsys_bt_rx_t rx,
			  void *priv)
{
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&cs->bt_lock, flags);
	if (cs->bt_rx) {
		ret = -EBUSY;
	} else {
		cs->bt_priv = priv;
		cs->bt_rx = rx;
	}
	spin_unlock_irqrestore(&cs->bt_lock, flags);

	return ret;
}
EXPORT_SYMBOL_GPL(mtk_connsys_bt_attach);

void mtk_connsys_bt_detach(struct mtk_connsys *cs)
{
	unsigned long flags;

	spin_lock_irqsave(&cs->bt_lock, flags);
	cs->bt_rx = NULL;
	cs->bt_priv = NULL;
	spin_unlock_irqrestore(&cs->bt_lock, flags);
}
EXPORT_SYMBOL_GPL(mtk_connsys_bt_detach);

/**
 * mtk_connsys_bt_send() - send an H:4 packet to the Bluetooth controller
 * @cs: the core
 * @skb: the packet, with the packet type byte first; consumed
 *
 * Return: 0 if queued, a negative error code otherwise.
 */
int mtk_connsys_bt_send(struct mtk_connsys *cs, struct sk_buff *skb)
{
	struct sk_buff *nskb;

	if (skb_headroom(skb) < 4 || skb_tailroom(skb) < 2 ||
	    skb_cloned(skb)) {
		nskb = skb_copy_expand(skb, 4, 2, GFP_ATOMIC);
		kfree_skb(skb);
		if (!nskb)
			return -ENOMEM;
		skb = nskb;
	}

	return connsys_stp_send(cs, STP_TYPE_BT, skb);
}
EXPORT_SYMBOL_GPL(mtk_connsys_bt_send);

static void connsys_put_device(void *data)
{
	put_device(data);
}

/**
 * devm_mtk_connsys_get() - look the core up for a function driver
 * @dev: the function's device, with a "mediatek,connsys" phandle
 *
 * Return: the core, ERR_PTR(-EPROBE_DEFER) while it has not probed, or
 * another error pointer.
 */
struct mtk_connsys *devm_mtk_connsys_get(struct device *dev)
{
	struct platform_device *pdev;
	struct device_node *np;
	struct mtk_connsys *cs;
	int ret;

	np = of_parse_phandle(dev->of_node, "mediatek,connsys", 0);
	if (!np)
		return ERR_PTR(-ENODEV);

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	ret = devm_add_action_or_reset(dev, connsys_put_device, &pdev->dev);
	if (ret)
		return ERR_PTR(ret);

	cs = platform_get_drvdata(pdev);
	if (!cs)
		return ERR_PTR(-EPROBE_DEFER);

	if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return ERR_PTR(-EINVAL);

	return cs;
}
EXPORT_SYMBOL_GPL(devm_mtk_connsys_get);

static void connsys_unregister_pm_nb(void *nb)
{
	unregister_pm_notifier(nb);
}

static void connsys_unregister_ws(void *ws)
{
	wakeup_source_unregister(ws);
}

static irqreturn_t connsys_wdt_irq(int irq, void *data)
{
	struct mtk_connsys *cs = data;

	/* level triggered until the subsystem is reset */
	if (test_and_clear_bit(0, &cs->wdt_enabled))
		disable_irq_nosync(irq);
	connsys_queue_reset(cs, "watchdog", ASSERT_COLLECT_MS);

	return IRQ_HANDLED;
}

static int connsys_get_emi(struct mtk_connsys *cs)
{
	struct device *dev = cs->dev;
	struct resource res;
	int ret;

	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (ret)
		return dev_err_probe(dev, ret, "no memory region\n");

	if (!IS_ALIGNED(res.start, SZ_16M) || res.start >> 36)
		return dev_err_probe(dev, -EINVAL,
				     "memory region %pR not mappable\n", &res);

	cs->emi_phys = res.start;
	cs->emi_size = resource_size(&res);
	cs->emi = devm_memremap(dev, res.start, cs->emi_size, MEMREMAP_WC);
	if (IS_ERR(cs->emi))
		return PTR_ERR(cs->emi);

	/*
	 * The firmware keeps its state there, and the memory may still hold
	 * that of an earlier run: start from a clean slate.
	 */
	memset(cs->emi, 0, cs->emi_size);

	return 0;
}

static int connsys_get_supplies(struct mtk_connsys *cs)
{
	struct device *dev = cs->dev;

	cs->vcn18 = devm_regulator_get(dev, "vcn18");
	if (IS_ERR(cs->vcn18))
		return PTR_ERR(cs->vcn18);
	cs->vcn33_bt = devm_regulator_get(dev, "vcn33-bt");
	if (IS_ERR(cs->vcn33_bt))
		return PTR_ERR(cs->vcn33_bt);
	cs->vcn28 = devm_regulator_get(dev, "vcn28");
	if (IS_ERR(cs->vcn28))
		return PTR_ERR(cs->vcn28);

	return 0;
}

static int connsys_get_pins(struct mtk_connsys *cs)
{
	struct device *dev = cs->dev;

	cs->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(cs->pinctrl))
		return PTR_ERR(cs->pinctrl);

	cs->pins_off = pinctrl_lookup_state(cs->pinctrl, PINCTRL_STATE_DEFAULT);
	if (IS_ERR(cs->pins_off))
		return dev_err_probe(dev, PTR_ERR(cs->pins_off),
				     "no default pin state\n");

	cs->pins_on = pinctrl_lookup_state(cs->pinctrl, "active");
	if (IS_ERR(cs->pins_on))
		return dev_err_probe(dev, PTR_ERR(cs->pins_on),
				     "no active pin state\n");

	return 0;
}

static void connsys_stp_cleanup(void *data)
{
	connsys_stp_exit(data);
}

static void connsys_free_cal(void *data)
{
	struct mtk_connsys *cs = data;

	kfree(cs->bt_cal);
	kfree(cs->wifi_cal);
}

static void connsys_bt_release(struct device *dev)
{
	kfree(to_auxiliary_dev(dev));
}

static void connsys_bt_remove(void *data)
{
	struct auxiliary_device *adev = data;

	auxiliary_device_delete(adev);
	auxiliary_device_uninit(adev);
}

/*
 * Add the Bluetooth function's device. Unlike devm_auxiliary_device_create(),
 * give it no device tree node: with ours it would join the subsystem's power
 * domain and, having no runtime PM of its own, keep it on for good. The core
 * powers the subsystem for it.
 */
static int connsys_add_bt(struct mtk_connsys *cs)
{
	struct auxiliary_device *adev;
	int ret;

	adev = kzalloc(sizeof(*adev), GFP_KERNEL);
	if (!adev)
		return -ENOMEM;
	adev->name = "bt";
	adev->dev.parent = cs->dev;
	adev->dev.platform_data = cs;
	adev->dev.release = connsys_bt_release;

	ret = auxiliary_device_init(adev);
	if (ret) {
		kfree(adev);
		return ret;
	}
	ret = auxiliary_device_add(adev);
	if (ret) {
		auxiliary_device_uninit(adev);
		return ret;
	}

	return devm_add_action_or_reset(cs->dev, connsys_bt_remove, adev);
}

static int mtk_connsys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_connsys *cs;
	int ret;

	cs = devm_kzalloc(dev, sizeof(*cs), GFP_KERNEL);
	if (!cs)
		return -ENOMEM;

	cs->dev = dev;
	cs->data = of_device_get_match_data(dev);
	mutex_init(&cs->lock);
	spin_lock_init(&cs->bt_lock);
	BLOCKING_INIT_NOTIFIER_HEAD(&cs->notifier);
	init_waitqueue_head(&cs->reset_wq);
	INIT_DELAYED_WORK(&cs->reset_work, connsys_reset_work);
	connsys_wmt_setup(cs);

	cs->mcu = devm_platform_ioremap_resource_byname(pdev, "mcu");
	if (IS_ERR(cs->mcu))
		return PTR_ERR(cs->mcu);
	cs->top_misc_off = devm_platform_ioremap_resource_byname(pdev,
								 "top-misc-off");
	if (IS_ERR(cs->top_misc_off))
		return PTR_ERR(cs->top_misc_off);
	cs->top_misc_on = devm_platform_ioremap_resource_byname(pdev,
								"top-misc-on");
	if (IS_ERR(cs->top_misc_on))
		return PTR_ERR(cs->top_misc_on);

	cs->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node,
						       "mediatek,infracfg");
	if (IS_ERR(cs->infracfg))
		return dev_err_probe(dev, PTR_ERR(cs->infracfg),
				     "no infracfg\n");

	cs->mcu_rst = devm_reset_control_get_exclusive(dev, "mcu");
	if (IS_ERR(cs->mcu_rst))
		return dev_err_probe(dev, PTR_ERR(cs->mcu_rst),
				     "no MCU reset\n");

	ret = connsys_get_supplies(cs);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the supplies\n");

	ret = connsys_get_pins(cs);
	if (ret)
		return ret;

	ret = connsys_get_emi(cs);
	if (ret)
		return ret;

	cs->co_clock = of_property_read_bool(dev->of_node, "mediatek,co-clock");
	of_property_read_u32(dev->of_node, "mediatek,bt-tssi-from-wifi",
			     &cs->bt_tssi_mode);
	of_property_read_u32(dev->of_node, "mediatek,bt-tssi-target",
			     &cs->bt_tssi_target);

	cs->assert_log = devm_kzalloc(dev, PAGE_SIZE, GFP_KERNEL);
	if (!cs->assert_log)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, connsys_free_cal, cs);
	if (ret)
		return ret;

	cs->bgf_irq = platform_get_irq_byname(pdev, "bgf");
	if (cs->bgf_irq < 0)
		return cs->bgf_irq;
	cs->wdt_irq = platform_get_irq_byname(pdev, "wdt");
	if (cs->wdt_irq < 0)
		return cs->wdt_irq;

	ret = connsys_btif_init(cs, pdev);
	if (ret)
		return ret;

	ret = connsys_stp_init(cs);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, connsys_stp_cleanup, cs);
	if (ret)
		return ret;

	ret = devm_request_irq(dev, cs->wdt_irq, connsys_wdt_irq,
			       IRQF_NO_AUTOEN, "connsys-wdt", cs);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;
	cs->reset_ws = wakeup_source_register(dev, "connsys-reset");
	if (!cs->reset_ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, connsys_unregister_ws, cs->reset_ws);
	if (ret)
		return ret;

	cs->pm_nb.notifier_call = connsys_pm_notify;
	ret = register_pm_notifier(&cs->pm_nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, connsys_unregister_pm_nb, &cs->pm_nb);
	if (ret)
		return ret;

	ret = connsys_add_bt(cs);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, cs);
	dev_info(dev, "EMI %pa, %zu KiB%s\n", &cs->emi_phys,
		 cs->emi_size / SZ_1K, cs->co_clock ? ", co-clock" : "");

	return 0;
}

static void mtk_connsys_remove(struct platform_device *pdev)
{
	struct mtk_connsys *cs = platform_get_drvdata(pdev);

	if (cancel_delayed_work_sync(&cs->reset_work))
		__pm_relax(cs->reset_ws);

	mutex_lock(&cs->lock);
	if (cs->powered)
		connsys_down(cs);
	mutex_unlock(&cs->lock);
}

/*
 * System sleep. The CONN domain has to stay as the core leaves it: on for a
 * powered subsystem, whose firmware sleeps and wakes the system through the
 * BGF interrupt (or its watchdog), and off otherwise, since the power-on
 * sequence must find it off. The core is therefore always in the wakeup
 * path, for which genpd leaves an ACTIVE_WAKEUP domain alone; otherwise it
 * would power the domain on at resume_noirq, without the analog supplies.
 */
static int connsys_suspend(struct device *dev)
{
	struct mtk_connsys *cs = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&cs->lock);
	if (cs->resetting || atomic_read(&cs->reset_pending)) {
		ret = -EBUSY;
		goto out;
	}

	cs->sleep_powered = cs->powered;
	device_set_wakeup_path(dev);
	if (!cs->powered)
		goto out;

	/* a function driver keeps the firmware busy */
	if (cs->awake) {
		ret = -EBUSY;
		goto out;
	}
	ret = connsys_psm_suspend(cs);
	if (ret)
		goto out;

	if (device_may_wakeup(dev)) {
		cs->sleep_irq_wake = !enable_irq_wake(cs->bgf_irq);
		if (cs->sleep_irq_wake && enable_irq_wake(cs->wdt_irq)) {
			disable_irq_wake(cs->bgf_irq);
			cs->sleep_irq_wake = false;
		}
	}
out:
	mutex_unlock(&cs->lock);
	return ret;
}

static int connsys_resume(struct device *dev)
{
	struct mtk_connsys *cs = dev_get_drvdata(dev);

	if (cs->sleep_irq_wake) {
		disable_irq_wake(cs->wdt_irq);
		disable_irq_wake(cs->bgf_irq);
		cs->sleep_irq_wake = false;
	}
	if (cs->sleep_powered)
		connsys_psm_resume(cs);

	return 0;
}

static const struct dev_pm_ops connsys_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(connsys_suspend, connsys_resume)
};

static const struct mtk_connsys_data mt6765_connsys_data = {
	.chip_id = 0x6765,
	.ip_ver = 0x10020300,
	.patch_mcu = "soc1_0_patch_mcu_1_1_hdr.bin",
	.ram_patches = {
		"soc1_0_ram_mcu_1_1_hdr.bin",
		"soc1_0_ram_bt_1_1_hdr.bin",
		"soc1_0_ram_wifi_1_1_hdr.bin",
	},
};

static const struct of_device_id mtk_connsys_of_match[] = {
	{ .compatible = "mediatek,mt6765-connsys", .data = &mt6765_connsys_data },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_connsys_of_match);

static struct platform_driver mtk_connsys_driver = {
	.probe = mtk_connsys_probe,
	.remove = mtk_connsys_remove,
	.driver = {
		.name = "mtk-connsys",
		.of_match_table = mtk_connsys_of_match,
		.pm = pm_sleep_ptr(&connsys_pm_ops),
	},
};
module_platform_driver(mtk_connsys_driver);

MODULE_FIRMWARE("soc1_0_patch_mcu_1_1_hdr.bin");
MODULE_FIRMWARE("soc1_0_ram_mcu_1_1_hdr.bin");
MODULE_FIRMWARE("soc1_0_ram_bt_1_1_hdr.bin");
MODULE_FIRMWARE("soc1_0_ram_wifi_1_1_hdr.bin");
MODULE_DESCRIPTION("MediaTek CONNSYS core");
MODULE_LICENSE("GPL");
