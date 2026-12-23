/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek CONNSYS core: internal definitions.
 */

#ifndef __MTK_CONNSYS_INTERNAL_H
#define __MTK_CONNSYS_INTERNAL_H

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/kfifo.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/timer.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/soc/mediatek/mtk-connsys.h>

struct pinctrl;
struct wakeup_source;
struct platform_device;
struct pinctrl_state;
struct regmap;
struct regulator;
struct reset_control;

/* STP channels ("tasks") */
#define STP_TYPE_BT		0
#define STP_TYPE_WMT		4
#define STP_TYPE_STP		5	/* firmware messages: assert */
#define STP_TYPE_INFO		6

#define STP_MAX_PAYLOAD		2048
#define STP_SEQ_MOD		8
#define STP_WINDOW		7

enum connsys_stp_mode {
	STP_MODE_OFF,
	STP_MODE_MAND,		/* no sequencing, acks or CRC */
	STP_MODE_FULL,		/* sliding window with acks and CRC */
};

enum connsys_psm_state {
	PSM_ACT,		/* awake */
	PSM_ACT_INACT,		/* sleep requested */
	PSM_INACT,		/* asleep, BTIF clock off */
	PSM_INACT_ACT,		/* wakeup in progress */
};

struct connsys_btif {
	void __iomem *base;
	void __iomem *tx_dma;
	void __iomem *rx_dma;
	struct clk_bulk_data clks[2];
	int tx_irq;
	int rx_irq;
	bool running;
	bool clk_on;

	spinlock_t tx_lock;		/* the TX state and channel */
	DECLARE_KFIFO_PTR(tx_fifo, u8);	/* in the TX ring */
	dma_addr_t tx_ring_dma;
	u32 tx_batch;			/* bytes the channel works on */
	u32 tx_count;			/* bytes given to it so far */
	bool want_space;		/* a writer waits for space */
	wait_queue_head_t tx_wait;

	u8 *rx_ring;
	dma_addr_t rx_ring_dma;
	u32 rx_count;			/* bytes taken from the ring so far */
};

struct connsys_stp {
	spinlock_t lock;		/* everything but the parser */
	enum connsys_stp_mode mode;

	/* transmit */
	struct sk_buff_head txq;	/* payloads waiting for the window */
	struct sk_buff_head psmq;	/* power-save commands, sent first */
	struct sk_buff *inflight[STP_SEQ_MOD];
	u8 tx_seq;			/* next sequence number */
	u8 tx_acked;			/* last sequence acked by the firmware */
	u8 rx_seq;			/* last sequence received in order */
	bool ack_pending;
	unsigned int retries;
	struct timer_list rtx_timer;
	struct work_struct tx_work;
	struct work_struct rtx_work;
	struct workqueue_struct *wq;

	/* receive parser, run by the BTIF interrupt thread only */
	int pstate;
	unsigned int junk;		/* bytes outside packets */
	bool preset;			/* parser reset requested */
	u8 phdr[4];
	u8 ptype;
	u16 plen;
	u16 pcnt;
	u16 pcrc;
	u8 *pbuf;

	/* power save */
	struct mutex psm_lock;
	enum connsys_psm_state psm;
	bool psm_enabled;
	bool psm_suspended;		/* system suspend: wakeups held */
	bool psm_wake_req;
	bool psm_host_awake_req;
	struct delayed_work psm_idle_work;
	struct work_struct psm_wake_work;
	struct workqueue_struct *psm_wq;
	wait_queue_head_t psm_wait;
	struct completion psm_evt;
	u8 psm_evt_code;
	unsigned long psm_flags;
#define PSM_BGF_ENABLED		0
};

struct connsys_wmt {
	struct mutex lock;		/* one command at a time */
	spinlock_t evt_lock;
	bool waiting;
	struct completion done;
	u8 evt[640];		/* the largest: calibration data */
	size_t evt_len;
};

struct mtk_connsys_data {
	u16 chip_id;
	u32 ip_ver;
	const char *patch_mcu;		/* MCU patch, downloaded over WMT */
	const char *ram_patches[3];	/* RAM code, copied to EMI */
};

struct mtk_connsys {
	struct device *dev;
	const struct mtk_connsys_data *data;

	void __iomem *mcu;		/* MCU configuration */
	void __iomem *top_misc_off;
	void __iomem *top_misc_on;
	struct regmap *infracfg;
	struct reset_control *mcu_rst;
	struct regulator *vcn18;
	struct regulator *vcn33_bt;
	struct regulator *vcn28;
	bool vcn28_on;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_on;
	struct pinctrl_state *pins_off;
	int bgf_irq;
	int wdt_irq;
	unsigned long wdt_enabled;	/* bit 0: WDT interrupt enabled */

	phys_addr_t emi_phys;
	size_t emi_size;
	void *emi;

	/* board configuration */
	bool co_clock;
	u32 bt_tssi_mode;
	u32 bt_tssi_target;

	struct connsys_btif btif;
	struct connsys_stp stp;
	struct connsys_wmt wmt;

	struct mutex lock;		/* power state */
	unsigned int refs[MTK_CONNSYS_FUNC_MAX];
	unsigned int awake;		/* holds against power save */
	bool powered;
	bool initializing;
	bool resetting;
	wait_queue_head_t reset_wq;
	struct blocking_notifier_head notifier;
	struct delayed_work reset_work;
	atomic_t reset_pending;
	struct wakeup_source *reset_ws;	/* held from failure to reset end */
	struct notifier_block pm_nb;
	bool sleep_transition;		/* within a system sleep transition */
	bool sleep_powered;		/* powered at system suspend */
	bool sleep_irq_wake;		/* BGF and WDT armed as wake IRQs */
	char reset_reason[64];

	u32 hw_id;
	u32 fw_id;
	u32 adie_id;

	/* calibration results, restored after a reset */
	u8 *bt_cal;
	u16 bt_cal_len;
	u8 *wifi_cal;
	u32 wifi_cal_off;
	u32 wifi_cal_len;

	/* firmware messages received at an assert */
	char *assert_log;
	size_t assert_len;

	spinlock_t bt_lock;		/* bt_rx, bt_priv */
	mtk_connsys_bt_rx_t bt_rx;
	void *bt_priv;
};

/* core.c */
void connsys_schedule_reset(struct mtk_connsys *cs, const char *reason);
void connsys_deliver(struct mtk_connsys *cs, u8 type, const u8 *data,
		     size_t len);

/* btif.c */
int connsys_btif_init(struct mtk_connsys *cs, struct platform_device *pdev);
int connsys_btif_start(struct mtk_connsys *cs);
void connsys_btif_stop(struct mtk_connsys *cs);
int connsys_btif_clk_on(struct mtk_connsys *cs);
void connsys_btif_clk_off(struct mtk_connsys *cs);
int connsys_btif_write(struct mtk_connsys *cs, const u8 *buf, size_t len);
int connsys_btif_write_wait(struct mtk_connsys *cs, const u8 *buf, size_t len);
int connsys_btif_drain(struct mtk_connsys *cs, unsigned int timeout_ms);
void connsys_btif_raise_wakeup(struct mtk_connsys *cs);

/* stp.c */
int connsys_stp_init(struct mtk_connsys *cs);
void connsys_stp_exit(struct mtk_connsys *cs);
void connsys_stp_set_mode(struct mtk_connsys *cs, enum connsys_stp_mode mode);
int connsys_stp_send(struct mtk_connsys *cs, u8 type, struct sk_buff *skb);
int connsys_stp_send_psm(struct mtk_connsys *cs, struct sk_buff *skb);
void connsys_stp_rx(struct mtk_connsys *cs, const u8 *data, size_t len);
void connsys_stp_kick(struct mtk_connsys *cs);
void connsys_btif_dump(struct mtk_connsys *cs);
void connsys_psm_enable(struct mtk_connsys *cs);
void connsys_psm_disable(struct mtk_connsys *cs);
void connsys_psm_stop(struct mtk_connsys *cs);
int connsys_psm_suspend(struct mtk_connsys *cs);
void connsys_psm_resume(struct mtk_connsys *cs);
void connsys_psm_host_awake(struct mtk_connsys *cs);
void connsys_psm_event(struct mtk_connsys *cs, const u8 *evt, size_t len);
void connsys_psm_activity(struct mtk_connsys *cs);

/* wmt.c */
void connsys_wmt_setup(struct mtk_connsys *cs);
int connsys_wmt_init(struct mtk_connsys *cs, bool restore);
int connsys_wmt_func_ctrl(struct mtk_connsys *cs, u8 func, bool on);
int connsys_wmt_cmd(struct mtk_connsys *cs, const u8 *cmd, size_t len,
		    u8 *evt, size_t evt_max, size_t *evt_len,
		    unsigned int timeout_ms);
void connsys_wmt_event(struct mtk_connsys *cs, const u8 *evt, size_t len);
int connsys_load_ram_patches(struct mtk_connsys *cs);

#endif /* __MTK_CONNSYS_INTERNAL_H */
