// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek CONNSYS core: BTIF, the byte stream between the AP and the
 * CONNSYS MCU.
 *
 * The BTIF is a UART-like FIFO interface without a line coding. Data is
 * moved by the CPU: received bytes are taken from the 8-byte FIFO in the
 * hard interrupt handler into a software FIFO and parsed in the interrupt
 * thread; transmitted bytes wait in a software FIFO that the "transmit
 * holding register empty" interrupt feeds into the 16-byte FIFO. The
 * hardware handshake stops the other side while the receive FIFO is full.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/platform_device.h>

#include "connsys.h"

#define BTIF_RBR		0x00
#define BTIF_THR		0x00
#define BTIF_IER		0x04
#define  BTIF_IER_RXFEN		BIT(0)
#define  BTIF_IER_TXEEN		BIT(1)
#define BTIF_IIR		0x08
#define  BTIF_IIR_NINT		BIT(0)
#define BTIF_FIFOCTRL		0x08
#define  BTIF_FIFOCTRL_CLR_RX	BIT(1)
#define  BTIF_FIFOCTRL_CLR_TX	BIT(2)
#define BTIF_FAKELCR		0x0c
#define BTIF_LSR		0x14
#define  BTIF_LSR_DR		BIT(0)
#define  BTIF_LSR_THRE		BIT(5)
#define  BTIF_LSR_TEMT		BIT(6)
#define BTIF_SLEEP_EN		0x48
#define BTIF_DMA_EN		0x4c
#define  BTIF_DMA_EN_AUTORST	BIT(2)
#define BTIF_RTOCNT		0x54
#define BTIF_TRI_LVL		0x60
#define  BTIF_TRI_LVL_TX(x)	((x) & 0xf)
#define  BTIF_TRI_LVL_RX(x)	(((x) & 0x7) << 4)
#define BTIF_WAK		0x64
#define  BTIF_WAK_BIT		BIT(0)
#define BTIF_HANDSHAKE		0x6c
#define  BTIF_HANDSHAKE_EN	BIT(0)

/*
 * The transmit FIFO takes 8 bytes: what is written beyond is lost, which
 * a firmware download shows within a few tries. "Below the threshold"
 * then leaves room for size - threshold more.
 */
#define BTIF_TX_FIFO_SIZE	8
#define BTIF_TX_THRESHOLD	4
#define BTIF_RX_THRESHOLD	1

#define BTIF_SW_FIFO_SIZE	32768

static void btif_hw_init(struct connsys_btif *btif)
{
	void __iomem *base = btif->base;

	writel(0, base + BTIF_FAKELCR);
	writel(BTIF_HANDSHAKE_EN, base + BTIF_HANDSHAKE);
	writel(BTIF_FIFOCTRL_CLR_RX | BTIF_FIFOCTRL_CLR_TX,
	       base + BTIF_FIFOCTRL);
	writel(0, base + BTIF_FIFOCTRL);
	writel(BTIF_TRI_LVL_TX(BTIF_TX_THRESHOLD) |
	       BTIF_TRI_LVL_RX(BTIF_RX_THRESHOLD), base + BTIF_TRI_LVL);
	/* CPU mode for both directions */
	writel(BTIF_DMA_EN_AUTORST, base + BTIF_DMA_EN);
	writel(BTIF_WAK_BIT, base + BTIF_WAK);
	writel(BTIF_IER_RXFEN, base + BTIF_IER);
}

/* Fill the hardware FIFO. Called with tx_lock held. */
static void btif_tx_fill(struct connsys_btif *btif)
{
	void __iomem *base = btif->base;
	unsigned int room;
	u32 lsr;
	u8 c;

	lsr = readl(base + BTIF_LSR);
	if (lsr & BTIF_LSR_TEMT)
		room = BTIF_TX_FIFO_SIZE;
	else if (lsr & BTIF_LSR_THRE)
		room = BTIF_TX_FIFO_SIZE - BTIF_TX_THRESHOLD;
	else
		room = 0;

	while (room-- && kfifo_get(&btif->tx_fifo, &c)) {
		writel(c, base + BTIF_THR);
		btif->tx_bytes++;
	}

	if (kfifo_is_empty(&btif->tx_fifo))
		writel(BTIF_IER_RXFEN, base + BTIF_IER);
	else
		writel(BTIF_IER_RXFEN | BTIF_IER_TXEEN, base + BTIF_IER);
}

static irqreturn_t btif_irq(int irq, void *data)
{
	struct mtk_connsys *cs = data;
	struct connsys_btif *btif = &cs->btif;
	void __iomem *base = btif->base;
	irqreturn_t ret = IRQ_NONE;
	bool rx = false;
	u32 iir;
	u8 c;

	/* reading the identification acknowledges the interrupt */
	iir = readl(base + BTIF_IIR);
	if (!(iir & BTIF_IIR_NINT))
		ret = IRQ_HANDLED;

	while (readl(base + BTIF_LSR) & BTIF_LSR_DR) {
		c = readl(base + BTIF_RBR);
		btif->rx_last[btif->rx_last_pos++ % sizeof(btif->rx_last)] = c;
		btif->rx_bytes++;
		if (!kfifo_put(&btif->rx_fifo, c))
			atomic_inc(&btif->rx_overrun);
		rx = true;
	}

	spin_lock(&btif->tx_lock);
	if (readl(base + BTIF_IER) & BTIF_IER_TXEEN) {
		btif_tx_fill(btif);
		ret = IRQ_HANDLED;
		wake_up(&btif->tx_wait);
		if (btif->want_space &&
		    kfifo_avail(&btif->tx_fifo) >= BTIF_SW_FIFO_SIZE / 2) {
			btif->want_space = false;
			connsys_stp_kick(cs);
		}
	}
	spin_unlock(&btif->tx_lock);

	if (rx)
		return IRQ_WAKE_THREAD;

	if (ret == IRQ_NONE)
		dev_err_ratelimited(cs->dev,
				    "BTIF: spurious interrupt (IIR %#x, LSR %#x, IER %#x)\n",
				    iir, readl(base + BTIF_LSR),
				    readl(base + BTIF_IER));

	return ret;
}

static irqreturn_t btif_irq_thread(int irq, void *data)
{
	struct mtk_connsys *cs = data;
	struct connsys_btif *btif = &cs->btif;
	u8 buf[256];
	unsigned int n;

	if (atomic_xchg(&btif->rx_overrun, 0))
		dev_err_ratelimited(cs->dev, "BTIF receive overrun\n");

	while ((n = kfifo_out(&btif->rx_fifo, buf, sizeof(buf))))
		connsys_stp_rx(cs, buf, n);

	return IRQ_HANDLED;
}

/*
 * Gate the BTIF clock for power save, and ungate it. The registers keep
 * their contents; the interrupt is off while the clock is.
 */
int connsys_btif_clk_on(struct mtk_connsys *cs)
{
	struct connsys_btif *btif = &cs->btif;
	int ret;

	if (btif->clk_on)
		return 0;

	ret = clk_prepare_enable(btif->clk);
	if (ret)
		return ret;

	btif->clk_on = true;
	if (btif->running)
		enable_irq(btif->irq);

	return 0;
}

void connsys_btif_clk_off(struct mtk_connsys *cs)
{
	struct connsys_btif *btif = &cs->btif;

	if (!btif->clk_on)
		return;

	if (btif->running)
		disable_irq(btif->irq);
	btif->clk_on = false;
	clk_disable_unprepare(btif->clk);
}

int connsys_btif_start(struct mtk_connsys *cs)
{
	struct connsys_btif *btif = &cs->btif;
	unsigned long flags;
	int ret;

	ret = connsys_btif_clk_on(cs);
	if (ret)
		return ret;

	spin_lock_irqsave(&btif->tx_lock, flags);
	kfifo_reset(&btif->tx_fifo);
	btif->tx_bytes = 0;
	btif->rx_bytes = 0;
	btif->rx_last_pos = 0;
	btif_hw_init(btif);
	spin_unlock_irqrestore(&btif->tx_lock, flags);

	kfifo_reset(&btif->rx_fifo);
	atomic_set(&btif->rx_overrun, 0);
	btif->running = true;
	enable_irq(btif->irq);

	return 0;
}

void connsys_btif_stop(struct mtk_connsys *cs)
{
	struct connsys_btif *btif = &cs->btif;
	unsigned long flags;

	if (!btif->running)
		return;

	if (btif->clk_on) {
		disable_irq(btif->irq);
		spin_lock_irqsave(&btif->tx_lock, flags);
		writel(0, btif->base + BTIF_IER);
		spin_unlock_irqrestore(&btif->tx_lock, flags);
	}
	btif->running = false;
	connsys_btif_clk_off(cs);

	kfifo_reset(&btif->tx_fifo);
	kfifo_reset(&btif->rx_fifo);
	wake_up_all(&btif->tx_wait);
}

/*
 * Queue bytes for transmission without sleeping: all or nothing. Returns
 * -ENOSPC when the software FIFO has no room for them.
 */
int connsys_btif_write(struct mtk_connsys *cs, const u8 *buf, size_t len)
{
	struct connsys_btif *btif = &cs->btif;
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&btif->tx_lock, flags);
	if (!btif->running || !btif->clk_on) {
		ret = -ENODEV;
	} else if (kfifo_avail(&btif->tx_fifo) < len) {
		btif->want_space = true;
		ret = -ENOSPC;
	} else {
		kfifo_in(&btif->tx_fifo, buf, len);
		btif_tx_fill(btif);
	}
	spin_unlock_irqrestore(&btif->tx_lock, flags);

	return ret;
}

/* Queue bytes for transmission, waiting for room as needed. */
int connsys_btif_write_wait(struct mtk_connsys *cs, const u8 *buf, size_t len)
{
	struct connsys_btif *btif = &cs->btif;
	size_t chunk;
	long left;
	int ret;

	while (len) {
		chunk = min_t(size_t, len, BTIF_SW_FIFO_SIZE / 2);
		left = wait_event_timeout(btif->tx_wait,
					  (ret = connsys_btif_write(cs, buf,
								    chunk)) != -ENOSPC,
					  msecs_to_jiffies(2000));
		if (!left)
			return -ETIMEDOUT;
		if (ret)
			return ret;
		buf += chunk;
		len -= chunk;
	}

	return 0;
}

/* Wait until every queued byte has left the BTIF. */
int connsys_btif_drain(struct mtk_connsys *cs, unsigned int timeout_ms)
{
	struct connsys_btif *btif = &cs->btif;
	u32 lsr;

	if (!wait_event_timeout(btif->tx_wait,
				kfifo_is_empty(&btif->tx_fifo) || !btif->running,
				msecs_to_jiffies(timeout_ms)))
		return -ETIMEDOUT;

	if (!btif->running || !btif->clk_on)
		return -ENODEV;

	return readl_poll_timeout(btif->base + BTIF_LSR, lsr,
				  lsr & BTIF_LSR_TEMT, 10, timeout_ms * 1000);
}

/* Log the BTIF state, for when the MCU stops answering. */
void connsys_btif_dump(struct mtk_connsys *cs)
{
	struct connsys_btif *btif = &cs->btif;
	unsigned int i, pos;
	unsigned long flags;
	u8 last[sizeof(btif->rx_last)];
	u64 tx, rx;
	u32 lsr = 0, ier = 0;

	disable_irq(btif->irq);
	spin_lock_irqsave(&btif->tx_lock, flags);
	tx = btif->tx_bytes;
	rx = btif->rx_bytes;
	pos = btif->rx_last_pos;
	for (i = 0; i < sizeof(last); i++)
		last[i] = btif->rx_last[(pos + i) % sizeof(last)];
	if (btif->clk_on) {
		lsr = readl(btif->base + BTIF_LSR);
		ier = readl(btif->base + BTIF_IER);
	}
	spin_unlock_irqrestore(&btif->tx_lock, flags);
	enable_irq(btif->irq);

	dev_err(cs->dev,
		"BTIF: %llu bytes sent, %u queued, %llu received, LSR %#x, IER %#x, last received %*ph\n",
		tx, kfifo_len(&btif->tx_fifo), rx, lsr, ier,
		(int)min_t(u64, rx, sizeof(last)),
		last + sizeof(last) - min_t(u64, rx, sizeof(last)));
}

/*
 * Pulse the AP-to-CONNSYS wakeup line low for longer than one period of
 * the 32 kHz clock the sleeping MCU runs from.
 */
void connsys_btif_raise_wakeup(struct mtk_connsys *cs)
{
	void __iomem *base = cs->btif.base;

	writel(0, base + BTIF_WAK);
	usleep_range(128, 160);
	writel(BTIF_WAK_BIT, base + BTIF_WAK);
}

static void btif_free_fifos(void *data)
{
	struct connsys_btif *btif = data;

	kfifo_free(&btif->rx_fifo);
	kfifo_free(&btif->tx_fifo);
}

int connsys_btif_init(struct mtk_connsys *cs, struct platform_device *pdev)
{
	struct connsys_btif *btif = &cs->btif;
	struct device *dev = &pdev->dev;
	int ret;

	btif->base = devm_platform_ioremap_resource_byname(pdev, "btif");
	if (IS_ERR(btif->base))
		return PTR_ERR(btif->base);

	btif->clk = devm_clk_get(dev, "btif");
	if (IS_ERR(btif->clk))
		return dev_err_probe(dev, PTR_ERR(btif->clk),
				     "failed to get the BTIF clock\n");

	btif->irq = platform_get_irq_byname(pdev, "btif");
	if (btif->irq < 0)
		return btif->irq;

	spin_lock_init(&btif->tx_lock);
	init_waitqueue_head(&btif->tx_wait);

	ret = kfifo_alloc(&btif->tx_fifo, BTIF_SW_FIFO_SIZE, GFP_KERNEL);
	if (ret)
		return ret;
	ret = kfifo_alloc(&btif->rx_fifo, BTIF_SW_FIFO_SIZE, GFP_KERNEL);
	if (ret) {
		kfifo_free(&btif->tx_fifo);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, btif_free_fifos, btif);
	if (ret)
		return ret;

	return devm_request_threaded_irq(dev, btif->irq, btif_irq,
					 btif_irq_thread, IRQF_NO_AUTOEN,
					 "connsys-btif", cs);
}
