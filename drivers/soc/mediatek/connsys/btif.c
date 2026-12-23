// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek CONNSYS core: BTIF, the byte stream between the AP and the
 * CONNSYS MCU.
 *
 * The BTIF is a UART-like FIFO interface without a line coding. Two
 * channels of the AP DMA controller move the data between its FIFOs and
 * rings in memory. A ring has a read and a write pointer: the side that
 * fills it moves the write pointer, the side that empties it the read
 * pointer.
 *
 * Transmission: written bytes gather in the ring while the channel works on
 * the earlier ones, and are handed over as one batch when it is done with
 * those, which takes one interrupt per batch.
 *
 * Reception: the channel interrupts when the line goes quiet or the ring
 * fills up, and the interrupt thread parses what has come in. With a full
 * ring the channel stops, and the hardware handshake holds the other side.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/platform_device.h>

#include "connsys.h"

#define BTIF_IER		0x04
#define BTIF_FIFOCTRL		0x08
#define  BTIF_FIFOCTRL_CLR_RX	BIT(1)
#define  BTIF_FIFOCTRL_CLR_TX	BIT(2)
#define BTIF_FAKELCR		0x0c
#define BTIF_LSR		0x14
#define  BTIF_LSR_TEMT		BIT(6)
#define BTIF_DMA_EN		0x4c
#define  BTIF_DMA_EN_RX		BIT(0)
#define  BTIF_DMA_EN_TX		BIT(1)
#define  BTIF_DMA_EN_AUTORST	BIT(2)
#define BTIF_TRI_LVL		0x60
#define  BTIF_TRI_LVL_TX(x)	((x) & 0xf)
#define  BTIF_TRI_LVL_RX(x)	(((x) & 0x7) << 4)
#define BTIF_WAK		0x64
#define  BTIF_WAK_BIT		BIT(0)
#define BTIF_HANDSHAKE		0x6c
#define  BTIF_HANDSHAKE_EN	BIT(0)

#define BTIF_TX_THRESHOLD	4
#define BTIF_RX_THRESHOLD	1

/* AP DMA channel */
#define VFF_INT_FLAG		0x00
#define  VFF_INT_RX		GENMASK(1, 0)	/* threshold, line quiet */
#define  VFF_INT_TX		BIT(0)
#define VFF_INT_EN		0x04
#define VFF_EN			0x08
#define VFF_RST			0x0c
#define  VFF_RST_WARM		BIT(0)
#define  VFF_RST_HARD		BIT(1)
#define VFF_STOP		0x10
#define VFF_FLUSH		0x14
#define VFF_ADDR		0x1c
#define VFF_LEN			0x24
#define VFF_THRE		0x28
#define VFF_WPT			0x2c
#define VFF_RPT			0x30
#define  VFF_PT_WRAP		BIT(16)		/* toggles at every wrap */
#define VFF_INT_BUF_SIZE	0x38
#define VFF_VALID_SIZE		0x3c
#define VFF_ADDR_HI		0x54

/* powers of two, up to 32 KiB */
#define BTIF_TX_RING_SIZE	SZ_32K
#define BTIF_RX_RING_SIZE	SZ_16K

/* The pointer register value for a free-running byte count */
static u32 vff_pointer(u32 count, u32 size)
{
	return (count & (size - 1)) | (count & size ? VFF_PT_WRAP : 0);
}

static int vff_start(void __iomem *base, dma_addr_t ring, u32 size, u32 thre)
{
	u32 val;

	writel(VFF_RST_WARM, base + VFF_RST);
	if (readl_poll_timeout(base + VFF_EN, val, !val, 10, 1000)) {
		writel(VFF_RST_HARD, base + VFF_RST);
		writel(0, base + VFF_RST);
	}

	writel(lower_32_bits(ring), base + VFF_ADDR);
	writel(upper_32_bits(ring), base + VFF_ADDR_HI);
	writel(size, base + VFF_LEN);
	writel(thre, base + VFF_THRE);
	writel(0, base + VFF_WPT);
	writel(0, base + VFF_RPT);
	writel(1, base + VFF_EN);

	return readl(base + VFF_EN) ? 0 : -EIO;
}

/* Let the channel finish its bus transaction, then turn it off */
static void vff_stop(void __iomem *base)
{
	u32 val;

	writel(0, base + VFF_INT_EN);
	writel(1, base + VFF_STOP);
	readl_poll_timeout(base + VFF_STOP, val, !val, 10, 10000);
	writel(0, base + VFF_EN);
}

static int btif_hw_init(struct connsys_btif *btif)
{
	void __iomem *base = btif->base;
	int ret;

	writel(0, base + BTIF_IER);
	writel(0, base + BTIF_FAKELCR);
	writel(BTIF_HANDSHAKE_EN, base + BTIF_HANDSHAKE);
	writel(BTIF_FIFOCTRL_CLR_RX | BTIF_FIFOCTRL_CLR_TX,
	       base + BTIF_FIFOCTRL);
	writel(0, base + BTIF_FIFOCTRL);
	writel(BTIF_TRI_LVL_TX(BTIF_TX_THRESHOLD) |
	       BTIF_TRI_LVL_RX(BTIF_RX_THRESHOLD), base + BTIF_TRI_LVL);
	writel(BTIF_WAK_BIT, base + BTIF_WAK);

	/* a transmit interrupt means "all sent" */
	ret = vff_start(btif->tx_dma, btif->tx_ring_dma, BTIF_TX_RING_SIZE,
			BTIF_TX_RING_SIZE);
	if (ret)
		return ret;
	ret = vff_start(btif->rx_dma, btif->rx_ring_dma, BTIF_RX_RING_SIZE,
			BTIF_RX_RING_SIZE / 2);
	if (ret)
		return ret;

	writel(VFF_INT_RX, btif->rx_dma + VFF_INT_FLAG);
	writel(VFF_INT_RX, btif->rx_dma + VFF_INT_EN);
	writel(BTIF_DMA_EN_AUTORST | BTIF_DMA_EN_RX | BTIF_DMA_EN_TX,
	       base + BTIF_DMA_EN);

	return 0;
}

/* Start with empty rings and FIFOs, the interrupts off */
static int btif_setup(struct connsys_btif *btif)
{
	kfifo_reset(&btif->tx_fifo);
	btif->tx_batch = 0;
	btif->tx_count = 0;
	btif->rx_count = 0;
	btif->want_space = false;

	return btif_hw_init(btif);
}

static bool btif_dma_ready(struct connsys_btif *btif)
{
	return readl(btif->tx_dma + VFF_EN) && readl(btif->tx_dma + VFF_LEN) &&
	       readl(btif->rx_dma + VFF_EN) && readl(btif->rx_dma + VFF_LEN);
}

/*
 * Hand what has gathered in the ring to the idle channel. It moves 8 bytes
 * at a time, the flush makes it send the rest too. Called with tx_lock held.
 */
static void btif_tx_submit(struct connsys_btif *btif)
{
	void __iomem *base = btif->tx_dma;

	btif->tx_batch = kfifo_len(&btif->tx_fifo);
	if (!btif->tx_batch) {
		writel(0, base + VFF_INT_EN);
		return;
	}

	btif->tx_count += btif->tx_batch;
	writel(0, base + VFF_INT_FLAG);
	writel(vff_pointer(btif->tx_count, BTIF_TX_RING_SIZE), base + VFF_WPT);
	writel(1, base + VFF_FLUSH);
	writel(VFF_INT_TX, base + VFF_INT_EN);
}

static irqreturn_t btif_tx_irq(int irq, void *data)
{
	struct mtk_connsys *cs = data;
	struct connsys_btif *btif = &cs->btif;
	void __iomem *base = btif->tx_dma;

	guard(spinlock)(&btif->tx_lock);

	if (!(readl(base + VFF_INT_FLAG) & VFF_INT_TX))
		return IRQ_NONE;
	writel(0, base + VFF_INT_FLAG);

	if (!btif->tx_batch || readl(base + VFF_VALID_SIZE))
		return IRQ_HANDLED;

	kfifo_skip_count(&btif->tx_fifo, btif->tx_batch);
	btif_tx_submit(btif);

	wake_up(&btif->tx_wait);
	if (btif->want_space &&
	    kfifo_avail(&btif->tx_fifo) >= BTIF_TX_RING_SIZE / 2) {
		btif->want_space = false;
		connsys_stp_kick(cs);
	}

	return IRQ_HANDLED;
}

static irqreturn_t btif_rx_irq(int irq, void *data)
{
	struct mtk_connsys *cs = data;
	void __iomem *base = cs->btif.rx_dma;

	if (!(readl(base + VFF_INT_FLAG) & VFF_INT_RX))
		return IRQ_NONE;
	writel(VFF_INT_RX, base + VFF_INT_FLAG);

	return IRQ_WAKE_THREAD;
}

static irqreturn_t btif_rx_thread(int irq, void *data)
{
	struct mtk_connsys *cs = data;
	struct connsys_btif *btif = &cs->btif;
	void __iomem *base = btif->rx_dma;
	u8 buf[256];
	u32 pos, n;

	/* bytes that come in after the last look raise the interrupt again */
	while ((n = readl(base + VFF_VALID_SIZE))) {
		pos = btif->rx_count & (BTIF_RX_RING_SIZE - 1);
		n = min3(n, BTIF_RX_RING_SIZE - pos, (u32)sizeof(buf));

		/* the ring is uncached: read it once */
		dma_rmb();
		memcpy(buf, btif->rx_ring + pos, n);
		btif->rx_count += n;
		writel(vff_pointer(btif->rx_count, BTIF_RX_RING_SIZE),
		       base + VFF_RPT);

		connsys_stp_rx(cs, buf, n);
	}

	return IRQ_HANDLED;
}

static void btif_irqs_on(struct connsys_btif *btif)
{
	enable_irq(btif->tx_irq);
	enable_irq(btif->rx_irq);
}

static void btif_irqs_off(struct connsys_btif *btif)
{
	disable_irq(btif->rx_irq);
	disable_irq(btif->tx_irq);
}

/*
 * Gate the clocks for power save, and ungate them. The interrupts are off
 * while the clocks are. The registers keep their contents, except those of
 * the DMA channels in a system sleep: the link is idle then, so start afresh.
 * Should a byte have been queued, STP sends its packet again.
 */
int connsys_btif_clk_on(struct mtk_connsys *cs)
{
	struct connsys_btif *btif = &cs->btif;
	int ret;

	if (btif->clk_on)
		return 0;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(btif->clks), btif->clks);
	if (ret)
		return ret;

	if (btif->running && !btif_dma_ready(btif)) {
		ret = btif_setup(btif);
		if (ret) {
			dev_err(cs->dev, "BTIF: the DMA does not restart\n");
			clk_bulk_disable_unprepare(ARRAY_SIZE(btif->clks),
						   btif->clks);
			return ret;
		}
	}

	scoped_guard(spinlock_irqsave, &btif->tx_lock)
		btif->clk_on = true;
	if (btif->running)
		btif_irqs_on(btif);

	return 0;
}

void connsys_btif_clk_off(struct mtk_connsys *cs)
{
	struct connsys_btif *btif = &cs->btif;

	if (!btif->clk_on)
		return;

	if (btif->running)
		btif_irqs_off(btif);
	scoped_guard(spinlock_irqsave, &btif->tx_lock)
		btif->clk_on = false;
	clk_bulk_disable_unprepare(ARRAY_SIZE(btif->clks), btif->clks);
}

int connsys_btif_start(struct mtk_connsys *cs)
{
	struct connsys_btif *btif = &cs->btif;
	int ret;

	ret = connsys_btif_clk_on(cs);
	if (ret)
		return ret;

	ret = btif_setup(btif);
	if (ret) {
		dev_err(cs->dev, "BTIF: the DMA does not start\n");
		connsys_btif_clk_off(cs);
		return ret;
	}

	scoped_guard(spinlock_irqsave, &btif->tx_lock)
		btif->running = true;
	btif_irqs_on(btif);

	return 0;
}

void connsys_btif_stop(struct mtk_connsys *cs)
{
	struct connsys_btif *btif = &cs->btif;

	if (!btif->running)
		return;

	/* the interrupts are off already with the clocks */
	if (btif->clk_on)
		btif_irqs_off(btif);
	scoped_guard(spinlock_irqsave, &btif->tx_lock)
		btif->running = false;

	/* the channels need their clock to stop */
	if (!connsys_btif_clk_on(cs)) {
		writel(0, btif->base + BTIF_DMA_EN);
		vff_stop(btif->tx_dma);
		vff_stop(btif->rx_dma);
		connsys_btif_clk_off(cs);
	}

	kfifo_reset(&btif->tx_fifo);
	btif->tx_batch = 0;
	wake_up_all(&btif->tx_wait);
}

/*
 * Queue bytes for transmission without sleeping: all or nothing. Returns
 * -ENOSPC when the ring has no room for them.
 */
int connsys_btif_write(struct mtk_connsys *cs, const u8 *buf, size_t len)
{
	struct connsys_btif *btif = &cs->btif;

	guard(spinlock_irqsave)(&btif->tx_lock);

	if (!btif->running || !btif->clk_on)
		return -ENODEV;

	if (kfifo_avail(&btif->tx_fifo) < len) {
		btif->want_space = true;
		return -ENOSPC;
	}

	kfifo_in(&btif->tx_fifo, buf, len);
	if (!btif->tx_batch)
		btif_tx_submit(btif);

	return 0;
}

/* Queue bytes for transmission, waiting for room as needed. */
int connsys_btif_write_wait(struct mtk_connsys *cs, const u8 *buf, size_t len)
{
	struct connsys_btif *btif = &cs->btif;
	size_t chunk;
	long left;
	int ret;

	while (len) {
		chunk = min_t(size_t, len, BTIF_TX_RING_SIZE / 2);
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
	u32 val;
	int ret;

	if (!wait_event_timeout(btif->tx_wait,
				kfifo_is_empty(&btif->tx_fifo) || !btif->running,
				msecs_to_jiffies(timeout_ms)))
		return -ETIMEDOUT;

	if (!btif->running || !btif->clk_on)
		return -ENODEV;

	/* the last bytes pass the channel's buffer, then the BTIF's FIFO */
	ret = readl_poll_timeout(btif->tx_dma + VFF_INT_BUF_SIZE, val, !val,
				 10, timeout_ms * 1000);
	if (ret)
		return ret;

	return readl_poll_timeout(btif->base + BTIF_LSR, val,
				  val & BTIF_LSR_TEMT, 10, timeout_ms * 1000);
}

/* Log the BTIF state, for when the MCU stops answering. */
void connsys_btif_dump(struct mtk_connsys *cs)
{
	struct connsys_btif *btif = &cs->btif;
	u32 rx = READ_ONCE(btif->rx_count), n, i;
	u8 last[16];

	n = min_t(u32, rx, sizeof(last));
	for (i = 0; i < n; i++)
		last[i] = btif->rx_ring[(rx - n + i) & (BTIF_RX_RING_SIZE - 1)];

	guard(spinlock_irqsave)(&btif->tx_lock);

	dev_err(cs->dev,
		"BTIF: %u bytes sent, %u queued, %u received, last %*ph\n",
		btif->tx_count, kfifo_len(&btif->tx_fifo), rx, (int)n, last);
	if (btif->clk_on)
		dev_err(cs->dev,
			"BTIF: LSR %#x, DMA ready %d, TX flag %#x flush %u valid %u, RX flag %#x valid %u\n",
			readl(btif->base + BTIF_LSR), btif_dma_ready(btif),
			readl(btif->tx_dma + VFF_INT_FLAG),
			readl(btif->tx_dma + VFF_FLUSH),
			readl(btif->tx_dma + VFF_VALID_SIZE),
			readl(btif->rx_dma + VFF_INT_FLAG),
			readl(btif->rx_dma + VFF_VALID_SIZE));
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

int connsys_btif_init(struct mtk_connsys *cs, struct platform_device *pdev)
{
	struct connsys_btif *btif = &cs->btif;
	struct device *dev = &pdev->dev;
	void *ring;
	int ret;

	btif->base = devm_platform_ioremap_resource_byname(pdev, "btif");
	if (IS_ERR(btif->base))
		return PTR_ERR(btif->base);
	btif->tx_dma = devm_platform_ioremap_resource_byname(pdev, "btif-tx-dma");
	if (IS_ERR(btif->tx_dma))
		return PTR_ERR(btif->tx_dma);
	btif->rx_dma = devm_platform_ioremap_resource_byname(pdev, "btif-rx-dma");
	if (IS_ERR(btif->rx_dma))
		return PTR_ERR(btif->rx_dma);

	btif->clks[0].id = "btif";
	btif->clks[1].id = "ap-dma";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(btif->clks), btif->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the BTIF clocks\n");

	btif->tx_irq = platform_get_irq_byname(pdev, "btif-tx-dma");
	if (btif->tx_irq < 0)
		return btif->tx_irq;
	btif->rx_irq = platform_get_irq_byname(pdev, "btif-rx-dma");
	if (btif->rx_irq < 0)
		return btif->rx_irq;

	spin_lock_init(&btif->tx_lock);
	init_waitqueue_head(&btif->tx_wait);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret)
		return ret;
	ring = dmam_alloc_coherent(dev, BTIF_TX_RING_SIZE, &btif->tx_ring_dma,
				   GFP_KERNEL);
	if (!ring)
		return -ENOMEM;
	ret = kfifo_init(&btif->tx_fifo, ring, BTIF_TX_RING_SIZE);
	if (ret)
		return ret;
	btif->rx_ring = dmam_alloc_coherent(dev, BTIF_RX_RING_SIZE,
					    &btif->rx_ring_dma, GFP_KERNEL);
	if (!btif->rx_ring)
		return -ENOMEM;

	ret = devm_request_irq(dev, btif->tx_irq, btif_tx_irq, IRQF_NO_AUTOEN,
			       "connsys-btif-tx", cs);
	if (ret)
		return ret;

	return devm_request_threaded_irq(dev, btif->rx_irq, btif_rx_irq,
					 btif_rx_thread, IRQF_NO_AUTOEN,
					 "connsys-btif-rx", cs);
}
