// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MUSB queue management unit (QMU) for peripheral endpoints
 *
 * The QMU of MediaTek's MUSB controllers moves the data of whole requests
 * between memory and the endpoint FIFOs on its own. Each endpoint and
 * direction has a queue that follows a chain of general purpose descriptors
 * (GPDs), each giving one buffer, and interrupts when it is done with one.
 * Bulk transfers then cost an interrupt per request instead of the two per
 * packet that the Inventra DMA engine needs, and the endpoint never waits
 * for the CPU between packets.
 *
 * The GPDs of an endpoint are kept in a ring. The QMU owns the GPDs whose
 * HWO bit is set; it stops at the first GPD it does not own, the terminator,
 * and continues from there when told to resume. Requests are given GPDs in
 * the order they are queued. One whose buffer does not fit in a GPD gets
 * several. An OUT request is only given its next GPD once the previous one
 * is full, so that a short packet can never leave GPDs of the request armed
 * to receive the data of the requests after it.
 */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/usb/gadget.h>

#include "musb_core.h"
#include "musb_mtk_qmu.h"

/* QMU registers, from the controller base */
#define MTK_QMU_QCR0		0x800
#define MTK_QMU_QCR2		0x808
#define MTK_QMU_QCR3		0x80c
#define MTK_QMU_RQCSR(n)	(0x810 + 0x10 * ((n) - 1))
#define MTK_QMU_RQSAR(n)	(0x814 + 0x10 * ((n) - 1))
#define MTK_QMU_RQCPR(n)	(0x818 + 0x10 * ((n) - 1))
#define MTK_QMU_TQCSR(n)	(0xa00 + 0x10 * ((n) - 1))
#define MTK_QMU_TQSAR(n)	(0xa04 + 0x10 * ((n) - 1))
#define MTK_QMU_TQCPR(n)	(0xa08 + 0x10 * ((n) - 1))
#define MTK_QMU_USBGCSR		0xb00
#define MTK_QMU_QISAR		0xc00
#define MTK_QMU_QIMR		0xc04
#define MTK_QMU_QIMCR		0xc08
#define MTK_QMU_QIMSR		0xc0c
#define MTK_QMU_IOCDISR		0xc30
#define MTK_QMU_GPZCR		0xc34
#define MTK_QMU_RQEIR		0xc90
#define MTK_QMU_RQEIMR		0xc94
#define MTK_QMU_RQEIMCR		0xc98
#define MTK_QMU_RQEIMSR		0xc9c
#define MTK_QMU_REPEIR		0xca0
#define MTK_QMU_REPEIMR		0xca4
#define MTK_QMU_REPEIMCR	0xca8
#define MTK_QMU_REPEIMSR	0xcac
#define MTK_QMU_TQEIR		0xcb0
#define MTK_QMU_TQEIMR		0xcb4
#define MTK_QMU_TQEIMCR		0xcb8
#define MTK_QMU_TQEIMSR		0xcbc
#define MTK_QMU_TEPEIR		0xcc0
#define MTK_QMU_TEPEIMR		0xcc4
#define MTK_QMU_TEPEIMCR	0xcc8
#define MTK_QMU_TEPEIMSR	0xccc

/* Control of DMA channel 0, whose burst setting the QMU uses */
#define MTK_QMU_DMA_CNTL0	0x204
#define MTK_QMU_DMA_BURST	GENMASK(10, 9)	/* INCR16 */

/* xQCSR(n) */
#define QCSR_START		BIT(0)
#define QCSR_RESUME		BIT(1)
#define QCSR_STOP		BIT(2)
#define QCSR_ACTIVE		BIT(15)

/* QCR0: check the GPD checksums */
#define QCR0_RQ_CS(n)		BIT((n) - 1)
#define QCR0_TQ_CS(n)		BIT(16 + (n) - 1)
/* QCR2: send a ZLP after a GPD with the ZLP flag; or after every full one */
#define QCR2_TQ_GPD_ZLP(n)	BIT(8 + (n) - 1)
#define QCR2_TX_ZLP(n)		BIT(24 + (n) - 1)
/* QCR3: a received ZLP completes the GPD; or is reported as an error */
#define QCR3_RX_COZ(n)		BIT(8 + (n) - 1)
#define QCR3_RX_ZLP(n)		BIT(24 + (n) - 1)

#define USBGCSR_TX_EN(n)	BIT((n) - 1)
#define USBGCSR_RX_EN(n)	BIT(16 + (n) - 1)

/* QISAR and its masks */
#define QI_TX_DONE(n)		BIT((n) - 1)
#define QI_RX_DONE(n)		BIT(8 + (n) - 1)
#define QI_TQ_EMPTY		BIT(16)
#define QI_RQ_EMPTY		BIT(17)
#define QI_RXQ_ERR		BIT(25)
#define QI_RXEP_ERR		BIT(26)
#define QI_TXQ_ERR		BIT(27)
#define QI_TXEP_ERR		BIT(28)
#define QI_ERRORS		(QI_RXQ_ERR | QI_RXEP_ERR | QI_TXQ_ERR | \
				 QI_TXEP_ERR)

/* RQEIR, TQEIR, REPEIR, TEPEIR and their masks */
#define RQE_CS(n)		BIT((n) - 1)
#define RQE_LEN(n)		BIT(8 + (n) - 1)
#define RQE_ZLP(n)		BIT(24 + (n) - 1)
#define TQE_BD_CS(n)		BIT((n) - 1)
#define TQE_CS(n)		BIT(8 + (n) - 1)
#define TQE_LEN(n)		BIT(16 + (n) - 1)
#define EPE(n)			BIT((n) - 1)

/* General purpose descriptor */
struct musb_qmu_gpd {
	u8	flags;
	u8	checksum;
	__le16	rx_room;	/* OUT: size of the buffer */
	__le32	next;
	__le32	buffer;
	__le16	len;		/* IN: bytes to send; OUT: bytes received */
	u8	ext_len;
	u8	tx_flags;
} __packed;

#define GPD_HWO			BIT(0)
#define GPD_IOC			BIT(7)
#define GPD_TX_ZLP		BIT(5)

#define QMU_GPD_LEN_MAX		0xffff
/* The GPDs of a ring are kept a cache line apart, as MediaTek does */
#define QMU_GPD_STRIDE		64
#define QMU_RING_SLOTS		64
#define QMU_RING_SIZE		(QMU_GPD_STRIDE * QMU_RING_SLOTS)

static_assert(sizeof(struct musb_qmu_gpd) == 16);

static struct musb_qmu_gpd *qmu_gpd(struct musb_qmu_ring *ring,
				    unsigned int slot)
{
	return ring->gpd + slot * QMU_GPD_STRIDE;
}

static u32 qmu_gpd_dma(struct musb_qmu_ring *ring, unsigned int slot)
{
	return ring->dma + slot * QMU_GPD_STRIDE;
}

static unsigned int qmu_next(unsigned int slot)
{
	return (slot + 1) % QMU_RING_SLOTS;
}

/* How far a slot is from the oldest one not given back yet */
static unsigned int qmu_dist(struct musb_qmu_ring *ring, unsigned int slot)
{
	return (slot + QMU_RING_SLOTS - ring->deq) % QMU_RING_SLOTS;
}

/* GPDs that can be armed; the terminator is never one */
static unsigned int qmu_free(struct musb_qmu_ring *ring)
{
	return QMU_RING_SLOTS - 1 - qmu_dist(ring, ring->enq);
}

static u8 qmu_epnum(struct musb_ep *ep)
{
	return ep->current_epnum;
}

static u32 qmu_qcsr(struct musb_ep *ep)
{
	u8 n = qmu_epnum(ep);

	return ep->is_in ? MTK_QMU_TQCSR(n) : MTK_QMU_RQCSR(n);
}

static void qmu_setbits(void __iomem *mbase, u32 reg, u32 bits)
{
	musb_writel(mbase, reg, musb_readl(mbase, reg) | bits);
}

static void qmu_clrbits(void __iomem *mbase, u32 reg, u32 bits)
{
	musb_writel(mbase, reg, musb_readl(mbase, reg) & ~bits);
}

/* The slot the QMU is at, or QMU_RING_SLOTS if it is not in the ring */
static unsigned int qmu_cur_slot(struct musb_ep *ep)
{
	struct musb_qmu_ring *ring = ep->qmu;
	u8 n = qmu_epnum(ep);
	u32 cur, off;

	cur = musb_readl(ep->musb->mregs,
			 ep->is_in ? MTK_QMU_TQCPR(n) : MTK_QMU_RQCPR(n));
	off = cur - ring->dma;
	if (cur < ring->dma || off >= QMU_RING_SIZE || off % QMU_GPD_STRIDE)
		return QMU_RING_SLOTS;

	return off / QMU_GPD_STRIDE;
}

/* How far the QMU is from the oldest slot not given back yet */
static unsigned int qmu_cur_dist(struct musb_ep *ep)
{
	unsigned int cur = qmu_cur_slot(ep);

	return cur < QMU_RING_SLOTS ? qmu_dist(ep->qmu, cur) : 0;
}

/*
 * Takes the first GPD of an armed request back from the QMU, which then
 * stops in front of the request.
 */
static void qmu_fence(struct musb_ep *ep, struct musb_request *req)
{
	qmu_gpd(ep->qmu, req->qmu_first)->flags &= ~GPD_HWO;
	req->qmu_fenced = true;
}

/* Whether the QMU stops in front of the request, at the slot */
static bool qmu_fenced(struct musb_request *req, unsigned int slot)
{
	return req->qmu_fenced && req->qmu_gpds && slot == req->qmu_first;
}

static bool qmu_active(struct musb_ep *ep)
{
	return musb_readl(ep->musb->mregs, qmu_qcsr(ep)) & QCSR_ACTIVE;
}

static void qmu_resume(struct musb_ep *ep)
{
	void __iomem *mbase = ep->musb->mregs;
	u32 qcsr = qmu_qcsr(ep);

	musb_writel(mbase, qcsr, QCSR_RESUME);
	/* A queue that has just gone idle can miss a resume */
	if (!(musb_readl(mbase, qcsr) & QCSR_ACTIVE))
		musb_writel(mbase, qcsr, QCSR_RESUME);
}

static int qmu_resume_work(struct musb *musb, void *data)
{
	struct musb_ep *ep = data;

	if (ep->qmu->enabled)
		qmu_resume(ep);

	return 0;
}

static void qmu_stop(struct musb_ep *ep)
{
	void __iomem *mbase = ep->musb->mregs;
	u32 qcsr = qmu_qcsr(ep);
	u32 val;

	if (!qmu_active(ep))
		return;

	musb_writel(mbase, qcsr, QCSR_STOP);
	if (readl_poll_timeout_atomic(mbase + qcsr, val, !(val & QCSR_ACTIVE),
				      1, 1000))
		dev_err(ep->musb->controller, "%s: QMU did not stop\n",
			ep->name);
}

/* Restarts the stopped queue at the oldest slot not given back yet */
static void qmu_start(struct musb_ep *ep)
{
	struct musb_qmu_ring *ring = ep->qmu;
	void __iomem *mbase = ep->musb->mregs;
	void __iomem *epio = ep->hw_ep->regs;
	u8 n = qmu_epnum(ep);
	u16 csr;

	if (ep->is_in) {
		csr = musb_readw(epio, MUSB_TXCSR);
		csr |= MUSB_TXCSR_DMAENAB | MUSB_TXCSR_P_WZC_BITS;
		csr &= ~MUSB_TXCSR_TXPKTRDY;
		musb_writew(epio, MUSB_TXCSR, csr);
		musb_writel(mbase, MTK_QMU_TQSAR(n),
			    qmu_gpd_dma(ring, ring->deq));
	} else {
		csr = musb_readw(epio, MUSB_RXCSR);
		csr |= MUSB_RXCSR_DMAENAB | MUSB_RXCSR_P_WZC_BITS;
		musb_writew(epio, MUSB_RXCSR, csr);
		musb_writel(mbase, MTK_QMU_RQSAR(n),
			    qmu_gpd_dma(ring, ring->deq));
	}
	musb_writel(mbase, qmu_qcsr(ep), QCSR_START);
}

static void qmu_flush_fifo(struct musb_ep *ep)
{
	void __iomem *epio = ep->hw_ep->regs;
	u16 csr;

	if (ep->is_in) {
		csr = musb_readw(epio, MUSB_TXCSR);
		if (!(csr & MUSB_TXCSR_FIFONOTEMPTY))
			return;
		csr |= MUSB_TXCSR_FLUSHFIFO | MUSB_TXCSR_P_WZC_BITS;
		csr &= ~MUSB_TXCSR_TXPKTRDY;
		musb_writew(epio, MUSB_TXCSR, csr);
		musb_writew(epio, MUSB_TXCSR, csr);
	} else {
		csr = musb_readw(epio, MUSB_RXCSR);
		if (!(csr & MUSB_RXCSR_RXPKTRDY))
			return;
		csr |= MUSB_RXCSR_FLUSHFIFO | MUSB_RXCSR_P_WZC_BITS;
		musb_writew(epio, MUSB_RXCSR, csr);
		musb_writew(epio, MUSB_RXCSR, csr);
	}
}

/* Hands a buffer to the QMU in the terminating GPD, and adds a new one */
static void qmu_arm_gpd(struct musb_ep *ep, dma_addr_t buf, u32 len, bool zlp)
{
	struct musb_qmu_ring *ring = ep->qmu;
	unsigned int slot = ring->enq;
	unsigned int next = qmu_next(slot);
	struct musb_qmu_gpd *gpd = qmu_gpd(ring, slot);
	const u8 *bytes = (const u8 *)gpd;
	u8 sum = GPD_HWO;
	int i;

	WARN_ON_ONCE(upper_32_bits(buf));

	memset(qmu_gpd(ring, next), 0, sizeof(*gpd));

	gpd->flags = GPD_IOC;
	gpd->checksum = 0;
	gpd->next = cpu_to_le32(qmu_gpd_dma(ring, next));
	gpd->buffer = cpu_to_le32(lower_32_bits(buf));
	gpd->ext_len = 0;
	if (ep->is_in) {
		gpd->rx_room = 0;
		gpd->len = cpu_to_le16(len);
		gpd->tx_flags = zlp ? GPD_TX_ZLP : 0;
	} else {
		gpd->rx_room = cpu_to_le16(len);
		gpd->len = 0;
		gpd->tx_flags = 0;
	}

	/* The bytes of a GPD the QMU owns add up to 0xff */
	for (i = 0; i < sizeof(*gpd); i++)
		sum += bytes[i];
	gpd->checksum = 0xff - sum;

	/* The QMU may only see the GPD as its own once it is complete */
	dma_wmb();
	gpd->flags |= GPD_HWO;

	ring->enq = next;
}

/*
 * Hands the queued requests to the QMU, as far as there are GPDs for them.
 * Returns whether anything was armed.
 */
static bool qmu_fill(struct musb_ep *ep)
{
	struct musb_qmu_ring *ring = ep->qmu;
	u32 maxp = max_t(u32, ep->packet_sz, 1);
	u32 chunk_max = rounddown(QMU_GPD_LEN_MAX, maxp);
	struct musb_request *req;
	bool armed = false;

	if (!ring->enabled)
		return false;

	list_for_each_entry(req, &ep->req_list, list) {
		struct usb_request *r = &req->request;

		/* Armed already, or waiting to be given back */
		if (req->qmu_state == MUSB_QMU_REQ_ARMED || req->qmu_status)
			continue;
		/* The rest of an OUT request waits for its armed part */
		if (!ep->is_in && req->qmu_gpds)
			return armed;

		for (;;) {
			u32 left = r->length - req->qmu_armed;
			u32 len = min(left, chunk_max);
			bool last = len == left;
			bool zlp = false;

			if (!qmu_free(ring))
				return armed;

			if (ep->is_in && last)
				zlp = !r->length ||
				      (r->zero && !(r->length % maxp));

			if (!req->qmu_gpds)
				req->qmu_first = ring->enq;
			/* A request without data has no buffer mapped */
			qmu_arm_gpd(ep, r->length ? r->dma + req->qmu_armed : 0,
				    len, zlp);
			req->qmu_armed += len;
			req->qmu_gpds++;
			armed = true;

			if (last) {
				req->qmu_state = MUSB_QMU_REQ_ARMED;
				break;
			}
			req->qmu_state = MUSB_QMU_REQ_PARTIAL;
			/* OUT requests behind this one would get its data */
			if (!ep->is_in)
				return armed;
		}
	}

	return armed;
}

/*
 * Gives back the requests the QMU is done with. Drops the lock while giving
 * them back.
 */
static void qmu_reap(struct musb_ep *ep)
{
	struct musb_qmu_ring *ring = ep->qmu;

	while (ring->enabled && ring->deq != ring->enq) {
		unsigned int slot = ring->deq;
		struct musb_qmu_gpd *gpd = qmu_gpd(ring, slot);
		struct musb_request *req = next_request(ep);
		bool done;
		int status;
		u16 len;

		/*
		 * The QMU gives a GPD back by clearing its HWO bit, and it
		 * is done with it once it has moved on to the next one.
		 */
		if ((gpd->flags & GPD_HWO) || qmu_cur_slot(ep) == slot)
			break;
		if (WARN_ON_ONCE(!req || !req->qmu_gpds)) {
			ring->deq = qmu_next(slot);
			continue;
		}
		/* Taken back from the QMU, not done by it */
		if (qmu_fenced(req, slot))
			break;
		/* Read the rest of the GPD after the QMU gave it back */
		dma_rmb();

		len = le16_to_cpu(gpd->len);
		ring->deq = qmu_next(slot);
		req->qmu_gpds--;
		req->qmu_first = ring->deq;
		req->request.actual += len;

		status = req->qmu_status;
		done = !req->qmu_gpds &&
		       (req->qmu_state == MUSB_QMU_REQ_ARMED || status);
		/* All its data, or a short packet ending an OUT transfer */
		if ((done && req->qmu_state == MUSB_QMU_REQ_ARMED) ||
		    (!ep->is_in && len < le16_to_cpu(gpd->rx_room))) {
			done = true;
			status = 0;
		}

		if (done)
			musb_g_giveback(ep, &req->request, status);
	}
}

/*
 * Rearms the stopped queue from the oldest slot not given back yet, without
 * the requests that were dequeued or failed, and then gives those back.
 */
static void qmu_rewind(struct musb_ep *ep)
{
	struct musb_qmu_ring *ring = ep->qmu;
	struct musb_request *req, *tmp;
	LIST_HEAD(dropped);

	ring->enq = ring->deq;
	memset(qmu_gpd(ring, ring->enq), 0, sizeof(struct musb_qmu_gpd));

	list_for_each_entry_safe(req, tmp, &ep->req_list, list) {
		if (req->qmu_status) {
			list_move_tail(&req->list, &dropped);
			continue;
		}
		req->qmu_gpds = 0;
		req->qmu_fenced = false;
		req->qmu_armed = req->request.actual;
		req->qmu_state = req->qmu_armed ? MUSB_QMU_REQ_PARTIAL :
						  MUSB_QMU_REQ_IDLE;
	}

	/* Drop what the QMU loaded of an IN request that is going away */
	if (ep->is_in && !list_empty(&dropped))
		qmu_flush_fifo(ep);

	qmu_fill(ep);
	qmu_start(ep);

	list_for_each_entry_safe(req, tmp, &dropped, list)
		musb_g_giveback(ep, &req->request, req->qmu_status);
}

/* Finishes the requests the QMU is done with and arms the next ones */
static void qmu_service(struct musb_ep *ep)
{
	struct musb_qmu_ring *ring = ep->qmu;
	struct musb_request *req;

	if (!ring->enabled)
		return;

	qmu_reap(ep);
	if (!ring->enabled)
		return;

	/*
	 * Done with everything in front of the GPD that fences off a
	 * dequeued request? The QMU never takes that GPD, so the queue can
	 * be stopped there and rearmed without the request.
	 */
	req = next_request(ep);
	if (req && qmu_fenced(req, ring->deq)) {
		qmu_stop(ep);
		qmu_rewind(ep);
		return;
	}

	if (qmu_fill(ep))
		qmu_resume(ep);
}

/* The QMU stopped on an error in the request at the head of the queue */
static void qmu_fail(struct musb_ep *ep, int status)
{
	struct musb_request *req;

	if (!ep->qmu || !ep->qmu->enabled)
		return;

	qmu_stop(ep);
	qmu_reap(ep);
	if (!ep->qmu->enabled)
		return;

	req = next_request(ep);
	if (req && !req->qmu_status)
		req->qmu_status = status;
	/* Drop the packet that did not fit */
	if (!ep->is_in)
		qmu_flush_fifo(ep);

	qmu_rewind(ep);
}

static void qmu_errors(struct musb *musb, u32 status)
{
	struct device *dev = musb->controller;
	void __iomem *mbase = musb->mregs;
	u32 rq = 0, tq = 0, rep = 0, tep = 0;
	u8 n;

	if (status & QI_RXQ_ERR) {
		rq = musb_readl(mbase, MTK_QMU_RQEIR) &
		     ~musb_readl(mbase, MTK_QMU_RQEIMR);
		musb_writel(mbase, MTK_QMU_RQEIR, rq);
	}
	if (status & QI_TXQ_ERR) {
		tq = musb_readl(mbase, MTK_QMU_TQEIR) &
		     ~musb_readl(mbase, MTK_QMU_TQEIMR);
		musb_writel(mbase, MTK_QMU_TQEIR, tq);
	}
	if (status & QI_RXEP_ERR) {
		rep = musb_readl(mbase, MTK_QMU_REPEIR) &
		      ~musb_readl(mbase, MTK_QMU_REPEIMR);
		musb_writel(mbase, MTK_QMU_REPEIR, rep);
	}
	if (status & QI_TXEP_ERR) {
		tep = musb_readl(mbase, MTK_QMU_TEPEIR) &
		      ~musb_readl(mbase, MTK_QMU_TEPEIMR);
		musb_writel(mbase, MTK_QMU_TEPEIR, tep);
	}

	for (n = 1; n < musb->nr_endpoints; n++) {
		struct musb_hw_ep *hw_ep = &musb->endpoints[n];

		if (rq & RQE_LEN(n)) {
			dev_warn_ratelimited(dev, "%s: packet larger than the request\n",
					     hw_ep->ep_out.name);
			qmu_fail(&hw_ep->ep_out, -EOVERFLOW);
		} else if ((rq & RQE_CS(n)) || (rep & EPE(n))) {
			dev_err_ratelimited(dev, "%s: QMU error (queue %#x, endpoint %#x)\n",
					    hw_ep->ep_out.name, rq, rep);
			qmu_fail(&hw_ep->ep_out, -EIO);
		}

		if ((tq & (TQE_LEN(n) | TQE_CS(n) | TQE_BD_CS(n))) ||
		    (tep & EPE(n))) {
			dev_err_ratelimited(dev, "%s: QMU error (queue %#x, endpoint %#x)\n",
					    hw_ep->ep_in.name, tq, tep);
			qmu_fail(&hw_ep->ep_in, -EIO);
		}
	}
}

irqreturn_t musb_qmu_interrupt(struct musb *musb)
{
	void __iomem *mbase = musb->mregs;
	unsigned long flags;
	u32 status;
	u8 n;

	spin_lock_irqsave(&musb->lock, flags);

	status = musb_readl(mbase, MTK_QMU_QISAR);
	musb_writel(mbase, MTK_QMU_QISAR, status);
	status &= ~musb_readl(mbase, MTK_QMU_QIMR);
	if (!status) {
		spin_unlock_irqrestore(&musb->lock, flags);
		return IRQ_NONE;
	}

	/* An error stops its queue at the GPD it happened in */
	if (status & QI_ERRORS)
		qmu_errors(musb, status);

	for (n = 1; n < musb->nr_endpoints; n++) {
		struct musb_hw_ep *hw_ep = &musb->endpoints[n];

		if ((status & QI_TX_DONE(n)) && hw_ep->ep_in.qmu)
			qmu_service(&hw_ep->ep_in);
		if ((status & QI_RX_DONE(n)) && hw_ep->ep_out.qmu)
			qmu_service(&hw_ep->ep_out);
	}

	spin_unlock_irqrestore(&musb->lock, flags);

	return IRQ_HANDLED;
}
EXPORT_SYMBOL_GPL(musb_qmu_interrupt);

/*
 * Context: controller locked, IRQs blocked, endpoint registers set up.
 */
void musb_qmu_ep_enable(struct musb_ep *ep)
{
	struct musb *musb = ep->musb;
	struct musb_qmu_ring *ring = ep->qmu;
	void __iomem *mbase = musb->mregs;
	void __iomem *epio = ep->hw_ep->regs;
	bool iso = ep->type == USB_ENDPOINT_XFER_ISOC;
	u8 n = qmu_epnum(ep);

	/* Interrupt for the GPDs with IOC set */
	musb_writel(mbase, MTK_QMU_IOCDISR, 0);
	musb_writew(mbase, MTK_QMU_DMA_CNTL0,
		    musb_readw(mbase, MTK_QMU_DMA_CNTL0) | MTK_QMU_DMA_BURST);

	ring->enq = 0;
	ring->deq = 0;
	memset(qmu_gpd(ring, 0), 0, sizeof(struct musb_qmu_gpd));

	if (ep->is_in) {
		musb_writew(epio, MUSB_TXCSR,
			    MUSB_TXCSR_MODE | MUSB_TXCSR_DMAENAB |
			    (iso ? MUSB_TXCSR_P_ISO : 0));
		/* The QMU's interrupts take the place of the endpoint's */
		musb->qmu_txmask |= BIT(n);
		musb->intrtxe &= ~BIT(n);
		musb_writew(mbase, MUSB_INTRTXE, musb->intrtxe);

		musb_writel(mbase, MTK_QMU_TQSAR(n), qmu_gpd_dma(ring, 0));
		qmu_setbits(mbase, MTK_QMU_USBGCSR, USBGCSR_TX_EN(n));
		qmu_setbits(mbase, MTK_QMU_QCR0, QCR0_TQ_CS(n));
		qmu_clrbits(mbase, MTK_QMU_QCR2, QCR2_TX_ZLP(n));
		qmu_setbits(mbase, MTK_QMU_QCR2, QCR2_TQ_GPD_ZLP(n));
		/* Allow GPDs without data, to send a lone ZLP */
		musb_writeb(mbase, MTK_QMU_GPZCR,
			    musb_readb(mbase, MTK_QMU_GPZCR) | BIT(n - 1));

		musb_writel(mbase, MTK_QMU_QIMCR,
			    QI_TX_DONE(n) | QI_TXQ_ERR | QI_TXEP_ERR);
		musb_writel(mbase, MTK_QMU_QIMSR, QI_TQ_EMPTY);
		musb_writel(mbase, MTK_QMU_TQEIMCR,
			    TQE_LEN(n) | TQE_CS(n) | TQE_BD_CS(n));
		musb_writel(mbase, MTK_QMU_TEPEIMCR, EPE(n));
	} else {
		musb_writew(epio, MUSB_RXCSR,
			    MUSB_RXCSR_DMAENAB | (iso ? MUSB_RXCSR_P_ISO : 0));
		musb->qmu_rxmask |= BIT(n);
		musb->intrrxe &= ~BIT(n);
		musb_writew(mbase, MUSB_INTRRXE, musb->intrrxe);

		musb_writel(mbase, MTK_QMU_RQSAR(n), qmu_gpd_dma(ring, 0));
		qmu_setbits(mbase, MTK_QMU_USBGCSR, USBGCSR_RX_EN(n));
		qmu_setbits(mbase, MTK_QMU_QCR0, QCR0_RQ_CS(n));
		qmu_clrbits(mbase, MTK_QMU_QCR3, QCR3_RX_ZLP(n));
		qmu_setbits(mbase, MTK_QMU_QCR3, QCR3_RX_COZ(n));

		musb_writel(mbase, MTK_QMU_QIMCR,
			    QI_RX_DONE(n) | QI_RXQ_ERR | QI_RXEP_ERR);
		musb_writel(mbase, MTK_QMU_QIMSR, QI_RQ_EMPTY);
		musb_writel(mbase, MTK_QMU_RQEIMCR, RQE_LEN(n) | RQE_CS(n));
		musb_writel(mbase, MTK_QMU_RQEIMSR, RQE_ZLP(n));
		musb_writel(mbase, MTK_QMU_REPEIMCR, EPE(n));
	}

	ring->enabled = true;
	/* Make sure the setup is done before the queue starts */
	mb();
	musb_writel(mbase, qmu_qcsr(ep), QCSR_START);
}

/*
 * Stops the endpoint's queue; its requests stay queued, to be given back.
 * Context: controller locked, IRQs blocked.
 */
void musb_qmu_ep_disable(struct musb_ep *ep)
{
	struct musb *musb = ep->musb;
	struct musb_qmu_ring *ring = ep->qmu;
	void __iomem *mbase = musb->mregs;
	void __iomem *epio = ep->hw_ep->regs;
	struct musb_request *req;
	u8 n = qmu_epnum(ep);
	u16 csr;

	if (!ring->enabled)
		return;
	ring->enabled = false;

	qmu_stop(ep);
	qmu_flush_fifo(ep);

	if (ep->is_in) {
		musb->qmu_txmask &= ~BIT(n);
		musb_writel(mbase, MTK_QMU_TQSAR(n), 0);
		qmu_clrbits(mbase, MTK_QMU_USBGCSR, USBGCSR_TX_EN(n));
		qmu_clrbits(mbase, MTK_QMU_QCR0, QCR0_TQ_CS(n));
		qmu_clrbits(mbase, MTK_QMU_QCR2,
			    QCR2_TQ_GPD_ZLP(n) | QCR2_TX_ZLP(n));
		musb_writeb(mbase, MTK_QMU_GPZCR,
			    musb_readb(mbase, MTK_QMU_GPZCR) & ~BIT(n - 1));
		musb_writel(mbase, MTK_QMU_QIMSR, QI_TX_DONE(n));
		musb_writel(mbase, MTK_QMU_TQEIMSR,
			    TQE_LEN(n) | TQE_CS(n) | TQE_BD_CS(n));
		musb_writel(mbase, MTK_QMU_TEPEIMSR, EPE(n));
		musb_writel(mbase, MTK_QMU_QISAR, QI_TX_DONE(n));

		csr = musb_readw(epio, MUSB_TXCSR);
		csr &= ~(MUSB_TXCSR_DMAENAB | MUSB_TXCSR_TXPKTRDY);
		musb_writew(epio, MUSB_TXCSR, csr | MUSB_TXCSR_P_WZC_BITS);
	} else {
		musb->qmu_rxmask &= ~BIT(n);
		musb_writel(mbase, MTK_QMU_RQSAR(n), 0);
		qmu_clrbits(mbase, MTK_QMU_USBGCSR, USBGCSR_RX_EN(n));
		qmu_clrbits(mbase, MTK_QMU_QCR0, QCR0_RQ_CS(n));
		qmu_clrbits(mbase, MTK_QMU_QCR3, QCR3_RX_COZ(n));
		musb_writel(mbase, MTK_QMU_QIMSR, QI_RX_DONE(n));
		musb_writel(mbase, MTK_QMU_RQEIMSR,
			    RQE_LEN(n) | RQE_CS(n) | RQE_ZLP(n));
		musb_writel(mbase, MTK_QMU_REPEIMSR, EPE(n));
		musb_writel(mbase, MTK_QMU_QISAR, QI_RX_DONE(n));

		csr = musb_readw(epio, MUSB_RXCSR);
		csr &= ~MUSB_RXCSR_DMAENAB;
		musb_writew(epio, MUSB_RXCSR, csr | MUSB_RXCSR_P_WZC_BITS);
	}

	list_for_each_entry(req, &ep->req_list, list) {
		req->qmu_gpds = 0;
		req->qmu_fenced = false;
		req->qmu_state = MUSB_QMU_REQ_IDLE;
	}
}

/*
 * Context: controller locked, IRQs blocked; the request is on the
 * endpoint's list, with its buffer mapped.
 */
void musb_qmu_queue(struct musb_ep *ep, struct musb_request *req)
{
	req->qmu_state = MUSB_QMU_REQ_IDLE;
	req->qmu_armed = 0;
	req->qmu_gpds = 0;
	req->qmu_status = 0;
	req->qmu_fenced = false;

	if (qmu_fill(ep))
		musb_queue_resume_work(ep->musb, qmu_resume_work, ep);
}

/*
 * Context: controller locked, IRQs blocked; the request is on the
 * endpoint's list.
 */
void musb_qmu_dequeue(struct musb_ep *ep, struct musb_request *req)
{
	struct musb_qmu_ring *ring = ep->qmu;
	struct musb_request *next;
	unsigned int first, end;

	/* The QMU has nothing of it */
	if (!ring->enabled || !req->qmu_gpds) {
		musb_g_giveback(ep, &req->request, -ECONNRESET);
		if (qmu_fill(ep))
			qmu_resume(ep);
		return;
	}

	first = qmu_dist(ring, req->qmu_first);
	end = first + req->qmu_gpds;

	/*
	 * Done with what it has of it already: given back as it is once
	 * reaped, or as it was cut short if it is not all armed.
	 */
	if (qmu_cur_dist(ep) >= end) {
		if (req->qmu_state != MUSB_QMU_REQ_ARMED)
			req->qmu_status = -ECONNRESET;
		return;
	}

	req->qmu_status = -ECONNRESET;
	if (qmu_cur_dist(ep) < first) {
		/*
		 * Fence the request off: the QMU stops in front of it once it
		 * is done with the requests before it, and the queue is
		 * rearmed without it then.
		 */
		qmu_fence(ep, req);
		/* Take the GPD back before looking where the QMU is */
		mb();
		if (qmu_cur_dist(ep) < first)
			return;
	}

	/*
	 * The QMU is on the request. Keep it from going on to the next one,
	 * whose data a restart would send or receive a second time, and stop
	 * it to rearm the queue without the request.
	 */
	next = list_is_last(&req->list, &ep->req_list) ? NULL :
	       list_next_entry(req, list);
	if (next && next->qmu_gpds)
		qmu_fence(ep, next);
	/* Take the GPD back before stopping the QMU */
	mb();
	qmu_stop(ep);
	qmu_reap(ep);
	if (ring->enabled)
		qmu_rewind(ep);
}

int musb_qmu_init(struct musb *musb)
{
	unsigned int rings = 0, i;
	struct musb_hw_ep *hw_ep;
	dma_addr_t dma;
	void *gpd;
	u8 n;

	for (n = 1; n < musb->nr_endpoints; n++) {
		hw_ep = &musb->endpoints[n];
		if (hw_ep->is_shared_fifo)
			continue;
		rings += !!hw_ep->max_packet_sz_tx + !!hw_ep->max_packet_sz_rx;
	}

	gpd = dma_alloc_coherent(musb->controller, rings * QMU_RING_SIZE,
				 &dma, GFP_KERNEL);
	if (!gpd)
		return -ENOMEM;
	if (upper_32_bits(dma + rings * QMU_RING_SIZE - 1)) {
		dma_free_coherent(musb->controller, rings * QMU_RING_SIZE,
				  gpd, dma);
		return -EINVAL;
	}

	musb->qmu_gpd = gpd;
	musb->qmu_gpd_dma = dma;
	musb->qmu_rings = rings;

	i = 0;
	for (n = 1; n < musb->nr_endpoints; n++) {
		struct musb_ep *eps[2];
		int d;

		hw_ep = &musb->endpoints[n];
		if (hw_ep->is_shared_fifo)
			continue;
		eps[0] = hw_ep->max_packet_sz_tx ? &hw_ep->ep_in : NULL;
		eps[1] = hw_ep->max_packet_sz_rx ? &hw_ep->ep_out : NULL;

		for (d = 0; d < 2; d++) {
			struct musb_qmu_ring *ring;

			if (!eps[d])
				continue;
			ring = devm_kzalloc(musb->controller, sizeof(*ring),
					    GFP_KERNEL);
			if (!ring) {
				musb_qmu_exit(musb);
				return -ENOMEM;
			}
			ring->gpd = gpd + i * QMU_RING_SIZE;
			ring->dma = dma + i * QMU_RING_SIZE;
			eps[d]->qmu = ring;
			i++;
		}
	}

	/* The QMU fails an OUT GPD that a full packet does not fit in */
	musb->g.quirk_ep_out_aligned_size = true;

	return 0;
}

void musb_qmu_exit(struct musb *musb)
{
	u8 n;

	if (!musb->qmu_gpd)
		return;

	for (n = 1; n < musb->nr_endpoints; n++) {
		musb->endpoints[n].ep_in.qmu = NULL;
		musb->endpoints[n].ep_out.qmu = NULL;
	}

	dma_free_coherent(musb->controller, musb->qmu_rings * QMU_RING_SIZE,
			  musb->qmu_gpd, musb->qmu_gpd_dma);
	musb->qmu_gpd = NULL;
}

#if IS_ENABLED(CONFIG_DEBUG_FS)
static void qmu_show_ep(struct seq_file *s, struct musb_ep *ep)
{
	struct musb_qmu_ring *ring = ep->qmu;
	struct musb_request *req;
	unsigned int slot;

	if (!ring || !ring->enabled)
		return;

	seq_printf(s, "%s: qcsr %08x cur %u deq %u enq %u csr %04x\n",
		   ep->name, musb_readl(ep->musb->mregs, qmu_qcsr(ep)),
		   qmu_cur_slot(ep), ring->deq, ring->enq,
		   musb_readw(ep->hw_ep->regs,
			      ep->is_in ? MUSB_TXCSR : MUSB_RXCSR));
	for (slot = ring->deq; slot != ring->enq; slot = qmu_next(slot)) {
		struct musb_qmu_gpd *gpd = qmu_gpd(ring, slot);

		seq_printf(s, "  gpd %2u: flags %02x room %u len %u zlp %u\n",
			   slot, gpd->flags, le16_to_cpu(gpd->rx_room),
			   le16_to_cpu(gpd->len), !!(gpd->tx_flags & GPD_TX_ZLP));
	}
	list_for_each_entry(req, &ep->req_list, list)
		seq_printf(s, "  req %u/%u armed %u gpds %u first %u state %d status %d%s\n",
			   req->request.actual, req->request.length,
			   req->qmu_armed, req->qmu_gpds, req->qmu_first,
			   req->qmu_state, req->qmu_status,
			   req->qmu_fenced ? " fenced" : "");
}

static int qmu_show(struct seq_file *s, void *unused)
{
	struct musb *musb = s->private;
	void __iomem *mbase = musb->mregs;
	unsigned long flags;
	u8 n;

	pm_runtime_get_sync(musb->controller);
	spin_lock_irqsave(&musb->lock, flags);

	seq_printf(s, "qisar %08x qimr %08x usbgcsr %08x\n",
		   musb_readl(mbase, MTK_QMU_QISAR),
		   musb_readl(mbase, MTK_QMU_QIMR),
		   musb_readl(mbase, MTK_QMU_USBGCSR));
	for (n = 1; n < musb->nr_endpoints; n++) {
		qmu_show_ep(s, &musb->endpoints[n].ep_in);
		qmu_show_ep(s, &musb->endpoints[n].ep_out);
	}

	spin_unlock_irqrestore(&musb->lock, flags);
	pm_runtime_mark_last_busy(musb->controller);
	pm_runtime_put_autosuspend(musb->controller);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(qmu);

void musb_qmu_debugfs_init(struct musb *musb, struct dentry *root)
{
	if (musb->qmu_gpd)
		debugfs_create_file("qmu", 0444, root, musb, &qmu_fops);
}
#endif
