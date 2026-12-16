/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MUSB queue management unit (QMU) for peripheral endpoints
 */

#ifndef __MUSB_MTK_QMU_H__
#define __MUSB_MTK_QMU_H__

#include <linux/interrupt.h>
#include <linux/types.h>

struct dentry;
struct musb;
struct musb_ep;
struct musb_request;

/* A peripheral endpoint's ring of GPDs */
struct musb_qmu_ring {
	void		*gpd;		/* QMU_RING_SLOTS GPDs */
	dma_addr_t	dma;
	unsigned int	enq;		/* slot of the terminating GPD */
	unsigned int	deq;		/* oldest slot not given back yet */
	bool		enabled;
};

/* How much of a request has been handed to the QMU */
enum musb_qmu_req_state {
	MUSB_QMU_REQ_IDLE,		/* nothing yet */
	MUSB_QMU_REQ_PARTIAL,		/* part of its buffer */
	MUSB_QMU_REQ_ARMED,		/* all of its buffer */
};

#if IS_ENABLED(CONFIG_USB_MUSB_MEDIATEK_QMU)

int musb_qmu_init(struct musb *musb);
void musb_qmu_exit(struct musb *musb);
void musb_qmu_ep_enable(struct musb_ep *ep);
void musb_qmu_ep_disable(struct musb_ep *ep);
void musb_qmu_queue(struct musb_ep *ep, struct musb_request *req);
void musb_qmu_dequeue(struct musb_ep *ep, struct musb_request *req);

#else

static inline int musb_qmu_init(struct musb *musb)
{
	return 0;
}

static inline void musb_qmu_exit(struct musb *musb)
{
}

static inline void musb_qmu_ep_enable(struct musb_ep *ep)
{
}

static inline void musb_qmu_ep_disable(struct musb_ep *ep)
{
}

static inline void musb_qmu_queue(struct musb_ep *ep, struct musb_request *req)
{
}

static inline void musb_qmu_dequeue(struct musb_ep *ep,
				    struct musb_request *req)
{
}

#endif

#if IS_ENABLED(CONFIG_USB_MUSB_MEDIATEK_QMU) && IS_ENABLED(CONFIG_DEBUG_FS)
void musb_qmu_debugfs_init(struct musb *musb, struct dentry *root);
#else
static inline void musb_qmu_debugfs_init(struct musb *musb,
					 struct dentry *root)
{
}
#endif

/* Called by the glue for the QMU's interrupt, with IRQs disabled */
irqreturn_t musb_qmu_interrupt(struct musb *musb);

#endif /* __MUSB_MTK_QMU_H__ */
