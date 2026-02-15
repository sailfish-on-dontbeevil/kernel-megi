// SPDX-License-Identifier: GPL-2.0+
/*
 *  GDMA4740 DMAC support
 */

#include <linux/dmaengine.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/irq.h>
#include <linux/of_dma.h>
#include <linux/reset.h>
#include <linux/of_device.h>

#include "virt-dma.h"

#define GDMA_REG_SRC_ADDR(x)		(0x00 + (x) * 0x10)
#define GDMA_REG_DST_ADDR(x)		(0x04 + (x) * 0x10)

#define GDMA_REG_CTRL0(x)		(0x08 + (x) * 0x10)
#define GDMA_REG_CTRL0_TX_MASK		0xffff
#define GDMA_REG_CTRL0_TX_SHIFT		16
#define GDMA_REG_CTRL0_CURR_MASK	0xff
#define GDMA_REG_CTRL0_CURR_SHIFT	8
#define	GDMA_REG_CTRL0_SRC_ADDR_FIXED	BIT(7)
#define GDMA_REG_CTRL0_DST_ADDR_FIXED	BIT(6)
#define GDMA_REG_CTRL0_BURST_MASK	0x7
#define GDMA_REG_CTRL0_BURST_SHIFT	3
#define	GDMA_REG_CTRL0_DONE_INT		BIT(2)
#define	GDMA_REG_CTRL0_ENABLE		BIT(1)
#define GDMA_REG_CTRL0_SW_MODE          BIT(0)

#define GDMA_REG_CTRL1(x)		(0x0c + (x) * 0x10)
#define GDMA_REG_CTRL1_SEG_MASK		0xf
#define GDMA_REG_CTRL1_SEG_SHIFT	22
#define GDMA_REG_CTRL1_REQ_MASK		0x3f
#define GDMA_REG_CTRL1_SRC_REQ_SHIFT	16
#define GDMA_REG_CTRL1_DST_REQ_SHIFT	8
#define GDMA_REG_CTRL1_NEXT_MASK	0x1f
#define GDMA_REG_CTRL1_NEXT_SHIFT	3
#define GDMA_REG_CTRL1_COHERENT		BIT(2)
#define GDMA_REG_CTRL1_FAIL		BIT(1)
#define GDMA_REG_CTRL1_MASK		BIT(0)

#define GDMA_REG_UNMASK_INT		0x200
#define GDMA_REG_DONE_INT		0x204

#define GDMA_REG_GCT			0x220
#define GDMA_REG_GCT_CHAN_MASK		0x3
#define GDMA_REG_GCT_CHAN_SHIFT		3
#define GDMA_REG_GCT_VER_MASK		0x3
#define GDMA_REG_GCT_VER_SHIFT		1
#define GDMA_REG_GCT_ARBIT_RR		BIT(0)

#define GDMA_REG_REQSTS			0x2a0
#define GDMA_REG_ACKSTS			0x2a4
#define GDMA_REG_FINSTS			0x2a8

/* for MT7628 gdma registers */
#define GDMA_REG_PERF_START(x)		(0x230 + (x) * 0x8)
#define GDMA_REG_PERF_END(x)		(0x234 + (x) * 0x8)

#define GDMA_MAX_SEG_SIZE		0xffff

enum gdma_dma_transfer_size {
	GDMA_TRANSFER_SIZE_4BYTE	= 0,
	GDMA_TRANSFER_SIZE_8BYTE	= 1,
	GDMA_TRANSFER_SIZE_16BYTE	= 2,
	GDMA_TRANSFER_SIZE_32BYTE	= 3,
	GDMA_TRANSFER_SIZE_64BYTE	= 4,
};

struct gdma_dma_sg {
	dma_addr_t src_addr;
	dma_addr_t dst_addr;
	u32 len;
};

struct gdma_dma_desc {
	struct virt_dma_desc vdesc;

	enum dma_transfer_direction direction;
	bool cyclic;
	// gapless DMA is implemented via 2 HW channels tied together
	// so that there's no gap in DMA processing, this determines
	// the active HW channel (0=1 1=2)
	unsigned int hw_active;
        unsigned started;

	u32 residue;
	unsigned int n_sg;
	unsigned int next_sg;
	unsigned int done_sg;
	struct gdma_dma_sg sg[];
};

struct gdma_dmaengine_chan {
	struct virt_dma_chan vchan;
	unsigned int id; // virtual index of this channel
	unsigned int slave_id; // DMA_REQ ID of a peripheral to which this
			       // channel was allocated for

	dma_addr_t fifo_addr; // address of a peripheral FIFO
	enum gdma_dma_transfer_size burst_size;

	// current descriptor executing on this channel
	struct gdma_dma_desc *desc;
};

struct gdma_dma_dev {
	struct dma_device ddev;
	struct device_dma_parameters dma_parms;
	const struct gdma_info *info;
	void __iomem *base;
	struct tasklet_struct task;

	volatile unsigned long chan_issued;

	struct gdma_dmaengine_chan chan[];
};

struct gdma_info {
	int chancnt;
};

static struct gdma_dma_dev *gdma_dma_chan_get_dev(
	struct gdma_dmaengine_chan *chan)
{
	return container_of(chan->vchan.chan.device, struct gdma_dma_dev,
		ddev);
}

static struct gdma_dmaengine_chan *to_gdma_dma_chan(struct dma_chan *c)
{
	return container_of(c, struct gdma_dmaengine_chan, vchan.chan);
}

static struct gdma_dma_desc *to_gdma_dma_desc(struct virt_dma_desc *vdesc)
{
	return container_of(vdesc, struct gdma_dma_desc, vdesc);
}

static inline uint32_t gdma_dma_read(struct gdma_dma_dev *dma_dev,
				     unsigned int reg)
{
	return readl(dma_dev->base + reg);
}

static inline void gdma_dma_write(struct gdma_dma_dev *dma_dev,
				  unsigned int reg, uint32_t val)
{
	writel(val, dma_dev->base + reg);
}

static enum gdma_dma_transfer_size gdma_dma_maxburst(u32 maxburst)
{
	if (maxburst < 2)
		return GDMA_TRANSFER_SIZE_4BYTE;
	else if (maxburst < 4)
		return GDMA_TRANSFER_SIZE_8BYTE;
	else if (maxburst < 8)
		return GDMA_TRANSFER_SIZE_16BYTE;
	else if (maxburst < 16)
		return GDMA_TRANSFER_SIZE_32BYTE;
	else
		return GDMA_TRANSFER_SIZE_64BYTE;
}

static int gdma_dma_config(struct dma_chan *c,
			   struct dma_slave_config *config)
{
	struct gdma_dmaengine_chan *chan = to_gdma_dma_chan(c);
	struct gdma_dma_dev *dma_dev = gdma_dma_chan_get_dev(chan);

	if (config->device_fc) {
		dev_err(dma_dev->ddev.dev, "not support flow controller\n");
		return -EINVAL;
	}

	switch (config->direction) {
	case DMA_MEM_TO_DEV:
		if (config->dst_addr_width != DMA_SLAVE_BUSWIDTH_4_BYTES) {
			dev_err(dma_dev->ddev.dev, "only support 4 byte buswidth\n");
			return -EINVAL;
		}
		chan->fifo_addr = config->dst_addr;
		chan->burst_size = gdma_dma_maxburst(config->dst_maxburst);
		break;
	case DMA_DEV_TO_MEM:
		if (config->src_addr_width != DMA_SLAVE_BUSWIDTH_4_BYTES) {
			dev_err(dma_dev->ddev.dev, "only support 4 byte buswidth\n");
			return -EINVAL;
		}
		chan->fifo_addr = config->src_addr;
		chan->burst_size = gdma_dma_maxburst(config->src_maxburst);
		break;
	default:
		dev_err(dma_dev->ddev.dev, "direction type %d error\n",
			config->direction);
		return -EINVAL;
	}

	return 0;
}

static void rt3883_dump_hw_chan_regs(struct gdma_dma_dev *dma_dev, int id)
{
	dev_dbg(dma_dev->ddev.dev, "chan %d, src %08x, dst %08x, ctr0 %08x, ctr1 %08x, unmask %08x, done %08x, req %08x, ack %08x, fin %08x\n",
		id,
		gdma_dma_read(dma_dev, GDMA_REG_SRC_ADDR(id)),
		gdma_dma_read(dma_dev, GDMA_REG_DST_ADDR(id)),
		gdma_dma_read(dma_dev, GDMA_REG_CTRL0(id)),
		gdma_dma_read(dma_dev, GDMA_REG_CTRL1(id)),
		gdma_dma_read(dma_dev, GDMA_REG_UNMASK_INT),
		gdma_dma_read(dma_dev, GDMA_REG_DONE_INT),
		gdma_dma_read(dma_dev, GDMA_REG_REQSTS),
		gdma_dma_read(dma_dev, GDMA_REG_ACKSTS),
		gdma_dma_read(dma_dev, GDMA_REG_FINSTS));
}

static void gdma_prep_hw_chan(struct gdma_dma_dev *dma_dev,
			      struct gdma_dmaengine_chan *chan,
			      unsigned hw_idx, unsigned next_hw_idx,
			      struct gdma_dma_sg *sg, bool start)
{
	struct gdma_dma_desc *desc = chan->desc;
	dma_addr_t src_addr, dst_addr;
	u32 ctrl0 = 0, ctrl1 = 0;

	if (desc->direction == DMA_MEM_TO_DEV) {
		src_addr = sg->src_addr;
		dst_addr = chan->fifo_addr;
		ctrl0 = GDMA_REG_CTRL0_DST_ADDR_FIXED;
		ctrl1 = (32 << GDMA_REG_CTRL1_SRC_REQ_SHIFT) |
			(chan->slave_id << GDMA_REG_CTRL1_DST_REQ_SHIFT);
	} else if (desc->direction == DMA_DEV_TO_MEM) {
		src_addr = chan->fifo_addr;
		dst_addr = sg->dst_addr;
		ctrl0 = GDMA_REG_CTRL0_SRC_ADDR_FIXED;
		ctrl1 = (chan->slave_id << GDMA_REG_CTRL1_SRC_REQ_SHIFT) |
			(32 << GDMA_REG_CTRL1_DST_REQ_SHIFT) |
			GDMA_REG_CTRL1_COHERENT;
	} else if (desc->direction == DMA_MEM_TO_MEM) {
		src_addr = sg->src_addr;
		dst_addr = sg->dst_addr;
		ctrl0 = GDMA_REG_CTRL0_SW_MODE;
		ctrl1 = (32 << GDMA_REG_CTRL1_SRC_REQ_SHIFT) |
			(32 << GDMA_REG_CTRL1_DST_REQ_SHIFT) |
			GDMA_REG_CTRL1_COHERENT;
	} else {
		return;
	}

	dev_info(dma_dev->ddev.dev, "ch%d(%u:%u) st%d(l=%u) %08x->%08x\n", chan->id, hw_idx, next_hw_idx, start, sg->len, src_addr, dst_addr);

	ctrl0 |= (sg->len << GDMA_REG_CTRL0_TX_SHIFT) |
		 (chan->burst_size << GDMA_REG_CTRL0_BURST_SHIFT) |
		 GDMA_REG_CTRL0_DONE_INT | GDMA_REG_CTRL0_ENABLE;
	ctrl1 |= next_hw_idx << GDMA_REG_CTRL1_NEXT_SHIFT;
	ctrl1 |= (start ? 0 : GDMA_REG_CTRL1_MASK);

	gdma_dma_write(dma_dev, GDMA_REG_SRC_ADDR(hw_idx), src_addr);
	gdma_dma_write(dma_dev, GDMA_REG_DST_ADDR(hw_idx), dst_addr);
	gdma_dma_write(dma_dev, GDMA_REG_CTRL1(hw_idx), ctrl1);
	wmb();
	gdma_dma_write(dma_dev, GDMA_REG_CTRL0(hw_idx), ctrl0);
}

/*
 * We implement gapless DMA by chaining 2 HW channels together (in a loop for
 * cyclic transfers). At each interrupt we just update the currently inactive HW
 * channel.
 */
static void gdma_start_transfer(struct gdma_dma_dev *dma_dev,
			       struct gdma_dmaengine_chan *chan)
{
	struct gdma_dma_desc *desc = chan->desc;
	unsigned hw[2] = { chan->id * 2, chan->id * 2 + 1 };
	unsigned act = 0;

	if (desc->cyclic) {
		desc->next_sg %= desc->n_sg;

		if (!desc->started) {
			desc->started = 1;

			/* at the beginning we're preparing both HW channels */
			gdma_prep_hw_chan(dma_dev, chan,
					  hw[act], hw[!act],
					  &desc->sg[desc->next_sg++], 1);
		} else {
			act = desc->hw_active = !desc->hw_active;
		}

		/* prepare the inactive channel for the next round */
		gdma_prep_hw_chan(dma_dev, chan,
				  hw[!act], hw[act],
				  &desc->sg[desc->next_sg++], 0);
	} else {
		unsigned is_next_final = desc->next_sg + 1 >= desc->n_sg;

		if (desc->next_sg == 0) {
			/* at the beginning we're preparing both HW channels if
			 * needed (n_sg > 1) */
			gdma_prep_hw_chan(dma_dev, chan,
					  hw[act],
					  is_next_final ? hw[act] : hw[!act],
					  &desc->sg[desc->next_sg++], 1);

			/* one sg only, no need for more HW channels */
			if (is_next_final) {
				gdma_dma_write(dma_dev, GDMA_REG_CTRL0(hw[!act]), 0);
				return;
			}

			/* prepare for setting up inactive HW channel */
			is_next_final = desc->next_sg + 1 >= desc->n_sg;
		} else {
			act = desc->hw_active = !desc->hw_active;
		}

		/* prepare the currently inactive channel, don't start it */
		gdma_prep_hw_chan(dma_dev, chan,
				  hw[!act],
				  is_next_final ? hw[!act] : hw[act],
				  &desc->sg[desc->next_sg++], 0);
	}
}

static int gdma_dma_terminate_all(struct dma_chan *c)
{
	struct gdma_dmaengine_chan *chan = to_gdma_dma_chan(c);
	struct gdma_dma_dev *dma_dev = gdma_dma_chan_get_dev(chan);
	unsigned long flags;
	LIST_HEAD(head);

	/* stop transfers now */
	gdma_dma_write(dma_dev, GDMA_REG_CTRL0(chan->id * 2), 0);
	gdma_dma_write(dma_dev, GDMA_REG_CTRL0(chan->id * 2 + 1), 0);

	spin_lock_irqsave(&chan->vchan.lock, flags);
	chan->desc = NULL;
	clear_bit(chan->id, &dma_dev->chan_issued);
	vchan_get_all_descriptors(&chan->vchan, &head);
	spin_unlock_irqrestore(&chan->vchan.lock, flags);

	vchan_dma_desc_free_list(&chan->vchan, &head);

#if 0
	int i = 0;
	/* wait dma transfer complete */
	timeout = jiffies + msecs_to_jiffies(5000);
	while (gdma_dma_read(dma_dev, GDMA_REG_CTRL0(chan->id)) & GDMA_REG_CTRL0_ENABLE) {
		cpu_relax();
		i++;
	}
	if (i)
		dev_dbg(dma_dev->ddev.dev, "terminate chan %d loops %d\n",
			chan->id, i);
#endif

	return 0;
}

static int gdma_next_desc(struct gdma_dmaengine_chan *chan)
{
	struct virt_dma_desc *vdesc;

	vdesc = vchan_next_desc(&chan->vchan);
	if (!vdesc) {
		chan->desc = NULL;
		return 0;
	}

	chan->desc = to_gdma_dma_desc(vdesc);

	return 1;
}

static irqreturn_t gdma_dma_irq(int irq, void *devid)
{
	struct gdma_dma_dev *dma_dev = devid;
	unsigned long done, flags, handled = 0;
	unsigned i;

	done = gdma_dma_read(dma_dev, GDMA_REG_DONE_INT);
	if (unlikely(!done))
		return IRQ_NONE;

	gdma_dma_write(dma_dev, GDMA_REG_DONE_INT, done);

	dev_info(dma_dev->ddev.dev, "ir (%08lx)\n", done);

	for_each_set_bit(i, &done, dma_dev->info->chancnt) {
		struct gdma_dmaengine_chan *chan = &dma_dev->chan[i / 2];
		struct gdma_dma_desc *desc;
		int reissue = 0;

		unsigned hw[2] = { chan->id * 2, chan->id * 2 + 1 };
		u32 ctrl00 = gdma_dma_read(dma_dev, GDMA_REG_CTRL0(hw[0]));
		u32 ctrl10 = gdma_dma_read(dma_dev, GDMA_REG_CTRL1(hw[0]));
		u32 ctrl01 = gdma_dma_read(dma_dev, GDMA_REG_CTRL0(hw[1]));
		u32 ctrl11 = gdma_dma_read(dma_dev, GDMA_REG_CTRL1(hw[1]));
		dev_info(dma_dev->ddev.dev, "ir%d (%08x %08x) (%08x %08x)\n", chan->id, ctrl00, ctrl10, ctrl01, ctrl11);
		//XXX: we may need to detect situation where the kernel can't
		//keep up and both HW channels complete before ISR runs

		if (test_and_set_bit(i / 2, &handled))
			continue;

		spin_lock_irqsave(&chan->vchan.lock, flags);

		desc = chan->desc;
		if (!desc) {
			dev_dbg(dma_dev->ddev.dev, "chan %d no desc to complete\n", chan->id);
			spin_unlock_irqrestore(&chan->vchan.lock, flags);
			continue;
		}

		if (desc->cyclic) {
			vchan_cyclic_callback(&desc->vdesc);
			reissue = 1;

			/* update residue: next_sg-2 represents currently
			 * in-flight sg */
			desc->done_sg = (desc->done_sg + 1) % desc->n_sg;
			desc->residue = desc->sg[0].len * (desc->n_sg - desc->done_sg);
		} else {
			desc->residue -= desc->sg[desc->done_sg++].len;

			if (desc->done_sg == desc->n_sg) {
				list_del(&desc->vdesc.node);
				vchan_cookie_complete(&desc->vdesc);
				reissue = gdma_next_desc(chan);
			} else {
				reissue = 1;
			}
		}

		spin_unlock_irqrestore(&chan->vchan.lock, flags);

		if (reissue)
			set_bit(chan->id, &dma_dev->chan_issued);
	}

	if (dma_dev->chan_issued)
		tasklet_schedule(&dma_dev->task);

	return IRQ_HANDLED;
}

static void gdma_dma_tasklet(struct tasklet_struct *t)
{
	struct gdma_dma_dev *dma_dev = from_tasklet(dma_dev, t, task);
	unsigned long chan_issued = xchg(&dma_dev->chan_issued, 0);
	struct gdma_dmaengine_chan *chan;
	unsigned int i;

	for_each_set_bit(i, &chan_issued, dma_dev->info->chancnt / 2) {
		chan = &dma_dev->chan[i];

		if (chan->desc) {
			gdma_start_transfer(dma_dev, chan);
		} else {
			dev_dbg(dma_dev->ddev.dev, "chan %d no desc to issue\n",
				chan->id);
		}
	}
}

static void gdma_dma_issue_pending(struct dma_chan *c)
{
	struct gdma_dmaengine_chan *chan = to_gdma_dma_chan(c);
	struct gdma_dma_dev *dma_dev = gdma_dma_chan_get_dev(chan);
	unsigned long flags;

	spin_lock_irqsave(&chan->vchan.lock, flags);

	if (vchan_issue_pending(&chan->vchan) && !chan->desc) {
		if (gdma_next_desc(chan)) {
			set_bit(chan->id, &dma_dev->chan_issued);
			tasklet_schedule(&dma_dev->task);
		} else {
			dev_dbg(dma_dev->ddev.dev, "chan %d no desc to issue\n",
				chan->id);
		}
	}

	spin_unlock_irqrestore(&chan->vchan.lock, flags);
}

static struct dma_async_tx_descriptor *gdma_dma_prep_slave_sg(
		struct dma_chan *c, struct scatterlist *sgl,
		unsigned int sg_len, enum dma_transfer_direction direction,
		unsigned long flags, void *context)
{
	struct gdma_dmaengine_chan *chan = to_gdma_dma_chan(c);
	struct gdma_dma_desc *desc;
	struct scatterlist *sg;
	unsigned int i;

	desc = kzalloc(struct_size(desc, sg, sg_len), GFP_KERNEL);
	if (!desc) {
		dev_err(c->device->dev, "alloc sg decs error\n");
		return NULL;
	}
	desc->residue = 0;

	for_each_sg(sgl, sg, sg_len, i) {
		if (direction == DMA_MEM_TO_DEV) {
			desc->sg[i].src_addr = sg_dma_address(sg);
		} else if (direction == DMA_DEV_TO_MEM) {
			desc->sg[i].dst_addr = sg_dma_address(sg);
		} else {
			dev_err(c->device->dev, "direction type %d error\n",
				direction);
			goto free_desc;
		}

		if (unlikely(sg_dma_len(sg) > GDMA_MAX_SEG_SIZE)) {
			dev_err(c->device->dev, "sg len too large %d\n",
				sg_dma_len(sg));
			goto free_desc;
		}

		desc->sg[i].len = sg_dma_len(sg);
		desc->residue += sg_dma_len(sg);
	}

	desc->n_sg = sg_len;
	desc->direction = direction;
	desc->cyclic = false;

	return vchan_tx_prep(&chan->vchan, &desc->vdesc, flags);

free_desc:
	kfree(desc);
	return NULL;
}

static struct dma_async_tx_descriptor *gdma_dma_prep_dma_memcpy(
		struct dma_chan *c, dma_addr_t dest, dma_addr_t src,
		size_t len, unsigned long flags)
{
	struct gdma_dmaengine_chan *chan = to_gdma_dma_chan(c);
	struct gdma_dma_desc *desc;
	unsigned int num_periods, i;
	size_t xfer_max = 2048;
	//size_t xfer_max = GDMA_MAX_SEG_SIZE;

	if (len <= 0)
		return NULL;

	chan->burst_size = gdma_dma_maxburst(len >> 2);
	num_periods = DIV_ROUND_UP(len, xfer_max);

	desc = kzalloc(struct_size(desc, sg, num_periods), GFP_KERNEL);
	if (!desc) {
		dev_err(c->device->dev, "alloc memcpy decs error\n");
		return NULL;
	}
	desc->residue = len;

	for (i = 0; i < num_periods; i++) {
		unsigned sg_len = len > xfer_max ? xfer_max : len;

		desc->sg[i].src_addr = src;
		desc->sg[i].dst_addr = dest;
		desc->sg[i].len = sg_len;
		src += sg_len;
		dest += sg_len;
		len -= sg_len;
	}

	desc->n_sg = num_periods;
	desc->direction = DMA_MEM_TO_MEM;

	return vchan_tx_prep(&chan->vchan, &desc->vdesc, flags);
}

static struct dma_async_tx_descriptor *gdma_dma_prep_dma_cyclic(
	struct dma_chan *c, dma_addr_t buf_addr, size_t buf_len,
	size_t period_len, enum dma_transfer_direction direction,
	unsigned long flags)
{
	struct gdma_dmaengine_chan *chan = to_gdma_dma_chan(c);
	struct gdma_dma_desc *desc;
	unsigned int num_periods, i;

	if (buf_len % period_len)
		return NULL;

	if (period_len > GDMA_MAX_SEG_SIZE) {
		dev_err(c->device->dev, "cyclic len too large %d\n",
			period_len);
		return NULL;
	}

	num_periods = buf_len / period_len;
	desc = kzalloc(struct_size(desc, sg, num_periods), GFP_KERNEL);
	if (!desc) {
		dev_err(c->device->dev, "alloc cyclic decs error\n");
		return NULL;
	}
	desc->residue = buf_len;

	for (i = 0; i < num_periods; i++) {
		if (direction == DMA_MEM_TO_DEV) {
			desc->sg[i].src_addr = buf_addr;
		} else if (direction == DMA_DEV_TO_MEM) {
			desc->sg[i].dst_addr = buf_addr;
		} else {
			dev_err(c->device->dev, "direction type %d error\n",
				direction);
			goto free_desc;
		}
		desc->sg[i].len = period_len;
		buf_addr += period_len;
	}

	desc->n_sg = num_periods;
	desc->direction = direction;
	desc->cyclic = true;

	return vchan_tx_prep(&chan->vchan, &desc->vdesc, flags);

free_desc:
	kfree(desc);
	return NULL;
}

static enum dma_status gdma_dma_tx_status(struct dma_chan *c,
					  dma_cookie_t cookie,
					  struct dma_tx_state *state)
{
	struct gdma_dmaengine_chan *chan = to_gdma_dma_chan(c);
	struct virt_dma_desc *vdesc;
	enum dma_status status;
	unsigned long flags;
	struct gdma_dma_desc *desc;

	status = dma_cookie_status(c, cookie, state);
	if (status == DMA_COMPLETE || !state)
		return status;

	spin_lock_irqsave(&chan->vchan.lock, flags);

	desc = chan->desc;
	if (desc && (cookie == desc->vdesc.tx.cookie)) {
		state->residue = desc->residue;
	} else {
		vdesc = vchan_find_desc(&chan->vchan, cookie);
		if (vdesc)
			state->residue = to_gdma_dma_desc(vdesc)->residue;
	}

	spin_unlock_irqrestore(&chan->vchan.lock, flags);

	dev_dbg(c->device->dev, "tx residue %d bytes\n", state->residue);

	return status;
}

static void gdma_dma_free_chan_resources(struct dma_chan *c)
{
	vchan_free_chan_resources(to_virt_chan(c));
}

static void gdma_dma_desc_free(struct virt_dma_desc *vdesc)
{
	kfree(container_of(vdesc, struct gdma_dma_desc, vdesc));
}

static struct dma_chan *rt3883_gdma_dma_of_xlate(struct of_phandle_args *dma_spec,
						 struct of_dma *ofdma)
{
	struct gdma_dma_dev *dma_dev = ofdma->of_dma_data;
	struct gdma_dmaengine_chan *gchan;
	struct dma_chan *chan;

	chan = dma_get_any_slave_channel(&dma_dev->ddev);
	if (!chan)
		return NULL;

	gchan = to_gdma_dma_chan(chan);
	gchan->slave_id = dma_spec->args[0];

	return chan;
}

static void rt3883_gdma_init(struct gdma_dma_dev *dma_dev)
{
	u32 gct;

	/* all chans round robin */
	gdma_dma_write(dma_dev, GDMA_REG_GCT, GDMA_REG_GCT_ARBIT_RR);

	gct = gdma_dma_read(dma_dev, GDMA_REG_GCT);
	dev_info(dma_dev->ddev.dev, "revision: %d, channels: %d\n",
		 (gct >> GDMA_REG_GCT_VER_SHIFT) & GDMA_REG_GCT_VER_MASK,
		 8 << ((gct >> GDMA_REG_GCT_CHAN_SHIFT) &
			GDMA_REG_GCT_CHAN_MASK));
}

static const struct gdma_info rt3883_gdma_info = {
	.chancnt = 16,
};

static const struct of_device_id gdma_of_match_table[] = {
	{ .compatible = "ralink,rt3883-gdma", .data = &rt3883_gdma_info },
	{ },
};
MODULE_DEVICE_TABLE(of, gdma_of_match_table);

static int gdma_dma_probe(struct platform_device *pdev)
{
	struct gdma_dmaengine_chan *chan;
	struct gdma_dma_dev *dma_dev;
	struct device *dev = &pdev->dev;
	const struct gdma_info *info;
	struct dma_device *dd;
	unsigned int i;
	int ret;
	int irq;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* allocate device data and find variant info structure */
	info = device_get_match_data(dev);

	/* we consume 2 HW channels per one virtual channel to support cyclic
	 * transfers
	 */
	dma_dev = devm_kzalloc(dev, struct_size(dma_dev, chan, info->chancnt / 2),
			       GFP_KERNEL);
	if (!dma_dev)
		return -ENOMEM;

	dma_dev->info = info;
	platform_set_drvdata(pdev, dma_dev);

	dma_dev->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dma_dev->base))
		return PTR_ERR(dma_dev->base);

	tasklet_setup(&dma_dev->task, gdma_dma_tasklet);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return -EINVAL;

	ret = devm_request_irq(dev, irq, gdma_dma_irq,
			       0, dev_name(dev), dma_dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	ret = device_reset(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset\n");

	dd = &dma_dev->ddev;
	dd->dev = dev;
	//dd->dev->dma_parms = &dma_dev->dma_parms;
	dma_set_max_seg_size(dd->dev, GDMA_MAX_SEG_SIZE);

	dma_cap_set(DMA_PRIVATE, dd->cap_mask);
	dma_cap_set(DMA_MEMCPY, dd->cap_mask);
	dma_cap_set(DMA_SLAVE, dd->cap_mask);
	dma_cap_set(DMA_CYCLIC, dd->cap_mask);

	dd->device_free_chan_resources = gdma_dma_free_chan_resources;
	dd->device_config = gdma_dma_config;
	dd->device_prep_dma_memcpy = gdma_dma_prep_dma_memcpy;
	dd->device_prep_slave_sg = gdma_dma_prep_slave_sg;
	dd->device_prep_dma_cyclic = gdma_dma_prep_dma_cyclic;
	dd->device_issue_pending = gdma_dma_issue_pending;
	dd->device_tx_status = gdma_dma_tx_status;
	dd->device_terminate_all = gdma_dma_terminate_all;

	dd->copy_align = DMAENGINE_ALIGN_4_BYTES;
	dd->fill_align = DMAENGINE_ALIGN_4_BYTES;
	dd->src_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);
	dd->dst_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);
	dd->directions = BIT(DMA_DEV_TO_MEM) | BIT(DMA_MEM_TO_DEV);
	dd->residue_granularity = DMA_RESIDUE_GRANULARITY_SEGMENT;

	INIT_LIST_HEAD(&dd->channels);
	for (i = 0; i < dma_dev->info->chancnt / 2; i++) {
		chan = &dma_dev->chan[i];
		chan->id = i;
		chan->vchan.desc_free = gdma_dma_desc_free;
		vchan_init(&chan->vchan, dd);
	}

	rt3883_gdma_init(dma_dev);

	ret = dma_async_device_register(dd);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register dma device\n");

	ret = of_dma_controller_register(pdev->dev.of_node,
					 rt3883_gdma_dma_of_xlate, dma_dev);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register of dma controller\n");
		goto err_unregister;
	}

	return 0;

err_unregister:
	dma_async_device_unregister(dd);
	return ret;
}

static void gdma_dma_remove(struct platform_device *pdev)
{
	struct gdma_dma_dev *dma_dev = platform_get_drvdata(pdev);

	tasklet_kill(&dma_dev->task);
	of_dma_controller_free(pdev->dev.of_node);
	dma_async_device_unregister(&dma_dev->ddev);
}

static struct platform_driver gdma_dma_driver = {
	.probe  = gdma_dma_probe,
	.remove = gdma_dma_remove,
	.driver = {
		.name = "gdma-rt2880",
		.of_match_table = gdma_of_match_table,
	},
};
module_platform_driver(gdma_dma_driver);

MODULE_DESCRIPTION("Ralink/MTK DMA driver");
MODULE_LICENSE("GPL v2");
