// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT7628A PCM Audio Driver
 *
 * Full-duplex stereo PCM via 4 DMA channels (tx0, rx0, tx1, rx1).
 *
 * Hardware topology:
 *   CH0_FIFO <-> DMA tx0/rx0  (Left  channel / slot 0)
 *   CH1_FIFO <-> DMA tx1/rx1  (Right channel / slot 1)
 *
 * Non-interleaved (planar) layout:
 *   The hardware exposes two independent FIFOs, one per channel.
 *   We expose this directly to userspace as NONINTERLEAVED PCM.
 *   Each channel has its own DMA buffer that is mmap'd separately;
 *   userspace writes/reads channel 0 (Left) and channel 1 (Right)
 *   via independent mmap regions.  No CPU scatter/gather or
 *   bounce-buffering is performed in this driver.
 *
 * Buffer layout (per stream):
 *
 *   dma_buf[0]  →  [L0 L1 L2 ...]   (channel 0 / Left)
 *   dma_buf[1]  →  [R0 R1 R2 ...]   (channel 1 / Right)
 *
 *   DMA runs cyclic directly from/to these per-channel buffers.
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/clk.h>
#include <linux/reset.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/initval.h>

/* ------------------------------------------------------------------ */
/* Register map                                                         */
/* ------------------------------------------------------------------ */

#define PCM_GLB_CFG             0x0000
#define PCM_PCM_CFG             0x0004
#define PCM_INT_STATUS          0x0008
#define PCM_INT_EN              0x000C

#define PCM_CH0_FF_STATUS       0x0010
#define PCM_CH1_FF_STATUS       0x0014
#define PCM_CH2_FF_STATUS       0x0110
#define PCM_CH3_FF_STATUS       0x0114

#define PCM_CH0_CFG             0x0020
#define PCM_CH1_CFG             0x0024
#define PCM_CH2_CFG             0x0120
#define PCM_CH3_CFG             0x0124

#define PCM_FSYNC_CFG           0x0030

#define PCM_CH0_CFG2            0x0034
#define PCM_CH1_CFG2            0x0038
#define PCM_CH2_CFG2            0x0134
#define PCM_CH3_CFG2            0x0138

#define PCM_IP_INFO             0x0040
#define PCM_DIVCOMP_CFG         0x0050
#define PCM_DIVINT_CFG          0x0054
#define PCM_DIGDELAY_CFG        0x0060

#define PCM_CH0_FIFO            0x0080
#define PCM_CH1_FIFO            0x0084
#define PCM_CH2_FIFO            0x0088
#define PCM_CH3_FIFO            0x008C

/* PCM_GLB_CFG bits */
#define PCM_GLB_PCM_EN          BIT(31)
#define PCM_GLB_DMA_EN          BIT(30)
#define PCM_GLB_LBK_EN          BIT(29)
#define PCM_GLB_EXT_LBK_EN      BIT(28)
#define PCM_GLB_RFF_THRES_MASK  GENMASK(22, 20)
#define PCM_GLB_TFF_THRES_MASK  GENMASK(18, 16)
#define PCM_GLB_CH_EN(n)        BIT(n)

/* PCM_PCM_CFG bits */
#define PCM_CFG_CLK_INT         BIT(30)
#define PCM_CFG_EXT_FSYNC       BIT(27)
#define PCM_CFG_LONG_SYNC       BIT(26)
#define PCM_CFG_FSYNC_POL_HIGH  BIT(25)
#define PCM_CFG_DTX_TRI         BIT(24)
#define PCM_CFG_SLOT_MODE_MASK  GENMASK(2, 0)

/* Interrupt bits (shared layout INT_STATUS / INT_EN) */
#define PCM_INT_TX_DMA_FAULT    BIT(7)
#define PCM_INT_TX_OVRUN        BIT(6)
#define PCM_INT_TX_UNRUN        BIT(5)
#define PCM_INT_TX_THRES        BIT(4)
#define PCM_INT_RX_DMA_FAULT    BIT(3)
#define PCM_INT_RX_OVRUN        BIT(2)
#define PCM_INT_RX_UNRUN        BIT(1)
#define PCM_INT_RX_THRES        BIT(0)

/* FSYNC */
#define PCM_FSYNC_CFG_EN        BIT(31)
#define PCM_FSYNC_INTV_MASK     GENMASK(9, 0)

/* Clock dividers */
#define PCM_DIV_CLK_EN          BIT(31)
#define PCM_DIV_COMP_MASK       GENMASK(7, 0)
#define PCM_DIV_INT_MASK        GENMASK(9, 0)

/* Channel FIFO status */
#define PCM_CH_TX_DMA_FAULT     BIT(23)
#define PCM_CH_TX_OVRUN         BIT(22)
#define PCM_CH_TX_UNRUN         BIT(21)
#define PCM_CH_TX_THRES         BIT(20)
#define PCM_CH_RX_DMA_FAULT     BIT(19)
#define PCM_CH_RX_OVRUN         BIT(18)
#define PCM_CH_RX_UNRUN         BIT(17)
#define PCM_CH_RX_THRES         BIT(16)

/* Channel config (CHx_CFG) */
#define PCM_CH_CMP_MODE_MASK    GENMASK(29, 27)
#define PCM_CH_CMP_LINEAR_16    (0 << 27)
#define PCM_CH_CMP_LINEAR_8     (2 << 27)
#define PCM_CH_CMP_ULAW_DEC     (5 << 27)
#define PCM_CH_CMP_ALAW_DEC     (7 << 27)
#define PCM_CH_TS_START_MASK    GENMASK(9, 0)

/* Channel config 2 (CHx_CFG2) */
#define PCM_CH_RXFF_CLR         BIT(3)
#define PCM_CH_TXFF_CLR         BIT(2)
#define PCM_CH_LSB_FIRST        BIT(0)

/* Slot mode values for PCM_CFG_SLOT_MODE_MASK */
#define PCM_CFG_SLOT_8          1   /* 8 slots, 512 kHz bit-clock @ 8 kHz Fsync */

/* Reference clock assumed on this SoC */
#define MT7628A_PCM_REFCLK      40000000UL

/* ------------------------------------------------------------------ */
/* Per-stream DMA state                                                 */
/* ------------------------------------------------------------------ */

/**
 * struct mt7628a_stream - state for one direction (playback or capture)
 * @chan:         DMA channel handles, index 0 = ch0 (L), 1 = ch1 (R)
 * @buf_virt:    virtual address of per-channel DMA buffer
 * @buf_phys:    physical/bus address of per-channel DMA buffer
 * @buf_bytes:   allocated size of each per-channel buffer in bytes
 * @period_bytes: DMA period size in bytes (per-channel / mono domain)
 * @substream:   back-pointer to ALSA substream
 */
#define MT7628A_NUM_HW_CH       2   /* L + R */

struct mt7628a_stream {
	struct dma_chan         *chan[MT7628A_NUM_HW_CH];

	void                    *buf_virt[MT7628A_NUM_HW_CH];
	dma_addr_t               buf_phys[MT7628A_NUM_HW_CH];
	size_t                   buf_bytes;     /* per-channel buffer size  */
	size_t                   period_bytes;  /* per-channel period size  */

	struct snd_pcm_substream *substream;
};

/* ------------------------------------------------------------------ */
/* Driver private data                                                  */
/* ------------------------------------------------------------------ */

struct mt7628a_pcm {
	struct device           *dev;
	void __iomem            *regs;
	struct clk              *clk;

	unsigned int             fmt;
	phys_addr_t              fifo_phys;   /* physical base of FIFO regs */

	struct mt7628a_stream    tx;          /* playback */
	struct mt7628a_stream    rx;          /* capture  */

	int                      active_streams;
	spinlock_t               lock;
};

/* ------------------------------------------------------------------ */
/* Register helpers                                                     */
/* ------------------------------------------------------------------ */

static inline void pcm_write(struct mt7628a_pcm *pcm, u32 reg, u32 val)
{
	writel(val, pcm->regs + reg);
}

static inline u32 pcm_read(struct mt7628a_pcm *pcm, u32 reg)
{
	return readl(pcm->regs + reg);
}

static inline void pcm_update(struct mt7628a_pcm *pcm, u32 reg,
			      u32 mask, u32 val)
{
	u32 tmp = pcm_read(pcm, reg);
	tmp = (tmp & ~mask) | (val & mask);
	pcm_write(pcm, reg, tmp);
}

/* ------------------------------------------------------------------ */
/* DMA helpers                                                          */
/* ------------------------------------------------------------------ */

/**
 * mt7628a_dma_complete - DMA period-complete callback
 *
 * Both ch0 and ch1 DMA channels are submitted together with the same
 * period count so they run in lockstep.  Only ch0 is wired here; one
 * notification per stereo period is sufficient for ALSA.
 */
static void mt7628a_dma_complete(void *data)
{
	struct snd_pcm_substream *substream = data;

	snd_pcm_period_elapsed(substream);
}

/**
 * mt7628a_setup_cyclic_dma - configure and start cyclic DMA for one direction
 * @stream:    stream state (tx or rx)
 * @fifo_phys: physical base of the FIFO register block
 * @is_tx:     true for playback (mem→dev), false for capture (dev→mem)
 *
 * Each hardware channel (0 = Left, 1 = Right) gets its own cyclic DMA
 * descriptor running on its dedicated DMA engine channel.  The DMA
 * source/destination is the per-channel buffer that is directly mmap'd
 * to userspace — no intermediate bounce buffering or CPU data movement.
 *
 * Only ch0's completion callback fires snd_pcm_period_elapsed; ch1
 * runs silently in lockstep.
 */
static int mt7628a_setup_cyclic_dma(struct mt7628a_stream *stream,
				    phys_addr_t fifo_phys, bool is_tx)
{
	static const u32 fifo_off[MT7628A_NUM_HW_CH] = {
		PCM_CH0_FIFO, PCM_CH1_FIFO
	};
	enum dma_transfer_direction dir = is_tx ? DMA_MEM_TO_DEV
						: DMA_DEV_TO_MEM;
	int ch, ret;

	for (ch = 0; ch < MT7628A_NUM_HW_CH; ch++) {
		struct dma_chan *chan = stream->chan[ch];
		struct dma_slave_config cfg = {
			.direction        = dir,
			.src_addr_width   = DMA_SLAVE_BUSWIDTH_4_BYTES,
			.dst_addr_width   = DMA_SLAVE_BUSWIDTH_4_BYTES,
			.src_maxburst     = 1,
			.dst_maxburst     = 1,
		};
		struct dma_async_tx_descriptor *desc;
		dma_cookie_t cookie;

		if (is_tx) {
			cfg.dst_addr = fifo_phys + fifo_off[ch];
			cfg.src_addr = stream->buf_phys[ch];
		} else {
			cfg.src_addr = fifo_phys + fifo_off[ch];
			cfg.dst_addr = stream->buf_phys[ch];
		}

		ret = dmaengine_slave_config(chan, &cfg);
		if (ret)
			return ret;

		desc = dmaengine_prep_dma_cyclic(chan,
			stream->buf_phys[ch],
			stream->buf_bytes,
			stream->period_bytes,
			dir,
			(ch == 0) ? DMA_PREP_INTERRUPT : 0);
		if (!desc)
			return -ENOMEM;

		if (ch == 0) {
			desc->callback       = mt7628a_dma_complete;
			desc->callback_param = stream->substream;
		}

		cookie = dmaengine_submit(desc);
		ret = dma_submit_error(cookie);
		if (ret)
			return ret;
	}

	/* Kick both channels simultaneously */
	for (ch = 0; ch < MT7628A_NUM_HW_CH; ch++)
		dma_async_issue_pending(stream->chan[ch]);

	return 0;
}

static void mt7628a_stop_dma(struct mt7628a_stream *stream)
{
	int ch;

	for (ch = 0; ch < MT7628A_NUM_HW_CH; ch++)
		if (stream->chan[ch])
			dmaengine_terminate_async(stream->chan[ch]);
}

/* ------------------------------------------------------------------ */
/* ALSA PCM hardware definition                                         */
/* ------------------------------------------------------------------ */

static const struct snd_pcm_hardware mt7628a_pcm_hardware = {
	/*
	 * SNDRV_PCM_INFO_NONINTERLEAVED: each channel has its own
	 * independent memory region (one per hw FIFO).  Userspace
	 * accesses them via separate mmap offsets.  No CPU interleaving
	 * is needed because the hardware naturally separates the channels.
	 */
	.info = SNDRV_PCM_INFO_MMAP          |
		SNDRV_PCM_INFO_MMAP_VALID     |
		SNDRV_PCM_INFO_NONINTERLEAVED |
		SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats          = SNDRV_PCM_FMTBIT_S16_LE,
	.channels_min     = 2,
	.channels_max     = 2,
	.rate_min         = 8000,
	.rate_max         = 48000,
	.rates            = SNDRV_PCM_RATE_8000_48000,
	/*
	 * period_bytes and buffer_bytes refer to a single channel's
	 * buffer in the NONINTERLEAVED model.
	 */
	.period_bytes_min = PAGE_SIZE,
	.period_bytes_max = PAGE_SIZE * 8,
	.periods_min      = 2,
	.periods_max      = 128,
	.buffer_bytes_max = 128 * 1024,
};

/* ------------------------------------------------------------------ */
/* Component PCM ops                                                    */
/* ------------------------------------------------------------------ */

static int mt7628a_pcm_open(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	snd_soc_set_runtime_hwparams(substream, &mt7628a_pcm_hardware);

	return snd_pcm_hw_constraint_integer(substream->runtime,
					     SNDRV_PCM_HW_PARAM_PERIODS);
}

/**
 * mt7628a_pcm_hw_params - allocate per-channel DMA buffers
 *
 * With NONINTERLEAVED PCM, each audio channel maps to one independent
 * DMA buffer.  We allocate coherent memory for each hardware channel
 * (ch0 = Left, ch1 = Right) and register ch0 as the primary ALSA DMA
 * buffer so that the ALSA core's pointer tracking and period accounting
 * work correctly.  ch1 is held in the stream structure and exposed to
 * userspace through the custom mmap op below.
 *
 * params_buffer_bytes() returns the per-channel buffer size when
 * operating in NONINTERLEAVED mode.
 */
static int mt7628a_pcm_hw_params(struct snd_soc_component *component,
				 struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *hw_params)
{
	struct mt7628a_pcm *pcm = snd_soc_component_get_drvdata(component);
	bool is_tx = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK);
	struct mt7628a_stream *stream = is_tx ? &pcm->tx : &pcm->rx;
	struct snd_pcm_runtime *runtime = substream->runtime;
	size_t buf_bytes = params_buffer_bytes(hw_params);
	int ch;

	/* Free any stale allocations from a previous hw_params call */
	for (ch = 0; ch < MT7628A_NUM_HW_CH; ch++) {
		if (stream->buf_virt[ch]) {
			dma_free_coherent(pcm->dev, stream->buf_bytes,
					  stream->buf_virt[ch],
					  stream->buf_phys[ch]);
			stream->buf_virt[ch] = NULL;
		}
	}

	stream->buf_bytes = buf_bytes;

	for (ch = 0; ch < MT7628A_NUM_HW_CH; ch++) {
		stream->buf_virt[ch] = dma_alloc_coherent(pcm->dev, buf_bytes,
							  &stream->buf_phys[ch],
							  GFP_KERNEL);
		if (!stream->buf_virt[ch]) {
			while (--ch >= 0) {
				dma_free_coherent(pcm->dev, buf_bytes,
						  stream->buf_virt[ch],
						  stream->buf_phys[ch]);
				stream->buf_virt[ch] = NULL;
			}
			return -ENOMEM;
		}
	}

	/*
	 * Register ch0 as the primary ALSA DMA buffer.  The ALSA core
	 * uses runtime->dma_area/addr/bytes for pointer() arithmetic and
	 * for the default mmap path.  We override mmap below to handle
	 * both channels individually.
	 */
	runtime->dma_area  = stream->buf_virt[0];
	runtime->dma_addr  = stream->buf_phys[0];
	runtime->dma_bytes = buf_bytes;

	return 0;
}

static int mt7628a_pcm_hw_free(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream)
{
	struct mt7628a_pcm *pcm = snd_soc_component_get_drvdata(component);
	bool is_tx = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK);
	struct mt7628a_stream *stream = is_tx ? &pcm->tx : &pcm->rx;
	int ch;

	for (ch = 0; ch < MT7628A_NUM_HW_CH; ch++) {
		if (stream->buf_virt[ch]) {
			dma_free_coherent(pcm->dev, stream->buf_bytes,
					  stream->buf_virt[ch],
					  stream->buf_phys[ch]);
			stream->buf_virt[ch] = NULL;
		}
	}

	return 0;
}

static int mt7628a_pcm_prepare(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct mt7628a_pcm *pcm = snd_soc_component_get_drvdata(component);
	bool is_tx = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK);
	struct mt7628a_stream *stream = is_tx ? &pcm->tx : &pcm->rx;
	int ch;

	/*
	 * In NONINTERLEAVED mode, runtime->period_size is in frames where
	 * one frame = one sample per channel.  frames_to_bytes() returns
	 * the interleaved (all-channel) byte count; dividing by channels
	 * gives the per-channel (mono) period in bytes.
	 *
	 * For S16_LE 2ch: frames_to_bytes(N) = N * 4; / 2 = N * 2,
	 * which is exactly the per-channel byte count for N mono samples.
	 */
	stream->period_bytes = frames_to_bytes(runtime, runtime->period_size)
			       / runtime->channels;
	stream->substream    = substream;

	/* Silence both channel buffers before DMA starts */
	for (ch = 0; ch < MT7628A_NUM_HW_CH; ch++)
		if (stream->buf_virt[ch])
			memset(stream->buf_virt[ch], 0, stream->buf_bytes);

	return 0;
}

/**
 * mt7628a_pcm_mmap - expose per-channel DMA buffers to userspace
 *
 * With NONINTERLEAVED PCM, ALSA presents two separate virtual address
 * ranges to the application: one per channel.  The application obtains
 * each range by calling snd_pcm_channel_info() (which returns the byte
 * offset of each channel within the mmap) and then mmap()ing the PCM
 * device file.
 *
 * The ALSA channel_info default implementation lays out the channels
 * back-to-back at offsets 0 and buffer_bytes within the mmap window.
 * Our mmap op detects which channel is being requested by comparing the
 * file offset (vm_pgoff converted to bytes) against the physical
 * addresses of the two per-channel coherent buffers.
 *
 * ch0 (offset 0)            → stream->buf_phys[0]
 * ch1 (offset buf_bytes)    → stream->buf_phys[1]
 */
static int mt7628a_pcm_mmap(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream,
			    struct vm_area_struct *vma)
{
	struct mt7628a_pcm *pcm = snd_soc_component_get_drvdata(component);
	bool is_tx = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK);
	struct mt7628a_stream *stream = is_tx ? &pcm->tx : &pcm->rx;
	size_t map_size = vma->vm_end - vma->vm_start;
	unsigned long offset_bytes = vma->vm_pgoff << PAGE_SHIFT;
	int ch;

	if (map_size > stream->buf_bytes)
		return -EINVAL;

	/*
	 * Determine which channel the application is mapping.
	 * ALSA lays channel N at byte offset N * buf_bytes in the mmap
	 * window, so ch0 is at offset 0, ch1 at offset buf_bytes.
	 */
	for (ch = 0; ch < MT7628A_NUM_HW_CH; ch++) {
		if (offset_bytes == (size_t)ch * stream->buf_bytes) {
			return dma_mmap_coherent(pcm->dev, vma,
						 stream->buf_virt[ch],
						 stream->buf_phys[ch],
						 stream->buf_bytes);
		}
	}

	return -EINVAL;
}

/**
 * mt7628a_pcm_pointer - return current DMA position in frames
 *
 * We read the residue from ch0's DMA channel (ch1 runs in lockstep).
 * The DMA engine reports the number of bytes remaining in the current
 * cyclic buffer, so absolute position = buf_bytes - residue.
 *
 * The result must be in frames.  In the per-channel (mono) domain,
 * one frame = one S16_LE sample = 2 bytes, so:
 *   frames = pos_bytes / sizeof(s16)
 *
 * We avoid bytes_to_frames() here because that function uses
 * runtime->frame_bits which counts all channels (frame_bits = 32 for
 * S16_LE stereo), which would halve the result incorrectly when applied
 * to a mono-domain byte count.
 */
static snd_pcm_uframes_t mt7628a_pcm_pointer(struct snd_soc_component *component,
					     struct snd_pcm_substream *substream)
{
	struct mt7628a_pcm *pcm = snd_soc_component_get_drvdata(component);
	bool is_tx = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK);
	struct mt7628a_stream *stream = is_tx ? &pcm->tx : &pcm->rx;
	struct dma_tx_state state;
	enum dma_status status;
	size_t pos_bytes;

	status = dmaengine_tx_status(stream->chan[0], 0, &state);
	if (status == DMA_ERROR)
		return SNDRV_PCM_POS_XRUN;

	if (state.residue > stream->buf_bytes)
		return 0;

	pos_bytes = stream->buf_bytes - state.residue;

	/* Per-channel S16_LE: 1 frame = 1 sample = sizeof(s16) bytes */
	return pos_bytes / sizeof(s16);
}

static int mt7628a_pcm_trigger(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream, int cmd)
{
	struct mt7628a_pcm *pcm = snd_soc_component_get_drvdata(component);
	bool is_tx = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK);
	struct mt7628a_stream *stream = is_tx ? &pcm->tx : &pcm->rx;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		return mt7628a_setup_cyclic_dma(stream, pcm->fifo_phys, is_tx);

	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		mt7628a_stop_dma(stream);
		return 0;
	}

	return -EINVAL;
}

/* ------------------------------------------------------------------ */
/* SoC component driver                                                 */
/* ------------------------------------------------------------------ */

static const struct snd_soc_component_driver mt7628a_pcm_component = {
	.name       = "mt7628a-pcm",
	.open       = mt7628a_pcm_open,
	.hw_params  = mt7628a_pcm_hw_params,
	.hw_free    = mt7628a_pcm_hw_free,
	.prepare    = mt7628a_pcm_prepare,
	.trigger    = mt7628a_pcm_trigger,
	.pointer    = mt7628a_pcm_pointer,
	.mmap       = mt7628a_pcm_mmap,
	/*
	 * No .copy op: with NONINTERLEAVED + per-channel mmap the ALSA
	 * core accesses each channel's DMA buffer directly.  The CPU
	 * performs no data movement between interleaved and planar layouts.
	 */
};

/* ------------------------------------------------------------------ */
/* DAI ops                                                              */
/* ------------------------------------------------------------------ */

static int mt7628a_pcm_set_sysclk(struct snd_soc_dai *dai, int clk_id,
				  unsigned int freq, int dir)
{
	return 0;
}

static int mt7628a_pcm_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct mt7628a_pcm *pcm = snd_soc_dai_get_drvdata(dai);
	u32 mask = PCM_CFG_LONG_SYNC | PCM_CFG_FSYNC_POL_HIGH
		 | PCM_CFG_EXT_FSYNC | PCM_CFG_CLK_INT;
	u32 val = 0;

	pcm->fmt = fmt;

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_DSP_A:
		break;
	case SND_SOC_DAIFMT_DSP_B:
		val |= PCM_CFG_LONG_SYNC;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		break;
	case SND_SOC_DAIFMT_NB_IF:
		val |= PCM_CFG_FSYNC_POL_HIGH;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_BP_FP:
		val |= PCM_CFG_CLK_INT;
		break;
	case SND_SOC_DAIFMT_BC_FC:
		val |= PCM_CFG_EXT_FSYNC;
		break;
	default:
		dev_err(pcm->dev, "unsupported clock direction\n");
		return -EINVAL;
	}

	pcm_update(pcm, PCM_PCM_CFG, mask, val);
	return 0;
}

static int mt7628a_dai_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params,
				 struct snd_soc_dai *dai)
{
	struct mt7628a_pcm *pcm = snd_soc_dai_get_drvdata(dai);
	unsigned int fmt = pcm->fmt;
	u32 glb_cfg, ch_cfg = 0;
	u32 dly = 0;

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S16_LE: ch_cfg |= PCM_CH_CMP_LINEAR_16; break;
	case SNDRV_PCM_FORMAT_S8:     ch_cfg |= PCM_CH_CMP_LINEAR_8;  break;
	case SNDRV_PCM_FORMAT_MU_LAW: ch_cfg |= PCM_CH_CMP_ULAW_DEC;  break;
	case SNDRV_PCM_FORMAT_A_LAW:  ch_cfg |= PCM_CH_CMP_ALAW_DEC;  break;
	default:
		dev_err(pcm->dev, "unsupported format\n");
		return -EINVAL;
	}

	if (params_channels(params) != 2) {
		dev_err(pcm->dev, "only stereo (2ch) supported\n");
		return -EINVAL;
	}

	/* 8-slot mode: ch0 = slot 0-15, ch1 = slot 16-31 (16-bit slots) */
	pcm_update(pcm, PCM_PCM_CFG, PCM_CFG_SLOT_MODE_MASK, PCM_CFG_SLOT_8);

	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) == SND_SOC_DAIFMT_DSP_A)
		dly = 1;

	pcm_write(pcm, PCM_CH0_CFG,
		  ch_cfg | FIELD_PREP(PCM_CH_TS_START_MASK, dly + 0 * 16));
	pcm_write(pcm, PCM_CH1_CFG,
		  ch_cfg | FIELD_PREP(PCM_CH_TS_START_MASK, dly + 1 * 16));

	/* Clear FIFOs, MSB-first */
	pcm_write(pcm, PCM_CH0_CFG2, PCM_CH_RXFF_CLR | PCM_CH_TXFF_CLR);
	pcm_write(pcm, PCM_CH1_CFG2, PCM_CH_RXFF_CLR | PCM_CH_TXFF_CLR);

	/* Enable PCM engine + DMA + both channels */
	glb_cfg = PCM_GLB_PCM_EN | PCM_GLB_DMA_EN
		| PCM_GLB_CH_EN(0) | PCM_GLB_CH_EN(1);
	glb_cfg |= FIELD_PREP(PCM_GLB_RFF_THRES_MASK, 4);
	glb_cfg |= FIELD_PREP(PCM_GLB_TFF_THRES_MASK, 4);
	pcm_write(pcm, PCM_GLB_CFG, glb_cfg);

	/* Clock divider (master mode only) */
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) == SND_SOC_DAIFMT_BP_FP) {
		unsigned long rate = params_rate(params) * 8; /* 8 slots */
		unsigned int divcomp = ((MT7628A_PCM_REFCLK % rate) * 256) / rate;
		unsigned int divint  =   MT7628A_PCM_REFCLK / rate;

		pcm_write(pcm, PCM_DIVCOMP_CFG, PCM_DIV_CLK_EN | divcomp);
		pcm_write(pcm, PCM_DIVINT_CFG,  divint);
	}

	return 0;
}

static int mt7628a_dai_trigger(struct snd_pcm_substream *substream, int cmd,
			       struct snd_soc_dai *dai)
{
	struct mt7628a_pcm *pcm = snd_soc_dai_get_drvdata(dai);
	u32 en_mask = PCM_GLB_CH_EN(0) | PCM_GLB_CH_EN(1) | PCM_GLB_PCM_EN;
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&pcm->lock, flags);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		if (!pcm->active_streams) {
			pcm_write(pcm, PCM_CH0_CFG2,
				  PCM_CH_RXFF_CLR | PCM_CH_TXFF_CLR);
			pcm_write(pcm, PCM_CH1_CFG2,
				  PCM_CH_RXFF_CLR | PCM_CH_TXFF_CLR);
			pcm_update(pcm, PCM_GLB_CFG, en_mask, en_mask);
		}
		pcm->active_streams++;
		break;

	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		pcm->active_streams--;
		if (!pcm->active_streams)
			pcm_update(pcm, PCM_GLB_CFG, en_mask, 0);
		break;

	default:
		ret = -EINVAL;
	}

	spin_unlock_irqrestore(&pcm->lock, flags);
	return ret;
}

static void mt7628a_pcm_shutdown(struct snd_pcm_substream *substream,
				 struct snd_soc_dai *dai)
{
	struct mt7628a_pcm *pcm = snd_soc_dai_get_drvdata(dai);

	pcm_update(pcm, PCM_GLB_CFG, PCM_GLB_PCM_EN, 0);
}

static const struct snd_soc_dai_ops mt7628a_pcm_dai_ops = {
	.set_sysclk = mt7628a_pcm_set_sysclk,
	.set_fmt    = mt7628a_pcm_set_fmt,
	.hw_params  = mt7628a_dai_hw_params,
	.trigger    = mt7628a_dai_trigger,
	.shutdown   = mt7628a_pcm_shutdown,
};

static struct snd_soc_dai_driver mt7628a_pcm_dai = {
	.name = "mt7628a-pcm",
	.ops  = &mt7628a_pcm_dai_ops,
	.capture = {
		.stream_name  = "PCM Capture",
		.channels_min = 2,
		.channels_max = 2,
		.rate_min     = 8000,
		.rate_max     = 48000,
		.rates        = SNDRV_PCM_RATE_8000_48000,
		.formats      = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.playback = {
		.stream_name  = "PCM Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rate_min     = 8000,
		.rate_max     = 48000,
		.rates        = SNDRV_PCM_RATE_8000_48000,
		.formats      = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.symmetric_rate = 1,
};

/* ------------------------------------------------------------------ */
/* Regmap                                                               */
/* ------------------------------------------------------------------ */

static bool mt7628a_pcm_readable_reg(struct device *dev, unsigned int reg)
{
	return true;
}

static bool mt7628a_pcm_writeable_reg(struct device *dev, unsigned int reg)
{
	return true;
}

static bool mt7628a_pcm_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case PCM_INT_STATUS:
	case PCM_CH0_FIFO ... PCM_CH3_FIFO:
	case PCM_CH0_FF_STATUS:
	case PCM_CH1_FF_STATUS:
	case PCM_CH2_FF_STATUS:
	case PCM_CH3_FF_STATUS:
		return true;
	}
	return false;
}

static const struct regmap_config mt7628a_pcm_regmap_config = {
	.reg_bits      = 32,
	.reg_stride    = 4,
	.val_bits      = 32,
	.readable_reg  = mt7628a_pcm_readable_reg,
	.writeable_reg = mt7628a_pcm_writeable_reg,
	.volatile_reg  = mt7628a_pcm_volatile_reg,
	.max_register  = PCM_CH3_CFG2,
};

/* ------------------------------------------------------------------ */
/* Platform driver probe / remove                                       */
/* ------------------------------------------------------------------ */

static int mt7628a_pcm_request_dma_chans(struct platform_device *pdev,
					 struct mt7628a_pcm *pcm)
{
	static const struct {
		const char *name;
		bool        is_tx;
		int         hw_ch;
	} chans[] = {
		{ "tx0", true,  0 },
		{ "rx0", false, 0 },
		{ "tx1", true,  1 },
		{ "rx1", false, 1 },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(chans); i++) {
		struct dma_chan *c;

		c = dma_request_chan(&pdev->dev, chans[i].name);
		if (IS_ERR(c))
			return dev_err_probe(&pdev->dev, PTR_ERR(c),
					     "failed to request DMA chan '%s'\n",
					     chans[i].name);

		if (chans[i].is_tx)
			pcm->tx.chan[chans[i].hw_ch] = c;
		else
			pcm->rx.chan[chans[i].hw_ch] = c;
	}

	return 0;
}

static void mt7628a_pcm_release_dma_chans(struct mt7628a_pcm *pcm)
{
	int ch;

	for (ch = 0; ch < MT7628A_NUM_HW_CH; ch++) {
		if (pcm->tx.chan[ch]) {
			dma_release_channel(pcm->tx.chan[ch]);
			pcm->tx.chan[ch] = NULL;
		}
		if (pcm->rx.chan[ch]) {
			dma_release_channel(pcm->rx.chan[ch]);
			pcm->rx.chan[ch] = NULL;
		}
	}
}

static int mt7628a_pcm_dev_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt7628a_pcm *pcm;
	struct resource *res;
	int ret;

	pcm = devm_kzalloc(dev, sizeof(*pcm), GFP_KERNEL);
	if (!pcm)
		return -ENOMEM;

	pcm->dev = dev;
	platform_set_drvdata(pdev, pcm);
	spin_lock_init(&pcm->lock);

	pcm->regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(pcm->regs))
		return PTR_ERR(pcm->regs);

	pcm->fifo_phys = res->start;

	pcm->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(pcm->clk))
		return dev_err_probe(dev, PTR_ERR(pcm->clk), "no clock defined");

	ret = device_reset(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset device");

	ret = mt7628a_pcm_request_dma_chans(pdev, pcm);
	if (ret)
		return ret;

	ret = devm_snd_soc_register_component(dev, &mt7628a_pcm_component,
					      &mt7628a_pcm_dai, 1);
	if (ret) {
		mt7628a_pcm_release_dma_chans(pcm);
		return ret;
	}

	dev_info(dev, "MT7628A PCM: mclk %lu MHz, full-duplex 4-ch DMA, noninterleaved\n",
		 clk_get_rate(pcm->clk) / 1000000);

	return 0;
}

static void mt7628a_pcm_dev_remove(struct platform_device *pdev)
{
	struct mt7628a_pcm *pcm = platform_get_drvdata(pdev);

	mt7628a_pcm_release_dma_chans(pcm);
}

static const struct of_device_id mt7628a_pcm_match[] = {
	{ .compatible = "ralink,mt7628a-pcm" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt7628a_pcm_match);

static struct platform_driver mt7628a_pcm_driver = {
	.probe  = mt7628a_pcm_dev_probe,
	.remove = mt7628a_pcm_dev_remove,
	.driver = {
		.name           = "mt7628a-pcm",
		.of_match_table = mt7628a_pcm_match,
	},
};

module_platform_driver(mt7628a_pcm_driver);

MODULE_DESCRIPTION("MT7628A PCM Audio Driver – full-duplex 4-ch DMA, noninterleaved");
MODULE_LICENSE("GPL");