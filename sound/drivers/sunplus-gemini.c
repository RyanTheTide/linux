// SPDX-License-Identifier: GPL-2.0-only
/*
 * ALSA driver for the audio block of the Sunplus GEMINI 8368-U
 *
 * The block reads samples from a ring buffer in memory. The driver tells it
 * how many bytes were added, the block counts them down while playing. There
 * is no known interrupt, so that periods are reported by a timer.
 *
 * Samples are 24 bits wide, packed and in big endian order.
 *
 * The boot loader leaves the block alone. The clocks, the converters and the
 * signal paths are set up here, with the values of the vendor firmware.
 */

#include <linux/bits.h>
#include <linux/dma-mapping.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#include <sound/control.h>
#include <sound/core.h>
#include <sound/initval.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/tlv.h>

#define AUD_BASE_ADDR		0x0d0	/* the ring buffers are relative to it */
#define AUD_INC			0x0d4	/* add AUD_DELTA to the fill levels */
#define AUD_DELTA		0x0d8
#define AUD_FIFO_ENABLE		0x0dc
#define AUD_FIFO_RESET		0x0e8
#define AUD_FIFO_BASE(n)	(0x200 + (n) * 0x10)
#define AUD_FIFO_LENGTH(n)	(0x204 + (n) * 0x10)
#define AUD_FIFO_PTR(n)		(0x208 + (n) * 0x10)
#define AUD_FIFO_PTR_MASK	GENMASK(23, 0)
#define AUD_FIFO_LEVEL(n)	(0x20c + (n) * 0x10)	/* bytes left to play */
#define AUD_MASTER_GAIN		0x380
#define AUD_MASTER_GAIN_UNITY	0x80000000U
#define AUD_PCM_GAIN_A0		0x3c4	/* one byte per channel, 0x80 is 0 dB */

#define AUD_BUFFER_BYTES	(96 * 1024)
/* The pointer of a capture fifo runs ahead of the samples in memory */
#define AUD_CAPTURE_LAG		(32 * 6)
#define AUD_LOST_BYTES		(128 * 6)	/* more than two bursts of doubt */

enum gemini_snd_stream_id {
	GEMINI_SND_FRONT,		/* playback, front speakers */
	GEMINI_SND_ADC,			/* capture, analog inputs */
	GEMINI_SND_MONITOR,		/* capture, output of the mixer */
	GEMINI_SND_STREAMS
};

static const unsigned int gemini_snd_fifo[GEMINI_SND_STREAMS] = {
	[GEMINI_SND_FRONT] = 0,
	[GEMINI_SND_ADC] = 10,
	[GEMINI_SND_MONITOR] = 12,
};

struct gemini_snd;

struct gemini_snd_stream {
	struct gemini_snd *snd;
	void __iomem *base;
	struct snd_pcm_substream *substream;
	struct hrtimer timer;
	ktime_t period;
	snd_pcm_uframes_t queued;	/* application pointer known to the block */
	unsigned int fifo;
	u32 offset;			/* of the ring buffer */
	struct snd_dma_buffer buffer;	/* managed by the device, not by the core */
	bool running;
	bool lagging;			/* capture: nothing safe to read yet */
	u32 vendor_base;		/* shared mode: what the firmware had set up */
	u32 vendor_length;
	bool vendor_enabled;
};

struct gemini_snd {
	void __iomem *base;
	spinlock_t lock;	/* registers shared by all streams */
	struct gemini_snd_stream stream[GEMINI_SND_STREAMS];
	u8 volume[2];
	bool shared;		/* the vendor firmware runs the block, we only borrow fifos */
};

static struct gemini_snd_stream *
gemini_snd_get_stream(struct snd_pcm_substream *substream)
{
	/* The private data of the substream is not set before it is opened */
	struct gemini_snd *g = snd_pcm_chip(substream->pcm);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		return &g->stream[GEMINI_SND_FRONT];

	return &g->stream[substream->pcm->device ? GEMINI_SND_MONITOR :
						   GEMINI_SND_ADC];
}

static bool shared;
module_param(shared, bool, 0444);
MODULE_PARM_DESC(shared, "the vendor firmware on the second processor keeps running the block");

static unsigned int made_up;
module_param(made_up, uint, 0444);
MODULE_PARM_DESC(made_up, "how often an amount lost to the vendor firmware was added again");

static const struct snd_pcm_hardware gemini_snd_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_SYNC_APPLPTR,
	.formats = SNDRV_PCM_FMTBIT_S24_3BE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 2,
	.channels_max = 2,
	.buffer_bytes_max = AUD_BUFFER_BYTES,
	.period_bytes_min = 384,
	.period_bytes_max = AUD_BUFFER_BYTES / 2,
	.periods_min = 2,
	.periods_max = 128,
};

/*
 * AUD_DELTA and AUD_INC are shared with the vendor firmware, and there is no
 * lock between the processors: when it writes its amount between our two
 * writes, ours is lost. The fifo then runs empty while ALSA takes it for full,
 * and nothing ever moves again. Compare the levels and add what is missing.
 */
static void gemini_snd_make_up(struct gemini_snd_stream *g)
{
	struct snd_pcm_runtime *runtime = g->substream->runtime;
	u32 enabled, val, level;
	ssize_t missing;

	guard(spinlock_irqsave)(&g->snd->lock);
	level = readl(g->base + AUD_FIFO_LEVEL(g->fifo)) & AUD_FIFO_PTR_MASK;
	missing = frames_to_bytes(runtime, snd_pcm_playback_hw_avail(runtime));
	missing -= level;
	if (missing < AUD_LOST_BYTES || missing > snd_pcm_lib_buffer_bytes(g->substream))
		return;

	enabled = readl(g->base + AUD_FIFO_ENABLE);
	if (readl_poll_timeout_atomic(g->base + AUD_INC, val,
				      !(val & enabled), 1, 100))
		return;

	writel(missing, g->base + AUD_DELTA);
	writel(BIT(g->fifo), g->base + AUD_INC);
	made_up++;
}

static enum hrtimer_restart gemini_snd_timer(struct hrtimer *timer)
{
	struct gemini_snd_stream *g = container_of(timer, struct gemini_snd_stream,
						   timer);

	if (!READ_ONCE(g->running))
		return HRTIMER_NORESTART;

	snd_pcm_period_elapsed(g->substream);
	if (g->snd->shared &&
	    g->substream->stream == SNDRV_PCM_STREAM_PLAYBACK &&
	    READ_ONCE(g->running))
		gemini_snd_make_up(g);
	hrtimer_forward_now(timer, g->period);

	return HRTIMER_RESTART;
}

/* Tell the block about the samples written or read since the last call */
static int gemini_snd_queue(struct gemini_snd_stream *g)
{
	struct snd_pcm_runtime *runtime = g->substream->runtime;
	snd_pcm_uframes_t appl = READ_ONCE(runtime->control->appl_ptr);
	snd_pcm_sframes_t frames = appl - g->queued;
	u32 enabled, val;
	int ret;

	if (frames < 0)
		frames += runtime->boundary;
	if (!frames)
		return 0;
	/* Taking samples back is not possible */
	if (frames > runtime->buffer_size)
		return -EINVAL;

	/*
	 * The amount and the kick are shared, they have to belong together. The
	 * bits of streams that do not run can stay set and have to be ignored.
	 */
	scoped_guard(spinlock_irqsave, &g->snd->lock) {
		enabled = readl(g->base + AUD_FIFO_ENABLE);
		ret = readl_poll_timeout_atomic(g->base + AUD_INC, val,
						!(val & enabled), 1, 100);
		if (ret)
			return ret;

		dma_wmb();
		writel(frames_to_bytes(runtime, frames), g->base + AUD_DELTA);
		writel(BIT(g->fifo), g->base + AUD_INC);
	}
	g->queued = appl;

	return 0;
}

static void gemini_snd_enable(struct gemini_snd_stream *g, bool on)
{
	u32 val;

	guard(spinlock_irqsave)(&g->snd->lock);
	val = readl(g->base + AUD_FIFO_ENABLE) & ~BIT(g->fifo);
	if (on)
		val |= BIT(g->fifo);
	writel(val, g->base + AUD_FIFO_ENABLE);
}

static int gemini_snd_open(struct snd_pcm_substream *substream)
{
	struct gemini_snd_stream *g = gemini_snd_get_stream(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	int ret;

	runtime->hw = gemini_snd_hw;
	runtime->hw.buffer_bytes_max = g->buffer.bytes;
	runtime->hw.period_bytes_max = g->buffer.bytes / 2;
	g->substream = substream;
	snd_pcm_set_runtime_buffer(substream, &g->buffer);

	/*
	 * The block transfers bursts of 16 samples and wraps at multiples of 64
	 * bytes only, with other sizes it plays memory behind the ring buffer.
	 */
	ret = snd_pcm_hw_constraint_step(runtime, 0,
					 SNDRV_PCM_HW_PARAM_BUFFER_SIZE, 64);
	if (ret < 0)
		return ret;

	return snd_pcm_hw_constraint_step(runtime, 0,
					  SNDRV_PCM_HW_PARAM_PERIOD_SIZE, 8);
}

/* Hand a borrowed fifo back the way the firmware had it */
static int gemini_snd_close(struct snd_pcm_substream *substream)
{
	struct gemini_snd_stream *g = gemini_snd_get_stream(substream);
	u32 val;

	if (!g->snd->shared)
		return 0;

	gemini_snd_enable(g, false);
	writel(g->vendor_base, g->base + AUD_FIFO_BASE(g->fifo));
	writel(g->vendor_length, g->base + AUD_FIFO_LENGTH(g->fifo));
	writel(BIT(g->fifo), g->base + AUD_FIFO_RESET);
	readl_poll_timeout(g->base + AUD_FIFO_RESET, val,
			   !(val & BIT(g->fifo)), 10, 10000);
	gemini_snd_enable(g, g->vendor_enabled);

	return 0;
}

static int gemini_snd_prepare(struct snd_pcm_substream *substream)
{
	struct gemini_snd_stream *g = gemini_snd_get_stream(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	u32 val;
	int ret;

	hrtimer_cancel(&g->timer);

	gemini_snd_enable(g, false);
	writel(g->offset, g->base + AUD_FIFO_BASE(g->fifo));
	writel(snd_pcm_lib_buffer_bytes(substream), g->base + AUD_FIFO_LENGTH(g->fifo));
	writel(BIT(g->fifo), g->base + AUD_FIFO_RESET);
	ret = readl_poll_timeout(g->base + AUD_FIFO_RESET, val,
				 !(val & BIT(g->fifo)), 10, 10000);
	if (ret)
		return ret;

	g->queued = 0;
	g->lagging = true;
	g->period = ns_to_ktime(div_u64((u64)runtime->period_size * NSEC_PER_SEC,
					runtime->rate));

	return 0;
}

/* A stopped fifo holds its last sample: mute, or it stays at the output as DC */
static void gemini_snd_set_volume(struct gemini_snd *g)
{
	bool on = READ_ONCE(g->stream[GEMINI_SND_FRONT].running);
	u32 val;

	guard(spinlock_irqsave)(&g->lock);
	val = readl(g->base + AUD_PCM_GAIN_A0) & GENMASK(31, 16);
	if (on)
		val |= g->volume[1] << 8 | g->volume[0];
	writel(val, g->base + AUD_PCM_GAIN_A0);
}

static int gemini_snd_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct gemini_snd_stream *g = gemini_snd_get_stream(substream);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
		WRITE_ONCE(g->running, true);
		if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
			gemini_snd_set_volume(g->snd);
		gemini_snd_enable(g, true);
		hrtimer_start(&g->timer, g->period, HRTIMER_MODE_REL_SOFT);
		return gemini_snd_queue(g);
	case SNDRV_PCM_TRIGGER_STOP:
		WRITE_ONCE(g->running, false);
		if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
			gemini_snd_set_volume(g->snd);
		gemini_snd_enable(g, false);
		return 0;
	default:
		return -EINVAL;
	}
}

static int gemini_snd_sync_stop(struct snd_pcm_substream *substream)
{
	struct gemini_snd_stream *g = gemini_snd_get_stream(substream);

	hrtimer_cancel(&g->timer);

	return 0;
}

static int gemini_snd_ack(struct snd_pcm_substream *substream)
{
	struct gemini_snd_stream *g = gemini_snd_get_stream(substream);

	return READ_ONCE(g->running) ? gemini_snd_queue(g) : 0;
}

static snd_pcm_uframes_t gemini_snd_pointer(struct snd_pcm_substream *substream)
{
	struct gemini_snd_stream *g = gemini_snd_get_stream(substream);
	u32 pos = readl(g->base + AUD_FIFO_PTR(g->fifo)) & AUD_FIFO_PTR_MASK;

	if (pos >= snd_pcm_lib_buffer_bytes(substream))
		pos = 0;

	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		if (g->lagging && pos < AUD_CAPTURE_LAG)
			return 0;
		g->lagging = false;
		if (pos < AUD_CAPTURE_LAG)
			pos += snd_pcm_lib_buffer_bytes(substream);
		pos -= AUD_CAPTURE_LAG;
	}

	return bytes_to_frames(substream->runtime, pos);
}

static int gemini_snd_mmap(struct snd_pcm_substream *substream,
			   struct vm_area_struct *vma)
{
	struct snd_dma_buffer *buffer = snd_pcm_get_dma_buf(substream);

	if (gemini_snd_get_stream(substream)->snd->shared) {
		vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
		return vm_iomap_memory(vma, buffer->addr, buffer->bytes);
	}

	return dma_mmap_coherent(substream->pcm->card->dev, vma, buffer->area,
				 buffer->addr, buffer->bytes);
}

static const struct snd_pcm_ops gemini_snd_ops = {
	.open = gemini_snd_open,
	.close = gemini_snd_close,
	.prepare = gemini_snd_prepare,
	.trigger = gemini_snd_trigger,
	.sync_stop = gemini_snd_sync_stop,
	.ack = gemini_snd_ack,
	.pointer = gemini_snd_pointer,
	.mmap = gemini_snd_mmap,
};

static int gemini_snd_volume_info(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 2;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 0x80;

	return 0;
}

static int gemini_snd_volume_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *value)
{
	struct gemini_snd *g = snd_kcontrol_chip(kcontrol);

	value->value.integer.value[0] = g->volume[0];
	value->value.integer.value[1] = g->volume[1];

	return 0;
}

static int gemini_snd_volume_put(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *value)
{
	struct gemini_snd *g = snd_kcontrol_chip(kcontrol);
	long left = value->value.integer.value[0];
	long right = value->value.integer.value[1];

	if (left < 0 || left > 0x80 || right < 0 || right > 0x80)
		return -EINVAL;
	if (g->volume[0] == left && g->volume[1] == right)
		return 0;

	g->volume[0] = left;
	g->volume[1] = right;
	gemini_snd_set_volume(g);

	return 1;
}

static const DECLARE_TLV_DB_LINEAR(gemini_snd_tlv, TLV_DB_GAIN_MUTE, 0);

static const struct snd_kcontrol_new gemini_snd_volume = {
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
	.name = "PCM Playback Volume",
	.access = SNDRV_CTL_ELEM_ACCESS_READWRITE |
		  SNDRV_CTL_ELEM_ACCESS_TLV_READ,
	.info = gemini_snd_volume_info,
	.get = gemini_snd_volume_get,
	.put = gemini_snd_volume_put,
	.tlv.p = gemini_snd_tlv,
};

/*
 * Clocks, converters and signal paths as the vendor firmware leaves them. The
 * boot loader does not touch the block, so after a cold start nothing runs
 * without them: the fifo pointers stand still.
 */
static const struct {
	u16 reg;
	u32 val;
} gemini_snd_cold[] = {
	{ 0x004, 0x001f4fef },
	{ 0x008, 0x0000004d },
	{ 0x00c, 0x00000030 },
	{ 0x010, 0x0000005c },
	{ 0x014, 0xc79bff40 },
	{ 0x018, 0x83060306 },
	{ 0x020, 0x005c004d },
	{ 0x028, 0x00004002 },
	{ 0x030, 0x40009800 },
	{ 0x080, 0x0000000f },
	{ 0x088, 0x00000300 },
	{ 0x0c8, 0x01000010 },
	{ 0x100, 0x00016883 },
	{ 0x104, 0x0000e003 },
	{ 0x108, 0x0000c887 },
	{ 0x10c, 0x0000e883 },
	{ 0x110, 0x0000e003 },
	{ 0x114, 0x0000e883 },
	{ 0x11c, 0x0000e887 },
	{ 0x120, 0x0000e001 },
	{ 0x124, 0x0000c887 },
	{ 0x134, 0x0000e883 },
	{ 0x138, 0x0000e003 },
	{ 0x140, 0x0000005c },
	{ 0x154, 0x3f044ff0 },
	{ 0x158, 0x06c60606 },
	{ 0x15c, 0x17171717 },
	{ 0x164, 0x8010001f },
	{ 0x1cc, 0x000318c6 },
	{ 0x1ec, 0x00440000 },
	{ 0x388, 0x80808080 },
	{ 0x38c, 0x00808000 },
	{ 0x390, 0x00008080 },
	{ 0x394, 0x0000007f },
	{ 0x398, 0x00420000 },
	{ 0x39c, 0x00002040 },
	{ 0x3a0, 0x00000912 },
	{ 0x3a4, 0x76543210 },
	{ 0x3a8, 0x00000098 },
	{ 0x3ac, 0x76543210 },
	{ 0x3b0, 0x00008000 },
	{ 0x3b4, 0x00000100 },
	{ 0x3b8, 0x00000100 },
	{ 0x3bc, 0x00000100 },
	{ 0x3c0, 0x00010038 },
	{ 0x3c4, 0x80808080 },
	{ 0x3d4, 0x00000008 },
	{ 0x3e0, 0x76543210 },
};

/* Zero after a chip reset, never zero while the block is set up */
#define AUD_CLOCK_CONFIG0	0x100

static void gemini_snd_cold_start(struct gemini_snd *g)
{
	unsigned int i;

	if (readl(g->base + AUD_CLOCK_CONFIG0))
		return;

	for (i = 0; i < ARRAY_SIZE(gemini_snd_cold); i++)
		writel(gemini_snd_cold[i].val, g->base + gemini_snd_cold[i].reg);
}

/* Runs before the ring buffers are freed, the block must not write to them */
static void gemini_snd_stop(void *data)
{
	struct gemini_snd *g = data;

	writel(0, g->base + AUD_FIFO_ENABLE);
	usleep_range(1000, 2000);
}

/*
 * The firmware on the second processor mixes and drives the converters, the
 * main processor only fills a fifo the firmware leaves idle. Its memory is the
 * firmware's as well: use the whole pages inside it.
 */
static int gemini_snd_borrow(struct device *dev, struct gemini_snd *g)
{
	u32 base = readl(g->base + AUD_BASE_ADDR);
	unsigned int i;

	for (i = 0; i < GEMINI_SND_STREAMS; i++) {
		struct gemini_snd_stream *stream = &g->stream[i];
		phys_addr_t start, end;

		stream->vendor_base = readl(g->base + AUD_FIFO_BASE(stream->fifo));
		stream->vendor_length = readl(g->base + AUD_FIFO_LENGTH(stream->fifo));
		stream->vendor_enabled = readl(g->base + AUD_FIFO_ENABLE) & BIT(stream->fifo);
		start = PAGE_ALIGN(base + stream->vendor_base);
		end = ALIGN_DOWN(base + stream->vendor_base + stream->vendor_length, PAGE_SIZE);
		if (start >= end)
			return dev_err_probe(dev, -EINVAL, "fifo %u has no memory\n", stream->fifo);

		stream->offset = start - base;
		stream->buffer.addr = start;
		stream->buffer.bytes = end - start;
		stream->buffer.area = devm_memremap(dev, start, end - start, MEMREMAP_WC);
		if (IS_ERR(stream->buffer.area))
			return PTR_ERR(stream->buffer.area);
	}

	return 0;
}

static int gemini_snd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_card *card;
	struct gemini_snd *g;
	struct snd_pcm *pcm[2];
	unsigned int i, dir;
	dma_addr_t dma = 0;
	void *buffer = NULL;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = snd_devm_card_new(dev, SNDRV_DEFAULT_IDX1, "GEMINI", THIS_MODULE,
				sizeof(*g), &card);
	if (ret)
		return ret;

	g = card->private_data;
	spin_lock_init(&g->lock);
	g->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(g->base))
		return PTR_ERR(g->base);

	g->shared = shared;
	if (g->shared && !readl(g->base + AUD_FIFO_ENABLE))
		return dev_err_probe(dev, -ENODEV, "the firmware does not run the sound block\n");

	/* All ring buffers have to be close to a common base address */
	if (!g->shared) {
		buffer = dmam_alloc_coherent(dev, GEMINI_SND_STREAMS * AUD_BUFFER_BYTES,
					     &dma, GFP_KERNEL);
		if (!buffer)
			return -ENOMEM;

		ret = devm_add_action_or_reset(dev, gemini_snd_stop, g);
		if (ret)
			return ret;
	}

	for (i = 0; i < GEMINI_SND_STREAMS; i++) {
		struct gemini_snd_stream *stream = &g->stream[i];

		stream->snd = g;
		stream->base = g->base;
		stream->offset = i * AUD_BUFFER_BYTES;
		stream->fifo = gemini_snd_fifo[i];
		hrtimer_setup(&stream->timer, gemini_snd_timer, CLOCK_MONOTONIC,
			      HRTIMER_MODE_REL_SOFT);
		if (g->shared)
			continue;
		stream->buffer.area = buffer + stream->offset;
		stream->buffer.addr = dma + stream->offset;
		stream->buffer.bytes = AUD_BUFFER_BYTES;
	}

	if (g->shared) {
		ret = gemini_snd_borrow(dev, g);
		if (ret)
			return ret;
	}

	ret = snd_pcm_new(card, "GEMINI", 0, 1, 1, &pcm[0]);
	if (ret)
		return ret;
	strscpy(pcm[0]->name, "GEMINI Analog");

	ret = snd_pcm_new(card, "GEMINI Monitor", 1, 0, 1, &pcm[1]);
	if (ret)
		return ret;
	strscpy(pcm[1]->name, "GEMINI Monitor");

	for (i = 0; i < ARRAY_SIZE(pcm); i++) {
		pcm[i]->private_data = g;
		for (dir = 0; dir < 2; dir++) {
			if (pcm[i]->streams[dir].substream)
				snd_pcm_set_ops(pcm[i], dir, &gemini_snd_ops);
		}
	}

	/* Stop everything the boot loader left running, start at -30 dB */
	if (!g->shared) {
		gemini_snd_cold_start(g);
		writel(0, g->base + AUD_FIFO_ENABLE);
		writel(dma, g->base + AUD_BASE_ADDR);
		writel(AUD_MASTER_GAIN_UNITY, g->base + AUD_MASTER_GAIN);
	}
	g->volume[0] = 4;
	g->volume[1] = 4;
	gemini_snd_set_volume(g);

	ret = snd_ctl_add(card, snd_ctl_new1(&gemini_snd_volume, g));
	if (ret)
		return ret;

	strscpy(card->driver, "gemini-snd");
	strscpy(card->shortname, "Sunplus GEMINI");
	strscpy(card->longname, "Sunplus GEMINI 8368-U audio");

	return snd_card_register(card);
}

static const struct of_device_id gemini_snd_of_match[] = {
	{ .compatible = "sunplus,gemini-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, gemini_snd_of_match);

static struct platform_driver gemini_snd_driver = {
	.probe = gemini_snd_probe,
	.driver = {
		.name = "sunplus-gemini-audio",
		.of_match_table = gemini_snd_of_match,
	},
};
module_platform_driver(gemini_snd_driver);

MODULE_DESCRIPTION("Sunplus GEMINI 8368-U audio driver");
MODULE_LICENSE("GPL");
