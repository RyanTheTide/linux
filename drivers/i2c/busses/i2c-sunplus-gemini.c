// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sunplus GEMINI 8368-U I2C master controller driver
 *
 * PIO only. A write of up to 32 bytes followed by a read is sent as a single
 * transfer with a repeated start condition.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/unaligned.h>

/* I2CM register offsets (base PA 0x9c004600, size 0x80) */
#define I2CM_CONTROL0			0x00
#define I2CM_CONTROL1			0x04
#define I2CM_CONTROL2			0x08
#define I2CM_INTERRUPT			0x1c
#define I2CM_INT_EN0			0x20
#define I2CM_MODE			0x24
#define I2CM_CONTROL6			0x30
#define I2CM_INT_EN1			0x34
#define I2CM_STATUS3			0x38
#define I2CM_STATUS4			0x3c
#define I2CM_INT_EN2			0x40
#define I2CM_CONTROL7			0x44
#define I2CM_VERSION			0x5c
#define I2CM_DATA0			0x60

/* I2CM_CONTROL0 (0x00) */
#define I2CM_CTL0_FREQ_MASK		GENMASK(26, 24)
#define I2CM_CTL0_PREFETCH		BIT(18)
#define I2CM_CTL0_RESTART_EN		BIT(17)
#define I2CM_CTL0_SUBADDR_EN		BIT(16)
#define I2CM_CTL0_SW_RESET		BIT(15)
#define I2CM_CTL0_SLAVE_ADDR_MASK	GENMASK(7, 1)

/* I2CM_CONTROL1 (0x04) - level-pulsed status clear bits */
#define I2CM_CTL1_ALL_CLR		GENMASK(9, 0)
#define I2CM_CTL1_EMPTY_THRES_CLR	BIT(6)

/* I2CM_CONTROL2 (0x08) */
#define I2CM_CTL2_SCL_DELAY_MASK	GENMASK(25, 24)
#define I2CM_CTL2_FREQ_CUSTOM_MASK	GENMASK(10, 0)

/* I2CM_INTERRUPT (0x1c) - status flags */
#define I2CM_INT_SCL_HOLD_TOO_LONG	BIT(11)
#define I2CM_INT_FULL			BIT(9)
#define I2CM_INT_EMPTY			BIT(8)
#define I2CM_INT_EMPTY_THRESHOLD	BIT(6)
#define I2CM_INT_DATA_NACK		BIT(5)
#define I2CM_INT_ADDRESS_NACK		BIT(4)
#define I2CM_INT_DONE			BIT(1)

/* I2CM_INT_EN0 (0x20) */
#define I2CM_EN0_SCL_HOLD_TOO_LONG	BIT(13)
#define I2CM_EN0_EMPTY_THRES_MASK	GENMASK(11, 9)
#define I2CM_EN0_EMPTY			BIT(8)
#define I2CM_EN0_EMPTY_THRESHOLD	BIT(6)
#define I2CM_EN0_DATA_NACK		BIT(5)
#define I2CM_EN0_ADDRESS_NACK		BIT(4)
#define I2CM_EN0_DONE			BIT(1)

/* I2CM_MODE (0x24) */
#define I2CM_MODE_DMA_EN		BIT(2)
#define I2CM_MODE_AUTO_MODE		BIT(1)
#define I2CM_MODE_MANUAL_TRIG		BIT(0)

/* I2CM_CONTROL7 (0x44) */
#define I2CM_CTL7_RDCOUNT_MASK		GENMASK(31, 16)
#define I2CM_CTL7_WRCOUNT_MASK		GENMASK(15, 0)

/*
 * GEMINI 8368-U MOON0 clock/reset offsets (base PA 0x9c000000).
 * Hi-16 write-masked: BIT(16 + bit) selects BIT(bit).
 */
#define GEMINI_MOON0_CLKEN2		0x0c
#define GEMINI_MOON0_GCLKEN2		0x34
#define GEMINI_MOON0_RESET2		0x5c
#define GEMINI_MOON0_I2CM0_BIT		BIT(10)
#define GEMINI_MOON0_I2CM0_MASK		BIT(26)

#define I2CM_DEFAULT_SRC_CLK_HZ		27000000U
#define I2CM_MAX_BUS_FREQ_HZ		I2C_MAX_FAST_MODE_FREQ
#define I2CM_FIFO_BYTES			32U
#define I2CM_RX_BURST_BYTES		16U
#define I2CM_RX_BURST_DWORDS		(I2CM_RX_BURST_BYTES / 4)
#define I2CM_RX_BURST_INT_MASK		0x80008000U
#define I2CM_RX_OVERFLOW_INT_MASK	0xffffffffU
#define I2CM_TX_EMPTY_THRESHOLD		4U	/* 4 dwords = 16 bytes */
#define I2CM_XFER_TIMEOUT_MS		500U
#define I2CM_STOP_US			50U	/* a few bit times at 100 kHz */

enum sp_i2cm_state {
	SP_I2CM_IDLE = 0,
	SP_I2CM_WRITE,
	SP_I2CM_READ,
};

struct sp_i2cm_dev {
	struct device *dev;
	struct i2c_adapter adap;
	void __iomem *regs;
	struct regmap *moon0;
	struct clk *clk;
	struct reset_control *rstc;
	unsigned long src_clk_hz;
	u32 bus_freq_hz;
	int irq;

	spinlock_t lock;	/* protects the transfer state below */
	struct completion done;

	enum sp_i2cm_state state;
	u8 *buf;
	u32 total_len;
	u32 pos;
	u32 burst_cnt;
	u32 burst_rem;
	u32 reg_idx;
	int err;
};

static inline void sp_i2cm_status_clear(struct sp_i2cm_dev *i2c, u32 mask)
{
	u32 val;

	val = readl(i2c->regs + I2CM_CONTROL1);
	writel(val | mask, i2c->regs + I2CM_CONTROL1);
	val = readl(i2c->regs + I2CM_CONTROL1);
	writel(val & ~mask, i2c->regs + I2CM_CONTROL1);
}

static inline void sp_i2cm_rdata_flag_clear(struct sp_i2cm_dev *i2c, u32 mask)
{
	writel(mask, i2c->regs + I2CM_CONTROL6);
	writel(0, i2c->regs + I2CM_CONTROL6);
}

static void sp_i2cm_disable_irqs(struct sp_i2cm_dev *i2c)
{
	writel(0, i2c->regs + I2CM_INT_EN0);
	writel(0, i2c->regs + I2CM_INT_EN1);
	writel(0, i2c->regs + I2CM_INT_EN2);
}

static void sp_i2cm_hw_reset(struct sp_i2cm_dev *i2c)
{
	u32 val;

	val = readl(i2c->regs + I2CM_CONTROL0);
	writel(val | I2CM_CTL0_SW_RESET, i2c->regs + I2CM_CONTROL0);
	udelay(2);
}

static void sp_i2cm_set_bus_freq(struct sp_i2cm_dev *i2c)
{
	u32 src_khz = i2c->src_clk_hz / 1000;
	u32 bus_khz = max(i2c->bus_freq_hz / 1000, 1U);
	u32 div, ctl0, ctl2;

	/*
	 *   div = DIV_ROUND_UP(27000, freq_khz) - 1, clamped to 11 bits (0x7ff).
	 *   control0[26:24] = 0 selects custom divider in control2[10:0].
	 */
	div = DIV_ROUND_UP(src_khz, bus_khz);
	if (div > 0)
		div -= 1;
	if (div > FIELD_MAX(I2CM_CTL2_FREQ_CUSTOM_MASK))
		div = FIELD_MAX(I2CM_CTL2_FREQ_CUSTOM_MASK);

	ctl0 = readl(i2c->regs + I2CM_CONTROL0);
	ctl0 &= ~I2CM_CTL0_FREQ_MASK;
	writel(ctl0, i2c->regs + I2CM_CONTROL0);

	ctl2 = readl(i2c->regs + I2CM_CONTROL2);
	ctl2 &= ~(I2CM_CTL2_FREQ_CUSTOM_MASK | I2CM_CTL2_SCL_DELAY_MASK);
	ctl2 |= FIELD_PREP(I2CM_CTL2_FREQ_CUSTOM_MASK, div);
	writel(ctl2, i2c->regs + I2CM_CONTROL2);
}

static void sp_i2cm_load_tx_fifo(struct sp_i2cm_dev *i2c, const u8 *buf,
				 u32 len)
{
	u8 tmp[I2CM_FIFO_BYTES] = { 0 };
	u32 i;

	memcpy(tmp, buf, min(len, I2CM_FIFO_BYTES));
	for (i = 0; i < I2CM_FIFO_BYTES / 4; i++)
		writel(get_unaligned_le32(&tmp[i * 4]),
		       i2c->regs + I2CM_DATA0 + i * 4);
}

static void sp_i2cm_finish_locked(struct sp_i2cm_dev *i2c, int err)
{
	sp_i2cm_disable_irqs(i2c);
	i2c->err = err;
	i2c->state = SP_I2CM_IDLE;
	complete(&i2c->done);
}

static void sp_i2cm_handle_write_irq(struct sp_i2cm_dev *i2c, u32 status)
{
	u32 i;

	if (status & I2CM_INT_ADDRESS_NACK) {
		sp_i2cm_finish_locked(i2c, -ENXIO);
		return;
	}

	if (status & I2CM_INT_DATA_NACK) {
		sp_i2cm_finish_locked(i2c, -EIO);
		return;
	}

	if (status & I2CM_INT_SCL_HOLD_TOO_LONG) {
		sp_i2cm_hw_reset(i2c);
		sp_i2cm_finish_locked(i2c, -ETIMEDOUT);
		return;
	}

	if (status & I2CM_INT_DONE) {
		sp_i2cm_finish_locked(i2c, 0);
		return;
	}

	if (status & I2CM_INT_EMPTY) {
		sp_i2cm_hw_reset(i2c);
		sp_i2cm_finish_locked(i2c, -EIO);
		return;
	}

	if (i2c->burst_cnt > 0 && (status & I2CM_INT_EMPTY_THRESHOLD)) {
		for (i = 0; i < I2CM_TX_EMPTY_THRESHOLD && i2c->burst_cnt > 0; i++) {
			u8 word[4] = { 0 };
			u32 j;

			for (j = 0; j < 4; j++) {
				if (i2c->pos < i2c->total_len)
					word[j] = i2c->buf[i2c->pos];
				i2c->pos++;
			}

			writel(get_unaligned_le32(word), i2c->regs + I2CM_DATA0);
			i2c->burst_cnt--;

			if (i2c->burst_cnt == 0) {
				u32 en0 = readl(i2c->regs + I2CM_INT_EN0);

				en0 &= ~(I2CM_EN0_EMPTY_THRESHOLD | I2CM_EN0_EMPTY);
				writel(en0, i2c->regs + I2CM_INT_EN0);
			}
		}

		sp_i2cm_status_clear(i2c, I2CM_CTL1_EMPTY_THRES_CLR);
	}
}

static void sp_i2cm_drain_rx_bursts(struct sp_i2cm_dev *i2c)
{
	u32 rdata_flag = readl(i2c->regs + I2CM_STATUS3);
	u32 tries;

	/*
	 * Always inspect the 16-byte half matching reg_idx first so that if
	 * both halves are ready simultaneously, data is drained in strict
	 * FIFO order and the matching half is cleared in CONTROL6.
	 */
	for (tries = 0; tries < 2 && i2c->burst_cnt > 0; tries++) {
		u32 half = (i2c->reg_idx >> 2) & 1U;
		u32 ready_bit = BIT(15 + half * 16);
		u32 j;

		if (!(rdata_flag & ready_bit))
			break;

		for (j = 0; j < I2CM_RX_BURST_DWORDS; j++) {
			u32 idx = (i2c->reg_idx + j) & 7U;
			u32 val = readl(i2c->regs + I2CM_DATA0 + idx * 4);

			put_unaligned_le32(val, &i2c->buf[i2c->pos]);
			i2c->pos += 4;
		}

		sp_i2cm_rdata_flag_clear(i2c, 0xffffU << (half * 16));
		i2c->reg_idx = (i2c->reg_idx + I2CM_RX_BURST_DWORDS) & 7U;
		i2c->burst_cnt--;
	}
}

static void sp_i2cm_handle_read_irq(struct sp_i2cm_dev *i2c, u32 status,
				    u32 overflow)
{
	if (status & I2CM_INT_ADDRESS_NACK) {
		sp_i2cm_finish_locked(i2c, -ENXIO);
		return;
	}

	if (status & I2CM_INT_DATA_NACK) {
		sp_i2cm_finish_locked(i2c, -EIO);
		return;
	}

	if (status & I2CM_INT_SCL_HOLD_TOO_LONG) {
		sp_i2cm_hw_reset(i2c);
		sp_i2cm_finish_locked(i2c, -ETIMEDOUT);
		return;
	}

	/*
	 * The interrupt came too late and data is lost. Let the transfer run to
	 * its end, stopping in the middle would leave the bus busy.
	 */
	if (overflow && !i2c->err) {
		i2c->err = -EAGAIN;
		i2c->burst_cnt = 0;
		i2c->burst_rem = 0;
		writel(0, i2c->regs + I2CM_INT_EN1);
		writel(0, i2c->regs + I2CM_INT_EN2);
	}

	if (i2c->burst_cnt > 0)
		sp_i2cm_drain_rx_bursts(i2c);

	if (status & I2CM_INT_DONE) {
		/* A block is missing, do not pass on an incomplete buffer */
		if (i2c->burst_cnt > 0) {
			sp_i2cm_finish_locked(i2c, -EAGAIN);
			return;
		}

		if (i2c->burst_rem > 0) {
			u8 tmp[I2CM_RX_BURST_BYTES];
			u32 dwords = DIV_ROUND_UP(i2c->burst_rem, 4);
			u32 j;

			for (j = 0; j < dwords; j++) {
				u32 idx = (i2c->reg_idx + j) & 7U;
				u32 val = readl(i2c->regs + I2CM_DATA0 + idx * 4);

				put_unaligned_le32(val, &tmp[j * 4]);
			}

			memcpy(&i2c->buf[i2c->pos], tmp, i2c->burst_rem);
			i2c->pos += i2c->burst_rem;
		}

		sp_i2cm_finish_locked(i2c, i2c->err);
	}
}

static irqreturn_t sp_i2cm_irq(int irq, void *dev_id)
{
	struct sp_i2cm_dev *i2c = dev_id;
	unsigned long flags;
	u32 status, overflow;

	spin_lock_irqsave(&i2c->lock, flags);

	/*
	 * Clear only what was seen. A transfer may finish right after the read,
	 * and clearing that as well would lose the interrupt.
	 */
	status = readl(i2c->regs + I2CM_INTERRUPT);
	sp_i2cm_status_clear(i2c, status & I2CM_CTL1_ALL_CLR);
	overflow = readl(i2c->regs + I2CM_STATUS4);

	switch (i2c->state) {
	case SP_I2CM_WRITE:
		sp_i2cm_handle_write_irq(i2c, status);
		break;
	case SP_I2CM_READ:
		sp_i2cm_handle_read_irq(i2c, status, overflow);
		break;
	case SP_I2CM_IDLE:
	default:
		sp_i2cm_disable_irqs(i2c);
		spin_unlock_irqrestore(&i2c->lock, flags);
		return IRQ_NONE;
	}

	spin_unlock_irqrestore(&i2c->lock, flags);
	return IRQ_HANDLED;
}

static int sp_i2cm_wait_done(struct sp_i2cm_dev *i2c)
{
	unsigned long time_left, flags;
	int ret;

	time_left = wait_for_completion_timeout(&i2c->done,
						msecs_to_jiffies(I2CM_XFER_TIMEOUT_MS));

	/*
	 * The STOP condition follows after the interrupt. A reset before that
	 * leaves the bus busy and the next transfers to any device fail.
	 */
	if (time_left)
		usleep_range(I2CM_STOP_US, 2 * I2CM_STOP_US);

	spin_lock_irqsave(&i2c->lock, flags);
	if (!time_left) {
		sp_i2cm_disable_irqs(i2c);
		sp_i2cm_status_clear(i2c, I2CM_CTL1_ALL_CLR);
		sp_i2cm_hw_reset(i2c);
		i2c->state = SP_I2CM_IDLE;
		ret = -ETIMEDOUT;
	} else {
		ret = i2c->err;
		sp_i2cm_hw_reset(i2c);
	}
	spin_unlock_irqrestore(&i2c->lock, flags);

	return ret;
}

static int sp_i2cm_xfer_write(struct sp_i2cm_dev *i2c, u16 addr,
			      const u8 *buf, u32 len)
{
	unsigned long flags;
	u32 ctl0, mode, int_en0;
	u32 burst_cnt = 0;

	if (len > 0xffffU)
		return -EINVAL;

	if (len > I2CM_FIFO_BYTES)
		burst_cnt = DIV_ROUND_UP(len - I2CM_FIFO_BYTES, 4);

	spin_lock_irqsave(&i2c->lock, flags);

	reinit_completion(&i2c->done);
	i2c->state = SP_I2CM_WRITE;
	i2c->buf = (u8 *)buf;
	i2c->total_len = len;
	i2c->pos = min(len, I2CM_FIFO_BYTES);
	i2c->burst_cnt = burst_cnt;
	i2c->burst_rem = 0;
	i2c->reg_idx = 0;
	i2c->err = 0;

	sp_i2cm_hw_reset(i2c);
	sp_i2cm_status_clear(i2c, I2CM_CTL1_ALL_CLR);
	sp_i2cm_set_bus_freq(i2c);

	ctl0 = readl(i2c->regs + I2CM_CONTROL0);
	ctl0 &= ~(I2CM_CTL0_SLAVE_ADDR_MASK | I2CM_CTL0_PREFETCH |
		  I2CM_CTL0_RESTART_EN | I2CM_CTL0_SUBADDR_EN);
	ctl0 |= FIELD_PREP(I2CM_CTL0_SLAVE_ADDR_MASK, addr);
	writel(ctl0, i2c->regs + I2CM_CONTROL0);

	writel(FIELD_PREP(I2CM_CTL7_WRCOUNT_MASK, len),
	       i2c->regs + I2CM_CONTROL7);

	/* PIO manual trigger mode (DMA_EN=0, AUTO_MODE=0) */
	mode = readl(i2c->regs + I2CM_MODE);
	mode &= ~(I2CM_MODE_DMA_EN | I2CM_MODE_AUTO_MODE | I2CM_MODE_MANUAL_TRIG);
	writel(mode, i2c->regs + I2CM_MODE);

	if (len > 0)
		sp_i2cm_load_tx_fifo(i2c, buf, len);

	int_en0 = I2CM_EN0_DONE | I2CM_EN0_ADDRESS_NACK | I2CM_EN0_DATA_NACK;
	if (burst_cnt > 0)
		int_en0 |= I2CM_EN0_EMPTY | I2CM_EN0_EMPTY_THRESHOLD |
			   FIELD_PREP(I2CM_EN0_EMPTY_THRES_MASK,
				      I2CM_TX_EMPTY_THRESHOLD);

	writel(int_en0, i2c->regs + I2CM_INT_EN0);
	writel(0, i2c->regs + I2CM_INT_EN1);
	writel(0, i2c->regs + I2CM_INT_EN2);

	writel(mode | I2CM_MODE_MANUAL_TRIG, i2c->regs + I2CM_MODE);

	spin_unlock_irqrestore(&i2c->lock, flags);

	return sp_i2cm_wait_done(i2c);
}

static int sp_i2cm_xfer_read(struct sp_i2cm_dev *i2c, u16 addr,
			     const u8 *wbuf, u32 wlen, u8 *rbuf, u32 rlen)
{
	unsigned long flags;
	bool restart = wbuf && wlen > 0;
	u32 burst_cnt, burst_rem;
	u32 ctl0, mode, int_en0, int_en1 = 0, int_en2 = 0;

	if (rlen == 0 || rlen > 0xffffU)
		return -EINVAL;

	if (restart && wlen > I2CM_FIFO_BYTES)
		return -EINVAL;

	burst_cnt = rlen / I2CM_RX_BURST_BYTES;
	burst_rem = rlen % I2CM_RX_BURST_BYTES;

	if (burst_cnt > 0) {
		int_en1 = I2CM_RX_BURST_INT_MASK;
		int_en2 = I2CM_RX_OVERFLOW_INT_MASK;
	}

	spin_lock_irqsave(&i2c->lock, flags);

	reinit_completion(&i2c->done);
	i2c->state = SP_I2CM_READ;
	i2c->buf = rbuf;
	i2c->total_len = rlen;
	i2c->pos = 0;
	i2c->burst_cnt = burst_cnt;
	i2c->burst_rem = burst_rem;
	i2c->reg_idx = 0;
	i2c->err = 0;

	sp_i2cm_hw_reset(i2c);
	sp_i2cm_status_clear(i2c, I2CM_CTL1_ALL_CLR);
	sp_i2cm_set_bus_freq(i2c);

	ctl0 = readl(i2c->regs + I2CM_CONTROL0);
	ctl0 &= ~(I2CM_CTL0_SLAVE_ADDR_MASK | I2CM_CTL0_PREFETCH |
		  I2CM_CTL0_RESTART_EN | I2CM_CTL0_SUBADDR_EN);
	ctl0 |= FIELD_PREP(I2CM_CTL0_SLAVE_ADDR_MASK, addr);
	writel(ctl0, i2c->regs + I2CM_CONTROL0);

	writel(FIELD_PREP(I2CM_CTL7_WRCOUNT_MASK, restart ? wlen : 0) |
	       FIELD_PREP(I2CM_CTL7_RDCOUNT_MASK, rlen),
	       i2c->regs + I2CM_CONTROL7);

	mode = readl(i2c->regs + I2CM_MODE);
	mode &= ~(I2CM_MODE_DMA_EN | I2CM_MODE_AUTO_MODE | I2CM_MODE_MANUAL_TRIG);
	writel(mode, i2c->regs + I2CM_MODE);

	if (restart)
		sp_i2cm_load_tx_fifo(i2c, wbuf, wlen);

	/*
	 * The read mode has to be set last, after the byte count, the trigger
	 * mode and the data. Reads time out otherwise.
	 */
	ctl0 = readl(i2c->regs + I2CM_CONTROL0);
	ctl0 |= I2CM_CTL0_PREFETCH;
	if (restart)
		ctl0 |= I2CM_CTL0_RESTART_EN | I2CM_CTL0_SUBADDR_EN;
	writel(ctl0, i2c->regs + I2CM_CONTROL0);

	int_en0 = I2CM_EN0_DONE | I2CM_EN0_ADDRESS_NACK | I2CM_EN0_DATA_NACK |
		  I2CM_EN0_EMPTY;
	writel(int_en0, i2c->regs + I2CM_INT_EN0);
	writel(int_en1, i2c->regs + I2CM_INT_EN1);
	writel(int_en2, i2c->regs + I2CM_INT_EN2);

	writel(mode | I2CM_MODE_MANUAL_TRIG, i2c->regs + I2CM_MODE);

	spin_unlock_irqrestore(&i2c->lock, flags);

	return sp_i2cm_wait_done(i2c);
}

static int sp_i2cm_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct sp_i2cm_dev *i2c = adap->algo_data;
	int i, ret;

	for (i = 0; i < num; i++) {
		if (msgs[i].flags & I2C_M_TEN)
			return -EOPNOTSUPP;

		/*
		 * Combine a short write (<= 32 bytes) followed by a read to
		 * the same 7-bit address into one hardware repeated-START
		 * transaction (used by Goodix GT9xx 16-bit register reads).
		 */
		if (i + 1 < num &&
		    !(msgs[i].flags & I2C_M_RD) &&
		    (msgs[i + 1].flags & I2C_M_RD) &&
		    !(msgs[i + 1].flags & I2C_M_TEN) &&
		    msgs[i].addr == msgs[i + 1].addr &&
		    msgs[i].len > 0 && msgs[i].len <= I2CM_FIFO_BYTES &&
		    msgs[i + 1].len > 0) {
			ret = sp_i2cm_xfer_read(i2c, msgs[i].addr,
						msgs[i].buf, msgs[i].len,
						msgs[i + 1].buf, msgs[i + 1].len);
			if (ret)
				return ret;
			i++;
			continue;
		}

		if (msgs[i].flags & I2C_M_RD) {
			if (msgs[i].len == 0)
				return -EOPNOTSUPP;
			ret = sp_i2cm_xfer_read(i2c, msgs[i].addr,
						NULL, 0,
						msgs[i].buf, msgs[i].len);
		} else {
			ret = sp_i2cm_xfer_write(i2c, msgs[i].addr,
						 msgs[i].buf, msgs[i].len);
		}

		if (ret)
			return ret;
	}

	return num;
}

static u32 sp_i2cm_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm sp_i2cm_algo = {
	.xfer = sp_i2cm_xfer,
	.functionality = sp_i2cm_func,
};

static const struct i2c_adapter_quirks sp_i2cm_quirks = {
	.max_write_len = 0xffff,
	.max_read_len = 0xffff,
};

static int sp_i2cm_moon0_enable(struct sp_i2cm_dev *i2c)
{
	int ret;

	if (!i2c->moon0)
		return 0;

	/*
	 * Release the reset, enable the clock and turn clock gating off.
	 * All writes use the hardware hi-16 write mask (bit 26), leaving
	 * every other peripheral bit untouched.
	 */
	ret = regmap_write(i2c->moon0, GEMINI_MOON0_RESET2,
			   GEMINI_MOON0_I2CM0_MASK);
	if (ret)
		return ret;

	ret = regmap_write(i2c->moon0, GEMINI_MOON0_CLKEN2,
			   GEMINI_MOON0_I2CM0_MASK | GEMINI_MOON0_I2CM0_BIT);
	if (ret)
		return ret;

	ret = regmap_write(i2c->moon0, GEMINI_MOON0_GCLKEN2,
			   GEMINI_MOON0_I2CM0_MASK);
	if (ret)
		return ret;

	udelay(2);
	return 0;
}

static void sp_i2cm_moon0_disable_action(void *data)
{
	struct sp_i2cm_dev *i2c = data;

	sp_i2cm_disable_irqs(i2c);
	sp_i2cm_hw_reset(i2c);
	regmap_write(i2c->moon0, GEMINI_MOON0_CLKEN2, GEMINI_MOON0_I2CM0_MASK);
}

static void sp_i2cm_rstc_assert_action(void *data)
{
	struct reset_control *rstc = data;

	reset_control_assert(rstc);
}

static int sp_i2cm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct sp_i2cm_dev *i2c;
	struct i2c_timings timings;
	u32 version;
	int ret;

	i2c = devm_kzalloc(dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;

	i2c->dev = dev;
	spin_lock_init(&i2c->lock);
	init_completion(&i2c->done);

	i2c->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2c->regs))
		return PTR_ERR(i2c->regs);

	i2c->irq = platform_get_irq(pdev, 0);
	if (i2c->irq < 0)
		return i2c->irq;

	i2c->clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(i2c->clk))
		return dev_err_probe(dev, PTR_ERR(i2c->clk),
				     "failed to get/enable clock\n");

	if (i2c->clk) {
		i2c->src_clk_hz = clk_get_rate(i2c->clk);
		if (!i2c->src_clk_hz)
			i2c->src_clk_hz = I2CM_DEFAULT_SRC_CLK_HZ;
	} else {
		i2c->src_clk_hz = I2CM_DEFAULT_SRC_CLK_HZ;
	}

	i2c->rstc = devm_reset_control_get_optional_exclusive(dev, NULL);
	if (IS_ERR(i2c->rstc))
		return dev_err_probe(dev, PTR_ERR(i2c->rstc),
				     "failed to get reset control\n");

	if (i2c->rstc) {
		ret = reset_control_deassert(i2c->rstc);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to deassert reset\n");
		ret = devm_add_action_or_reset(dev, sp_i2cm_rstc_assert_action,
					       i2c->rstc);
		if (ret)
			return ret;
	}

	/*
	 * The registers must not be accessed before the clock is enabled.
	 */
	if (of_property_present(np, "sunplus,moon0")) {
		i2c->moon0 = syscon_regmap_lookup_by_phandle(np, "sunplus,moon0");
		if (IS_ERR(i2c->moon0))
			return dev_err_probe(dev, PTR_ERR(i2c->moon0),
					     "sunplus,moon0 unavailable (enable CONFIG_MFD_SYSCON)\n");

		ret = sp_i2cm_moon0_enable(i2c);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to enable I2CM0 in MOON0\n");

		ret = devm_add_action_or_reset(dev, sp_i2cm_moon0_disable_action,
					       i2c);
		if (ret)
			return ret;
	}

	i2c_parse_fw_timings(dev, &timings, true);
	i2c->bus_freq_hz = min(timings.bus_freq_hz, I2CM_MAX_BUS_FREQ_HZ);
	if (!i2c->bus_freq_hz)
		i2c->bus_freq_hz = I2C_MAX_STANDARD_MODE_FREQ;

	/* Safe to touch I2CM registers only after clock/reset enable above */
	sp_i2cm_disable_irqs(i2c);
	sp_i2cm_status_clear(i2c, I2CM_CTL1_ALL_CLR);
	sp_i2cm_hw_reset(i2c);
	version = readl(i2c->regs + I2CM_VERSION);

	ret = devm_request_irq(dev, i2c->irq, sp_i2cm_irq, 0,
			       dev_name(dev), i2c);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq %d\n",
				     i2c->irq);

	strscpy(i2c->adap.name, "Sunplus GEMINI I2C adapter",
		sizeof(i2c->adap.name));
	i2c->adap.owner = THIS_MODULE;
	i2c->adap.algo = &sp_i2cm_algo;
	i2c->adap.retries = 3;
	i2c->adap.quirks = &sp_i2cm_quirks;
	i2c->adap.algo_data = i2c;
	i2c->adap.dev.parent = dev;
	i2c->adap.dev.of_node = np;

	platform_set_drvdata(pdev, i2c);

	ret = devm_i2c_add_adapter(dev, &i2c->adap);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register I2C adapter\n");

	dev_dbg(dev, "Sunplus I2CM registered (ver=0x%08x, bus=%u Hz, src=%lu Hz, irq=%d)\n",
		version, i2c->bus_freq_hz, i2c->src_clk_hz, i2c->irq);

	return 0;
}

static const struct of_device_id sp_i2cm_of_match[] = {
	{ .compatible = "sunplus,gemini-i2cm" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sp_i2cm_of_match);

static struct platform_driver sp_i2cm_driver = {
	.probe = sp_i2cm_probe,
	.driver = {
		.name = "sunplus-gemini-i2cm",
		.of_match_table = sp_i2cm_of_match,
	},
};
module_platform_driver(sp_i2cm_driver);

MODULE_DESCRIPTION("Sunplus GEMINI 8368-U I2C master driver");
MODULE_LICENSE("GPL");
