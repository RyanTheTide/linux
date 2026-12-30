// SPDX-License-Identifier: GPL-2.0-only
/*
 * SDIO host of the Sunplus GEMINI 8368-U
 *
 * The block is the second generation of the Sunplus SD/SDIO host ("spsdv2").
 * It is not compatible with the eMMC host in sunplus-mmc.c. The registers
 * follow the GPL driver Sunplus ships for its 5.10 kernel. Reads can hang on
 * the AXI bus of this SoC, see spsdv2_axi_timeout_cb().
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mmc/card.h>
#include <linux/mmc/core.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/mmc/slot-gpio.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/reset.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/timer.h>

#define SPSDV2_DRV_NAME			"sunplus-spsdv2"
#define SPSDV2_REG_SIZE			0x280
#define SPSDV2_REG_WORDS		(SPSDV2_REG_SIZE / sizeof(u32))

/* Controller registers (base PA 0x9c003e80, size 0x280) */
#define SPSDC_CARD_MEDIATYPE_REG	0x000
#define SPSDC_MEDIA_MASK		GENMASK(2, 0)
#define SPSDC_MEDIA_NONE		0
#define SPSDC_MEDIA_SD			6

#define SPSDC_SDRAM_SECTOR_0_SIZE_REG	0x010
/* Sectors 1..7: addr at 0x014 + i*8, size at 0x018 + i*8 (i = 1..7) */
#define SPSDC_SDRAM_SECTOR_ADDR_REG(i)	(0x014 + (i) * 8)
#define SPSDC_SDRAM_SECTOR_SIZE_REG(i)	(0x018 + (i) * 8)
#define SPSDC_MAX_DMA_SEGS		8

#define SPSDC_SD_INT_REG		0x0b0
#define SPSDC_SDINT_SDCMPEN		BIT(0)
#define SPSDC_SDINT_SDCMP		BIT(1)
#define SPSDC_SDINT_SDCMPCLR		BIT(2)
#define SPSDC_SDINT_SDIOEN		BIT(4)
#define SPSDC_SDINT_SDIO		BIT(5)
#define SPSDC_SDINT_SDIOCLR		BIT(6)

#define SPSDC_SD_PAGE_NUM_REG		0x0b4

#define SPSDC_SD_CONFIG0_REG		0x0b8
#define SPSDC_SDCFG0_PIOMODE		BIT(0)
#define SPSDC_SDCFG0_LEN_MODE		BIT(2)
#define SPSDC_SDCFG0_TRANS_MODE		GENMASK(5, 4)
#define SPSDC_TRANS_CMD			0
#define SPSDC_TRANS_WRITE		1
#define SPSDC_TRANS_READ		2
#define SPSDC_SDCFG0_AUTORSP		BIT(6)
#define SPSDC_SDCFG0_CMDDUMMY		BIT(7)
#define SPSDC_SDCFG0_RSPCHK_EN		BIT(8)

#define SPSDC_SDIO_CTRL_REG		0x0bc
#define SPSDC_SDIO_INT_MULTI_TRIG	BIT(6)

#define SPSDC_SD_RST_REG		0x0c0
#define SPSDC_SD_RST_ALL		0x7

#define SPSDC_SD_CONFIG_REG		0x0c4
#define SPSDC_SDCFG_CLKDIV		GENMASK(11, 0)
#define SPSDC_SDCFG_4BIT		BIT(12)
#define SPSDC_SDCFG_RSPTYPE_136		BIT(13)
#define SPSDC_SDCFG_MMCMODE		BIT(16)
#define SPSDC_SDCFG_8BIT		BIT(18)
#define SPSDC_SDCFG_SDIOMODE		BIT(20)

#define SPSDC_SD_CTRL_REG		0x0c8
#define SPSDC_SDCTRL_TRIGGER		BIT(0)

#define SPSDC_SD_STATUS_REG		0x0cc
#define SPSDC_SDSTATUS_RSP_BUF_FULL	BIT(1)
#define SPSDC_SDSTATUS_TX_EMPTY		BIT(2)
#define SPSDC_SDSTATUS_RX_FULL		BIT(3)
#define SPSDC_SDSTATUS_RSP_TIMEOUT	BIT(6)
#define SPSDC_SDSTATUS_CRC_CHK_TIMEOUT	BIT(7)
#define SPSDC_SDSTATUS_STB_TIMEOUT	BIT(8)
#define SPSDC_SDSTATUS_RSP_CRC7_ERR	BIT(9)
#define SPSDC_SDSTATUS_CRC_TOKEN_ERR	BIT(10)
#define SPSDC_SDSTATUS_RDATA_CRC16_ERR	BIT(11)

#define SPSDC_SD_STATE_REG		0x0d0
#define SPSDC_SDSTATE_MASK		GENMASK(2, 0)
#define SPSDC_SDSTATE_HANG_MASK		GENMASK(15, 8)
#define SPSDC_SDSTATE_HANG_VAL		0x1c00
#define SPSDC_SDSTATE_ERROR		BIT(13)
#define SPSDC_SDSTATE_FINISH		BIT(14)

#define SPSDC_SD_BLOCKSIZE_REG		0x0d4

#define SPSDC_SD_TIMING_CONFIG0_REG	0x0dc
#define SPSDC_TIMING0_INIT_MASK		GENMASK(10, 0)
#define SPSDC_TIMING0_INIT_VAL		0x040
#define SPSDC_TIMING0_HS_EN		BIT(11)
#define SPSDC_TIMING0_WR_DLY		GENMASK(14, 12)

#define SPSDC_SD_TIMING_CONFIG1_REG	0x0e0
#define SPSDC_TIMING1_RD_DLY		GENMASK(15, 13)

#define SPSDC_SD_PIODATATX_REG		0x0e4
#define SPSDC_SD_PIODATARX_REG		0x0e8
#define SPSDC_SD_CMDBUF0_REG		0x0ec
#define SPSDC_SD_CMDBUF1_REG		0x0f0
#define SPSDC_SD_CMDBUF2_REG		0x0f4
#define SPSDC_SD_CMDBUF3_REG		0x0f8
#define SPSDC_SD_CMDBUF4_REG		0x0fc
#define SPSDC_SD_RSPBUF0_3_REG		0x100
#define SPSDC_SD_RSPBUF4_5_REG		0x104

#define SPSDC_DMA_SRCDST_REG		0x204
#define SPSDC_DMA_SRCDST_READ		0x12
#define SPSDC_DMA_SRCDST_WRITE		0x21
#define SPSDC_DMA_SIZE_REG		0x208
#define SPSDC_DMA_HW_STOP_RST_REG	0x20c
#define SPSDC_DMA_HW_STOP_RST_TRIG	0x6
#define SPSDC_DMA_HW_STOP_RST_BUSY	BIT(2)
#define SPSDC_DMA_CTRL_REG		0x210
#define SPSDC_DMA_BASE_ADDR15_0_REG	0x214
#define SPSDC_DMA_BASE_ADDR31_16_REG	0x218

/* Clock, reset, pad and power registers of the SoC */
#define GEMINI_CHIP_ID_8368U		0x0650
#define GEMINI_MOON0_STAMP_OFF		0x00 /* PA 0x9c000000 */
#define GEMINI_MOON0_CLKEN3_OFF		0x10 /* PA 0x9c000010, bit 6 = card1 */
#define GEMINI_MOON0_RESET3_OFF		0x60 /* PA 0x9c000060, bit 6 = card1 */
#define GEMINI_CARD1_HWM_SET		0x00400040
#define GEMINI_CARD1_HWM_CLR		0x00400000

#define GEMINI_MOON2_SD_PAD_OFF		0x0c /* PA 0x9c00010c */
#define GEMINI_MOON2_SD_PAD_VAL		0x00fc00fc

#define GEMINI_PLLH_DCG2_SEL_OFF	0x0c /* PA 0x9c00020c, bits [11:8] */
#define GEMINI_PLLH_ROW_SEL_OFF		0x68 /* PA 0x9c000268, bit 4 */

#define GEMINI_QCH_CARD1_OFF		0x18 /* PA 0x9c000f18 (q_detect id=35) */
#define GEMINI_QCH_PWR_ON		0x00380038
#define GEMINI_QCH_PWR_OFF_BIT5		0x00200000
#define GEMINI_QCH_QREQ_DEASSERT	0x00080000
#define GEMINI_QCH_QREQ_ASSERT		0x00080008
#define GEMINI_QCH_STATE_MASK		0x0d
#define GEMINI_QCH_STATE_ON_0		0x08
#define GEMINI_QCH_STATE_ON_1		0x09
#define GEMINI_QCH_QACCEPT_BIT		BIT(0)

#define GEMINI_AXI_HANG_MASK		0x0c

#define SPSDV2_MIN_CLK			400000
#define SPSDV2_MAX_CLK			50000000
#define SPSDV2_FALLBACK_SRC_CLK		202500000
#define SPSDV2_DEFAULT_DMA_INT_THRESH	1024
#define SPSDV2_CMD_TIMEOUT_MS		5000
#define SPSDV2_MAX_TUNING_RETRIES	64

enum spsdv2_mode {
	SPSDV2_MODE_SD = 0,
	SPSDV2_MODE_EMMC = 1,
	SPSDV2_MODE_SDIO = 2,
};

enum spsdv2_dmapio_mode {
	SPSDV2_DMA_MODE = 0,
	SPSDV2_PIO_MODE = 1,
};

struct spsdv2_of_data {
	enum spsdv2_mode default_mode;
	bool is_gemini;
};

struct spsdv2_tuning_info {
	bool enable_tuning;
	bool need_tuning;
};

struct spsdv2_host {
	struct device *dev;
	struct mmc_host *mmc;
	void __iomem *base;

	/* Optional clock and reset from their own drivers */
	struct clk *clk;
	struct reset_control *rstc;

	/* Optional GEMINI 8368-U direct SoC windows (non-exclusive ioremap) */
	void __iomem *moon0;
	void __iomem *moon2;
	void __iomem *pllh;
	void __iomem *qch;
	void __iomem *axi_mon;

	int irq;
	enum spsdv2_mode mode;
	enum spsdv2_dmapio_mode dmapio_mode;
	bool is_gemini;
	bool is_gemini_650;
	unsigned long src_clk_rate;

	spinlock_t lock; /* protects sd_int RMW, mrq, and AXI hang state */
	struct completion xfer_done;
	struct mmc_request *mrq;

	bool use_int;
	bool dma_use_int;
	u32 dma_int_threshold;
	unsigned char power_mode;

	struct spsdv2_tuning_info tuning;

	/* GEMINI 0x650 AXI hang detection timer & recovery state */
	struct timer_list axi_timer;
	unsigned long axi_poll_jiffies;
	unsigned int timeout_factor;
	bool axi_hang_detected;
	u32 axi_hang_count;
	u32 saved_regs[SPSDV2_REG_WORDS];
};

/*
 * Source clocks in Hz.
 * Indexed by [row (0x9c000268 bit 4)][sel (0x9c00020c bits 11:8)].
 */
static const unsigned long gemini_pllh_subclk_hz[2][12] = {
	{
		720000000, 540000000, 432000000, 360000000,
		308571428, 288000000, 270000000, 240000000,
		216000000, 205714285, 180000000, 172800000,
	},
	{
		540000000, 405000000, 324000000, 270000000,
		231428571, 216000000, 202500000, 180000000,
		162000000, 154285714, 135000000, 129600000,
	},
};

static unsigned long spsdv2_get_src_clk_rate(struct spsdv2_host *host)
{
	u32 sel, row;

	if (host->clk) {
		unsigned long rate = clk_get_rate(host->clk);

		if (rate)
			return rate;
	}

	if (host->pllh) {
		sel = (readl(host->pllh + GEMINI_PLLH_DCG2_SEL_OFF) >> 8) & 0xf;
		row = (readl(host->pllh + GEMINI_PLLH_ROW_SEL_OFF) >> 4) & 0x1;
		if (sel < ARRAY_SIZE(gemini_pllh_subclk_hz[0]))
			return gemini_pllh_subclk_hz[row][sel];
		dev_warn_once(host->dev,
			      "unexpected PLLH DCG2 sel=%u row=%u, falling back to %u Hz\n",
			      sel, row, SPSDV2_FALLBACK_SRC_CLK);
	}

	return host->src_clk_rate ? host->src_clk_rate : SPSDV2_FALLBACK_SRC_CLK;
}

static bool spsdv2_qch_is_on(u32 val)
{
	val &= GEMINI_QCH_STATE_MASK;

	return val == GEMINI_QCH_STATE_ON_0 || val == GEMINI_QCH_STATE_ON_1;
}

/* Without power, clock and a released reset every access to the host hangs */
static int spsdv2_gemini_power_on(struct spsdv2_host *host)
{
	u32 val;
	int ret;

	if (host->qch) {
		writel(GEMINI_QCH_PWR_ON, host->qch + GEMINI_QCH_CARD1_OFF);
		ret = readl_poll_timeout_atomic(host->qch + GEMINI_QCH_CARD1_OFF, val,
						spsdv2_qch_is_on(val), 1, 1000);
		if (ret)
			dev_warn(host->dev,
				 "card1 Q-channel power-on did not settle (0x9c000f18=0x%08x)\n",
				 val);
	}

	if (host->moon0) {
		writel(GEMINI_CARD1_HWM_SET, host->moon0 + GEMINI_MOON0_CLKEN3_OFF);
		/* Deassert reset[3] bit 6 after brief settle */
		udelay(5);
		writel(GEMINI_CARD1_HWM_CLR, host->moon0 + GEMINI_MOON0_RESET3_OFF);
		udelay(5);
	}

	return 0;
}

static void spsdv2_gemini_power_off(struct spsdv2_host *host)
{
	u32 val;

	if (host->moon0)
		writel(GEMINI_CARD1_HWM_SET, host->moon0 + GEMINI_MOON0_RESET3_OFF);

	if (host->qch) {
		writel(GEMINI_QCH_QREQ_DEASSERT, host->qch + GEMINI_QCH_CARD1_OFF);
		readl_poll_timeout_atomic(host->qch + GEMINI_QCH_CARD1_OFF, val,
					  (val & GEMINI_QCH_STATE_MASK) == 0,
					  1, 1000);
	}

	if (host->moon0)
		writel(GEMINI_CARD1_HWM_CLR, host->moon0 + GEMINI_MOON0_CLKEN3_OFF);

	if (host->qch)
		writel(GEMINI_QCH_PWR_OFF_BIT5, host->qch + GEMINI_QCH_CARD1_OFF);
}

static void spsdv2_hw_reset(struct spsdv2_host *host)
{
	if (host->rstc) {
		reset_control_assert(host->rstc);
		udelay(10);
		reset_control_deassert(host->rstc);
	} else if (host->moon0) {
		writel(GEMINI_CARD1_HWM_SET, host->moon0 + GEMINI_MOON0_RESET3_OFF);
		udelay(10);
		writel(GEMINI_CARD1_HWM_CLR, host->moon0 + GEMINI_MOON0_RESET3_OFF);
	}
}

static void spsdv2_sw_reset(struct spsdv2_host *host)
{
	u32 val;

	writel(SPSDC_SD_RST_ALL, host->base + SPSDC_SD_RST_REG);
	writel(SPSDC_DMA_HW_STOP_RST_TRIG, host->base + SPSDC_DMA_HW_STOP_RST_REG);
	if (readl_poll_timeout_atomic(host->base + SPSDC_DMA_HW_STOP_RST_REG, val,
				      !(val & SPSDC_DMA_HW_STOP_RST_BUSY),
				      1, 10000))
		dev_warn(host->dev, "DMA sw reset timeout (0x%08x)\n", val);

	writel(0x0, host->base + SPSDC_DMA_CTRL_REG);
	writel(0x1, host->base + SPSDC_DMA_CTRL_REG);
	writel(0x0, host->base + SPSDC_DMA_CTRL_REG);
}

static void spsdv2_controller_init(struct spsdv2_host *host)
{
	u32 val;

	spsdv2_hw_reset(host);

	val = readl(host->base + SPSDC_CARD_MEDIATYPE_REG);
	val &= ~SPSDC_MEDIA_MASK;
	val |= FIELD_PREP(SPSDC_MEDIA_MASK, SPSDC_MEDIA_SD);
	writel(val, host->base + SPSDC_CARD_MEDIATYPE_REG);

	val = readl(host->base + SPSDC_SD_TIMING_CONFIG0_REG);
	val &= ~SPSDC_TIMING0_INIT_MASK;
	val |= SPSDC_TIMING0_INIT_VAL;
	writel(val, host->base + SPSDC_SD_TIMING_CONFIG0_REG);

	if (host->moon2)
		writel(GEMINI_MOON2_SD_PAD_VAL, host->moon2 + GEMINI_MOON2_SD_PAD_OFF);
}

static void spsdv2_select_mode(struct spsdv2_host *host, enum spsdv2_mode mode)
{
	u32 val;

	val = readl(host->base + SPSDC_SD_CONFIG_REG);
	/* Always set sdmmcmode so data is sampled on rising edge at <=25 MHz */
	val |= SPSDC_SDCFG_MMCMODE;

	if (mode == SPSDV2_MODE_SDIO) {
		val |= SPSDC_SDCFG_SDIOMODE;
		writel(val, host->base + SPSDC_SD_CONFIG_REG);

		val = readl(host->base + SPSDC_SDIO_CTRL_REG);
		val |= SPSDC_SDIO_INT_MULTI_TRIG;
		writel(val, host->base + SPSDC_SDIO_CTRL_REG);
	} else {
		val &= ~SPSDC_SDCFG_SDIOMODE;
		writel(val, host->base + SPSDC_SD_CONFIG_REG);
	}
}

static void spsdv2_set_sdcmp_irq_locked(struct spsdv2_host *host, bool enable, bool clear)
{
	u32 val = readl(host->base + SPSDC_SD_INT_REG);

	/* Never inadvertently strobe unrelated W1C clear bits */
	val &= ~(SPSDC_SDINT_SDCMPEN | SPSDC_SDINT_SDCMPCLR | SPSDC_SDINT_SDIOCLR);
	if (enable)
		val |= SPSDC_SDINT_SDCMPEN;
	if (clear)
		val |= SPSDC_SDINT_SDCMPCLR;
	writel(val, host->base + SPSDC_SD_INT_REG);
}

static void spsdv2_set_sdio_irq_locked(struct spsdv2_host *host, bool enable)
{
	u32 val = readl(host->base + SPSDC_SD_INT_REG);

	val &= ~(SPSDC_SDINT_SDIOEN | SPSDC_SDINT_SDIOCLR | SPSDC_SDINT_SDCMPCLR);
	if (enable)
		val |= SPSDC_SDINT_SDIOEN | SPSDC_SDINT_SDIOCLR;
	else
		val |= SPSDC_SDINT_SDIOCLR;
	writel(val, host->base + SPSDC_SD_INT_REG);
}

static void spsdv2_enable_sdio_irq(struct mmc_host *mmc, int enable)
{
	struct spsdv2_host *host = mmc_priv(mmc);
	unsigned long flags;

	spin_lock_irqsave(&host->lock, flags);
	spsdv2_set_sdio_irq_locked(host, !!enable);
	spin_unlock_irqrestore(&host->lock, flags);
}

static void spsdv2_ack_sdio_irq(struct mmc_host *mmc)
{
	spsdv2_enable_sdio_irq(mmc, 1);
}

static int spsdv2_wait_finish_poll(struct spsdv2_host *host)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(SPSDV2_CMD_TIMEOUT_MS);
	u32 state;

	while (time_before(jiffies, deadline)) {
		state = readl(host->base + SPSDC_SD_STATE_REG);
		if (state & (SPSDC_SDSTATE_FINISH | SPSDC_SDSTATE_ERROR))
			return 0;
		if (READ_ONCE(host->axi_hang_detected))
			return -ETIMEDOUT;
		cpu_relax();
	}

	return -ETIMEDOUT;
}

static int spsdv2_wait_rspbuf_full(struct spsdv2_host *host)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(SPSDV2_CMD_TIMEOUT_MS);

	while (time_before(jiffies, deadline)) {
		if (readl(host->base + SPSDC_SD_STATUS_REG) & SPSDC_SDSTATUS_RSP_BUF_FULL)
			return 0;
		if (readl(host->base + SPSDC_SD_STATE_REG) & SPSDC_SDSTATE_ERROR)
			return -EIO;
		cpu_relax();
	}

	return -ETIMEDOUT;
}

static void spsdv2_get_rsp(struct spsdv2_host *host, struct mmc_command *cmd)
{
	u32 val0_3, val4_5;

	if (!(cmd->flags & MMC_RSP_PRESENT))
		return;

	if (cmd->flags & MMC_RSP_136) {
		if (spsdv2_wait_rspbuf_full(host))
			return;
		val0_3 = readl(host->base + SPSDC_SD_RSPBUF0_3_REG);
		val4_5 = readl(host->base + SPSDC_SD_RSPBUF4_5_REG) & 0xffff;
		cmd->resp[0] = (val0_3 << 8) | (val4_5 >> 8);
		cmd->resp[1] = val4_5 << 24;

		if (spsdv2_wait_rspbuf_full(host))
			return;
		val0_3 = readl(host->base + SPSDC_SD_RSPBUF0_3_REG);
		val4_5 = readl(host->base + SPSDC_SD_RSPBUF4_5_REG) & 0xffff;
		cmd->resp[1] |= val0_3 >> 8;
		cmd->resp[2] = (val0_3 << 24) | (val4_5 << 8);

		if (spsdv2_wait_rspbuf_full(host))
			return;
		val0_3 = readl(host->base + SPSDC_SD_RSPBUF0_3_REG);
		val4_5 = readl(host->base + SPSDC_SD_RSPBUF4_5_REG) & 0xffff;
		cmd->resp[2] |= val0_3 >> 24;
		cmd->resp[3] = (val0_3 << 8) | (val4_5 >> 8);
	} else {
		if (spsdv2_wait_rspbuf_full(host))
			return;
		val0_3 = readl(host->base + SPSDC_SD_RSPBUF0_3_REG);
		val4_5 = readl(host->base + SPSDC_SD_RSPBUF4_5_REG) & 0xffff;
		cmd->resp[0] = (val0_3 << 8) | (val4_5 >> 8);
		cmd->resp[1] = val4_5 << 24;
	}
}

static void spsdv2_prepare_cmd(struct spsdv2_host *host, struct mmc_command *cmd)
{
	unsigned long flags;
	u32 val;
	bool use_irq;

	writeb((u8)(cmd->opcode | 0x40), host->base + SPSDC_SD_CMDBUF0_REG);
	writeb((u8)((cmd->arg >> 24) & 0xff), host->base + SPSDC_SD_CMDBUF1_REG);
	writeb((u8)((cmd->arg >> 16) & 0xff), host->base + SPSDC_SD_CMDBUF2_REG);
	writeb((u8)((cmd->arg >> 8) & 0xff), host->base + SPSDC_SD_CMDBUF3_REG);
	writeb((u8)(cmd->arg & 0xff), host->base + SPSDC_SD_CMDBUF4_REG);

	use_irq = host->use_int && !(cmd->flags & MMC_RSP_136);
	spin_lock_irqsave(&host->lock, flags);
	spsdv2_set_sdcmp_irq_locked(host, use_irq, true);
	spin_unlock_irqrestore(&host->lock, flags);

	val = readl(host->base + SPSDC_SD_CONFIG0_REG);
	val &= ~(SPSDC_SDCFG0_TRANS_MODE | SPSDC_SDCFG0_AUTORSP |
		 SPSDC_SDCFG0_RSPCHK_EN);
	val |= FIELD_PREP(SPSDC_SDCFG0_TRANS_MODE, SPSDC_TRANS_CMD);
	val |= SPSDC_SDCFG0_CMDDUMMY;

	if (cmd->flags & MMC_RSP_PRESENT) {
		val |= SPSDC_SDCFG0_AUTORSP;
		if ((cmd->flags & MMC_RSP_CRC) && !(cmd->flags & MMC_RSP_136))
			val |= SPSDC_SDCFG0_RSPCHK_EN;
	}
	writel(val, host->base + SPSDC_SD_CONFIG0_REG);

	if (cmd->flags & MMC_RSP_PRESENT) {
		val = readl(host->base + SPSDC_SD_CONFIG_REG);
		if (cmd->flags & MMC_RSP_136)
			val |= SPSDC_SDCFG_RSPTYPE_136;
		else
			val &= ~SPSDC_SDCFG_RSPTYPE_136;
		writel(val, host->base + SPSDC_SD_CONFIG_REG);
	}
}

static void spsdv2_trigger(struct spsdv2_host *host)
{
	u32 val = readl(host->base + SPSDC_SD_CTRL_REG);

	val |= SPSDC_SDCTRL_TRIGGER;
	writel(val, host->base + SPSDC_SD_CTRL_REG);
}

static void spsdv2_send_stop_cmd(struct spsdv2_host *host,
				 struct mmc_command *stop)
{
	unsigned long flags;

	spsdv2_prepare_cmd(host, stop);
	spin_lock_irqsave(&host->lock, flags);
	spsdv2_set_sdcmp_irq_locked(host, false, true);
	spin_unlock_irqrestore(&host->lock, flags);

	spsdv2_trigger(host);
	if (spsdv2_wait_finish_poll(host)) {
		u32 status = readl(host->base + SPSDC_SD_STATUS_REG);

		if (status & SPSDC_SDSTATUS_RSP_CRC7_ERR)
			stop->error = -EILSEQ;
		else
			stop->error = -ETIMEDOUT;
		spsdv2_sw_reset(host);
		return;
	}

	spsdv2_get_rsp(host, stop);
	if (readl(host->base + SPSDC_SD_STATE_REG) & SPSDC_SDSTATE_ERROR)
		spsdv2_sw_reset(host);
}

static int spsdv2_check_error(struct spsdv2_host *host, struct mmc_request *mrq)
{
	struct mmc_command *cmd = mrq->cmd;
	struct mmc_data *data = mrq->data;
	u32 state, status;
	int ret = 0;

	if (cmd->error)
		return cmd->error;
	if (data && data->error) {
		cmd->error = data->error;
		data->bytes_xfered = 0;
		return data->error;
	}

	state = readl(host->base + SPSDC_SD_STATE_REG);
	if (unlikely(state & SPSDC_SDSTATE_ERROR)) {
		u32 timing0 = readl(host->base + SPSDC_SD_TIMING_CONFIG0_REG);
		u32 timing1 = readl(host->base + SPSDC_SD_TIMING_CONFIG1_REG);
		u32 wr_dly = FIELD_GET(SPSDC_TIMING0_WR_DLY, timing0);
		u32 rd_dly = FIELD_GET(SPSDC_TIMING1_RD_DLY, timing1);

		status = readl(host->base + SPSDC_SD_STATUS_REG);
		dev_dbg(host->dev,
			"cmd%u err: state=0x%08x status=0x%08x t0=0x%08x t1=0x%08x\n",
			cmd->opcode, state, status, timing0, timing1);

		if (status & SPSDC_SDSTATUS_RSP_TIMEOUT) {
			ret = -ETIMEDOUT;
			wr_dly = (wr_dly + 1) & 0x7;
		} else if (status & SPSDC_SDSTATUS_RSP_CRC7_ERR) {
			ret = -EILSEQ;
			rd_dly = (rd_dly + 1) & 0x7;
		} else if (data) {
			if (status & (SPSDC_SDSTATUS_STB_TIMEOUT |
				      SPSDC_SDSTATUS_CRC_CHK_TIMEOUT)) {
				ret = -ETIMEDOUT;
				if (status & SPSDC_SDSTATUS_CRC_CHK_TIMEOUT)
					wr_dly = (wr_dly + 1) & 0x7;
				else
					rd_dly = (rd_dly + 1) & 0x7;
			} else if (status & SPSDC_SDSTATUS_CRC_TOKEN_ERR) {
				ret = -EILSEQ;
				wr_dly = (wr_dly + 1) & 0x7;
			} else if (status & SPSDC_SDSTATUS_RDATA_CRC16_ERR) {
				ret = -EILSEQ;
				rd_dly = (rd_dly + 1) & 0x7;
			} else {
				ret = -EIO;
			}
			data->error = ret;
			data->bytes_xfered = 0;
		} else {
			ret = -EIO;
		}

		cmd->error = ret;

		if (host->tuning.enable_tuning) {
			if (!host->tuning.need_tuning) {
				cmd->retries = SPSDV2_MAX_TUNING_RETRIES;
				host->tuning.need_tuning = true;
			}

			spsdv2_sw_reset(host);

			/*
			 * Apply stepped delays. Note: sibling 5.10 spsdv2.c had a
			 * bug overwriting timing1 with timing0; here we preserve
			 * timing1 cleanly.
			 */
			timing0 &= ~SPSDC_TIMING0_WR_DLY;
			timing0 |= FIELD_PREP(SPSDC_TIMING0_WR_DLY, wr_dly);
			writel(timing0, host->base + SPSDC_SD_TIMING_CONFIG0_REG);

			timing1 &= ~SPSDC_TIMING1_RD_DLY;
			timing1 |= FIELD_PREP(SPSDC_TIMING1_RD_DLY, rd_dly);
			writel(timing1, host->base + SPSDC_SD_TIMING_CONFIG1_REG);

			dev_dbg(host->dev, "tuning step: wr_dly=%u rd_dly=%u\n",
				wr_dly, rd_dly);
		} else {
			spsdv2_sw_reset(host);
		}

		if (cmd->retries == 0)
			host->tuning.need_tuning = false;
	} else {
		if (data) {
			data->error = 0;
			data->bytes_xfered = data->blocks * data->blksz;
		}
		host->tuning.need_tuning = false;
	}

	if (mrq->stop)
		spsdv2_send_stop_cmd(host, mrq->stop);

	return ret;
}

static void spsdv2_axi_timeout_cb(struct timer_list *t)
{
	struct spsdv2_host *host = timer_container_of(host, t, axi_timer);
	unsigned long flags;
	u32 axi_val, state;

	spin_lock_irqsave(&host->lock, flags);
	if (!host->mrq) {
		spin_unlock_irqrestore(&host->lock, flags);
		return;
	}

	axi_val = readl(host->axi_mon);
	state = readl(host->base + SPSDC_SD_STATE_REG);

	if ((axi_val & GEMINI_AXI_HANG_MASK) == GEMINI_AXI_HANG_MASK &&
	    (state & SPSDC_SDSTATE_HANG_MASK) == SPSDC_SDSTATE_HANG_VAL) {
		host->axi_hang_detected = true;
		complete(&host->xfer_done);
	} else {
		host->axi_poll_jiffies = max(host->axi_poll_jiffies >> 1, 1UL);
		mod_timer(&host->axi_timer, jiffies + host->axi_poll_jiffies);
	}
	spin_unlock_irqrestore(&host->lock, flags);
}

static void spsdv2_gemini_axi_recover(struct spsdv2_host *host)
{
	u32 val;
	int i;

	for (i = 0; i < SPSDV2_REG_WORDS; i++)
		host->saved_regs[i] = readl(host->base + i * sizeof(u32));

	if (host->qch) {
		writel(GEMINI_QCH_QREQ_DEASSERT, host->qch + GEMINI_QCH_CARD1_OFF);
		if (readl_poll_timeout_atomic(host->qch + GEMINI_QCH_CARD1_OFF, val,
					      !(val & GEMINI_QCH_QACCEPT_BIT),
					      1, 50000))
			dev_err(host->dev, "GEMINI AXI hang recovery: QACCEPT poll timeout (0x%08x)\n",
				val);
	}

	spsdv2_hw_reset(host);

	if (host->qch)
		writel(GEMINI_QCH_QREQ_ASSERT, host->qch + GEMINI_QCH_CARD1_OFF);

	/* Do not re-trigger command/reset registers during restore */
	host->saved_regs[SPSDC_SD_RST_REG / sizeof(u32)] = 0;
	host->saved_regs[SPSDC_SD_CTRL_REG / sizeof(u32)] &= ~SPSDC_SDCTRL_TRIGGER;
	host->saved_regs[SPSDC_DMA_CTRL_REG / sizeof(u32)] = 0;

	for (i = 0; i < SPSDV2_REG_WORDS; i++)
		writel(host->saved_regs[i], host->base + i * sizeof(u32));

	host->axi_hang_count++;
	dev_warn(host->dev, "GEMINI 0x650 AXI hang recovered (count=%u)\n",
		 host->axi_hang_count);
}

static int spsdv2_prepare_data(struct spsdv2_host *host, struct mmc_data *data)
{
	struct scatterlist *sg;
	unsigned long flags;
	u32 val, total_bytes;
	int sg_cnt, i;

	writel(data->blocks - 1, host->base + SPSDC_SD_PAGE_NUM_REG);
	writel(data->blksz - 1, host->base + SPSDC_SD_BLOCKSIZE_REG);

	val = readl(host->base + SPSDC_SD_CONFIG0_REG);
	val &= ~SPSDC_SDCFG0_TRANS_MODE;
	if (data->flags & MMC_DATA_READ) {
		val &= ~(SPSDC_SDCFG0_AUTORSP | SPSDC_SDCFG0_CMDDUMMY);
		val |= FIELD_PREP(SPSDC_SDCFG0_TRANS_MODE, SPSDC_TRANS_READ);
		writel(SPSDC_DMA_SRCDST_READ, host->base + SPSDC_DMA_SRCDST_REG);
	} else {
		val |= FIELD_PREP(SPSDC_SDCFG0_TRANS_MODE, SPSDC_TRANS_WRITE);
		writel(SPSDC_DMA_SRCDST_WRITE, host->base + SPSDC_DMA_SRCDST_REG);
	}

	if (host->dmapio_mode == SPSDV2_PIO_MODE) {
		val |= SPSDC_SDCFG0_PIOMODE | SPSDC_SDCFG0_LEN_MODE;
		writel(val, host->base + SPSDC_SD_CONFIG0_REG);
		return 0;
	}

	sg_cnt = dma_map_sg(host->dev, data->sg, data->sg_len, mmc_get_dma_dir(data));
	if (sg_cnt <= 0 || sg_cnt > SPSDC_MAX_DMA_SEGS) {
		if (sg_cnt > 0)
			dma_unmap_sg(host->dev, data->sg, data->sg_len,
				     mmc_get_dma_dir(data));
		data->error = -EINVAL;
		return -EINVAL;
	}

	for_each_sg(data->sg, sg, sg_cnt, i) {
		dma_addr_t addr = sg_dma_address(sg);
		u32 len = sg_dma_len(sg);
		u32 blocks;

		if (len < data->blksz || (len % data->blksz)) {
			dma_unmap_sg(host->dev, data->sg, data->sg_len,
				     mmc_get_dma_dir(data));
			data->error = -EINVAL;
			return -EINVAL;
		}
		blocks = len / data->blksz - 1;

		if (i == 0) {
			writel(lower_32_bits(addr) & 0xffff,
			       host->base + SPSDC_DMA_BASE_ADDR15_0_REG);
			writel(lower_32_bits(addr) >> 16,
			       host->base + SPSDC_DMA_BASE_ADDR31_16_REG);
			writel(blocks, host->base + SPSDC_SDRAM_SECTOR_0_SIZE_REG);
		} else {
			writel(lower_32_bits(addr),
			       host->base + SPSDC_SDRAM_SECTOR_ADDR_REG(i));
			writel(blocks,
			       host->base + SPSDC_SDRAM_SECTOR_SIZE_REG(i));
		}
	}

	val &= ~SPSDC_SDCFG0_PIOMODE;
	val |= SPSDC_SDCFG0_LEN_MODE;
	writel(val, host->base + SPSDC_SD_CONFIG0_REG);
	writel(data->blksz - 1, host->base + SPSDC_DMA_SIZE_REG);

	total_bytes = data->blocks * data->blksz;
	if (!host->use_int && total_bytes > host->dma_int_threshold) {
		host->dma_use_int = true;
		spin_lock_irqsave(&host->lock, flags);
		spsdv2_set_sdcmp_irq_locked(host, true, false);
		spin_unlock_irqrestore(&host->lock, flags);
	} else {
		host->dma_use_int = false;
	}

	if (host->is_gemini_650 && host->axi_mon && (data->flags & MMC_DATA_READ)) {
		host->axi_hang_detected = false;
		host->axi_poll_jiffies = usecs_to_jiffies(total_bytes);
		host->axi_poll_jiffies <<= host->timeout_factor;
		host->axi_poll_jiffies = max(host->axi_poll_jiffies, 1UL);
		mod_timer(&host->axi_timer, jiffies + host->axi_poll_jiffies);
	}

	return 0;
}

static void spsdv2_xfer_data_pio(struct spsdv2_host *host, struct mmc_data *data)
{
	struct sg_mapping_iter miter;
	unsigned int flags = (data->flags & MMC_DATA_WRITE) ?
			     SG_MITER_FROM_SG : SG_MITER_TO_SG;
	size_t data_left = data->blocks * data->blksz;
	unsigned long deadline;

	sg_miter_start(&miter, data->sg, data->sg_len, flags);

	while (data_left > 0 && sg_miter_next(&miter)) {
		u8 *buf = miter.addr;
		size_t chunk = min(miter.length, data_left);
		size_t pos = 0;

		deadline = jiffies + msecs_to_jiffies(SPSDV2_CMD_TIMEOUT_MS);

		while (pos < chunk) {
			u32 status, state;

			if (time_after(jiffies, deadline)) {
				data->error = -ETIMEDOUT;
				goto out;
			}

			status = readl(host->base + SPSDC_SD_STATUS_REG);
			if (data->flags & MMC_DATA_WRITE) {
				if (status & SPSDC_SDSTATUS_TX_EMPTY) {
					u16 word = buf[pos];

					if (pos + 1 < chunk)
						word |= ((u16)buf[pos + 1]) << 8;
					writel(word, host->base + SPSDC_SD_PIODATATX_REG);
					pos += min_t(size_t, 2, chunk - pos);
					continue;
				}
			} else {
				if (status & SPSDC_SDSTATUS_RX_FULL) {
					u16 word = readl(host->base + SPSDC_SD_PIODATARX_REG);

					buf[pos] = word & 0xff;
					if (pos + 1 < chunk)
						buf[pos + 1] = word >> 8;
					pos += min_t(size_t, 2, chunk - pos);
					continue;
				}
			}

			state = readl(host->base + SPSDC_SD_STATE_REG);
			if (state & SPSDC_SDSTATE_ERROR)
				goto out;
			cpu_relax();
		}

		miter.consumed = pos;
		data_left -= pos;
	}

out:
	sg_miter_stop(&miter);
}

static irqreturn_t spsdv2_irq(int irq, void *dev_id)
{
	struct spsdv2_host *host = dev_id;
	unsigned long flags;
	bool sdio_irq = false;
	bool handled = false;
	u32 val;

	spin_lock_irqsave(&host->lock, flags);
	val = readl(host->base + SPSDC_SD_INT_REG);

	if ((val & (SPSDC_SDINT_SDCMP | SPSDC_SDINT_SDCMPEN)) ==
	    (SPSDC_SDINT_SDCMP | SPSDC_SDINT_SDCMPEN)) {
		spsdv2_set_sdcmp_irq_locked(host, false, true);
		complete(&host->xfer_done);
		handled = true;
	}

	if ((val & (SPSDC_SDINT_SDIO | SPSDC_SDINT_SDIOEN)) ==
	    (SPSDC_SDINT_SDIO | SPSDC_SDINT_SDIOEN)) {
		spsdv2_set_sdio_irq_locked(host, false);
		sdio_irq = true;
		handled = true;
	}
	spin_unlock_irqrestore(&host->lock, flags);

	if (sdio_irq)
		sdio_signal_irq(host->mmc);

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static void spsdv2_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	struct spsdv2_host *host = mmc_priv(mmc);
	struct mmc_command *cmd = mrq->cmd;
	struct mmc_data *data = mrq->data;
	unsigned long flags;
	bool dma_mapped = false;
	bool wait_irq;
	int ret;

	spin_lock_irqsave(&host->lock, flags);
	host->mrq = mrq;
	host->axi_hang_detected = false;
	reinit_completion(&host->xfer_done);
	spin_unlock_irqrestore(&host->lock, flags);

	spsdv2_prepare_cmd(host, cmd);

	if (cmd->flags & MMC_RSP_136) {
		spsdv2_trigger(host);
		spsdv2_get_rsp(host, cmd);
		if (spsdv2_wait_finish_poll(host)) {
			cmd->error = -ETIMEDOUT;
			spsdv2_sw_reset(host);
		} else {
			spsdv2_check_error(host, mrq);
		}
		goto done;
	}

	if (data) {
		ret = spsdv2_prepare_data(host, data);
		if (ret) {
			cmd->error = ret;
			goto done;
		}
		dma_mapped = (host->dmapio_mode == SPSDV2_DMA_MODE);
	} else {
		host->dma_use_int = false;
	}

	if (data && host->dmapio_mode == SPSDV2_PIO_MODE) {
		spin_lock_irqsave(&host->lock, flags);
		spsdv2_set_sdcmp_irq_locked(host, false, true);
		spin_unlock_irqrestore(&host->lock, flags);

		spsdv2_trigger(host);
		spsdv2_xfer_data_pio(host, data);
		if (spsdv2_wait_finish_poll(host)) {
			cmd->error = -ETIMEDOUT;
			data->error = -ETIMEDOUT;
			spsdv2_sw_reset(host);
		}
	} else {
		wait_irq = host->use_int || host->dma_use_int;
		spsdv2_trigger(host);

		if (wait_irq) {
			if (!wait_for_completion_timeout(&host->xfer_done,
							 msecs_to_jiffies(SPSDV2_CMD_TIMEOUT_MS))) {
				spin_lock_irqsave(&host->lock, flags);
				spsdv2_set_sdcmp_irq_locked(host, false, true);
				spin_unlock_irqrestore(&host->lock, flags);
				cmd->error = -ETIMEDOUT;
				if (data)
					data->error = -ETIMEDOUT;
				spsdv2_sw_reset(host);
			}
		} else {
			if (spsdv2_wait_finish_poll(host)) {
				cmd->error = -ETIMEDOUT;
				if (data)
					data->error = -ETIMEDOUT;
				if (!host->axi_hang_detected)
					spsdv2_sw_reset(host);
			}
		}
	}

	if (host->is_gemini_650 && host->axi_mon && dma_mapped &&
	    (data->flags & MMC_DATA_READ))
		timer_delete_sync(&host->axi_timer);

	if (dma_mapped) {
		dma_unmap_sg(host->dev, data->sg, data->sg_len,
			     mmc_get_dma_dir(data));
		host->dma_use_int = false;
	}

	if (host->axi_hang_detected) {
		spsdv2_gemini_axi_recover(host);
		cmd->retries = 1;
		cmd->error = -ETIMEDOUT;
		if (data) {
			data->error = -ETIMEDOUT;
			data->bytes_xfered = 0;
		}
	} else {
		if (!cmd->error)
			spsdv2_get_rsp(host, cmd);
		spsdv2_check_error(host, mrq);
	}

done:
	spin_lock_irqsave(&host->lock, flags);
	host->mrq = NULL;
	spin_unlock_irqrestore(&host->lock, flags);

	mmc_request_done(mmc, mrq);
}

static void spsdv2_set_bus_clk(struct spsdv2_host *host, unsigned int clk)
{
	unsigned long src_clk = spsdv2_get_src_clk_rate(host);
	u32 clkdiv, val;

	if (!clk)
		return;

	clk = clamp(clk, host->mmc->f_min, host->mmc->f_max);

	clkdiv = DIV_ROUND_UP(src_clk, clk);
	if (clkdiv > 0)
		clkdiv -= 1;
	if (clkdiv > 0xfff) {
		dev_warn(host->dev, "requested clock %u Hz too low (src %lu Hz), clamping clkdiv\n",
			 clk, src_clk);
		clkdiv = 0xfff;
	}

	val = readl(host->base + SPSDC_SD_CONFIG_REG);
	val &= ~SPSDC_SDCFG_CLKDIV;
	val |= FIELD_PREP(SPSDC_SDCFG_CLKDIV, clkdiv);
	writel(val, host->base + SPSDC_SD_CONFIG_REG);

	host->mmc->actual_clock = src_clk / (clkdiv + 1);
	host->use_int = (clk <= 25000000);

	dev_dbg(host->dev, "bus clock req=%u Hz actual=%u Hz (src=%lu Hz, div=%u, use_int=%d)\n",
		clk, host->mmc->actual_clock, src_clk, clkdiv, host->use_int);
}

static void spsdv2_set_bus_timing(struct spsdv2_host *host, unsigned char timing)
{
	u32 val = readl(host->base + SPSDC_SD_TIMING_CONFIG0_REG);
	u32 clkdiv = FIELD_GET(SPSDC_SDCFG_CLKDIV,
			       readl(host->base + SPSDC_SD_CONFIG_REG));
	u32 delay = min_t(u32, (clkdiv + 1) >> 1, 7);

	switch (timing) {
	case MMC_TIMING_LEGACY:
		val &= ~SPSDC_TIMING0_HS_EN;
		break;
	case MMC_TIMING_SD_HS:
	case MMC_TIMING_MMC_HS:
		val |= SPSDC_TIMING0_HS_EN;
		val &= ~SPSDC_TIMING0_WR_DLY;
		val |= FIELD_PREP(SPSDC_TIMING0_WR_DLY, delay);
		break;
	default:
		break;
	}

	writel(val, host->base + SPSDC_SD_TIMING_CONFIG0_REG);
}

static void spsdv2_set_bus_width(struct spsdv2_host *host, unsigned char width)
{
	u32 val = readl(host->base + SPSDC_SD_CONFIG_REG);

	val &= ~(SPSDC_SDCFG_4BIT | SPSDC_SDCFG_8BIT);
	switch (width) {
	case MMC_BUS_WIDTH_8:
		val |= SPSDC_SDCFG_8BIT;
		break;
	case MMC_BUS_WIDTH_4:
		val |= SPSDC_SDCFG_4BIT;
		break;
	default:
		break;
	}

	writel(val, host->base + SPSDC_SD_CONFIG_REG);
}

static void spsdv2_set_ios(struct mmc_host *mmc, struct mmc_ios *ios)
{
	struct spsdv2_host *host = mmc_priv(mmc);

	if (host->power_mode != ios->power_mode) {
		switch (ios->power_mode) {
		case MMC_POWER_ON:
			spsdv2_controller_init(host);
			break;
		case MMC_POWER_UP:
		case MMC_POWER_OFF:
		default:
			break;
		}
		host->power_mode = ios->power_mode;
	}

	if (ios->power_mode == MMC_POWER_OFF)
		return;

	spsdv2_set_bus_clk(host, ios->clock);
	spsdv2_set_bus_timing(host, ios->timing);
	spsdv2_set_bus_width(host, ios->bus_width);
	spsdv2_select_mode(host, host->mode);
}

static int spsdv2_get_cd(struct mmc_host *mmc)
{
	int ret;

	if (mmc->caps & MMC_CAP_NONREMOVABLE)
		return 1;

	if (mmc_host_can_gpio_cd(mmc)) {
		ret = mmc_gpio_get_cd(mmc);
		return ret < 0 ? 0 : ret;
	}

	return 1;
}

static const struct mmc_host_ops spsdv2_ops = {
	.request = spsdv2_request,
	.set_ios = spsdv2_set_ios,
	.get_cd = spsdv2_get_cd,
	.enable_sdio_irq = spsdv2_enable_sdio_irq,
	.ack_sdio_irq = spsdv2_ack_sdio_irq,
};

static void __iomem *spsdv2_ioremap_shared_byname(struct platform_device *pdev,
						  const char *name)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return NULL;

	/*
	 * Non-exclusive ioremap so shared SoC blocks (MOON0/MOON2/PLLH/Q-ch)
	 * never collide with other peripheral drivers claiming the same range.
	 */
	return devm_ioremap(&pdev->dev, res->start, resource_size(res));
}

static int spsdv2_probe(struct platform_device *pdev)
{
	const struct spsdv2_of_data *of_data;
	struct device *dev = &pdev->dev;
	struct spsdv2_host *host;
	struct mmc_host *mmc;
	u32 chip_id = 0;
	int ret;

	of_data = device_get_match_data(dev);
	if (!of_data)
		return -EINVAL;

	mmc = devm_mmc_alloc_host(dev, sizeof(*host));
	if (!mmc)
		return -ENOMEM;

	host = mmc_priv(mmc);
	host->dev = dev;
	host->mmc = mmc;
	host->mode = of_data->default_mode;
	host->is_gemini = of_data->is_gemini;
	host->dmapio_mode = SPSDV2_DMA_MODE;
	host->dma_int_threshold = SPSDV2_DEFAULT_DMA_INT_THRESH;
	host->timeout_factor = 1;
	host->tuning.enable_tuning = true;

	spin_lock_init(&host->lock);
	init_completion(&host->xfer_done);
	timer_setup(&host->axi_timer, spsdv2_axi_timeout_cb, 0);

	host->base = devm_platform_ioremap_resource_byname(pdev, "spsdc");
	if (IS_ERR(host->base)) {
		host->base = devm_platform_ioremap_resource(pdev, 0);
		if (IS_ERR(host->base))
			return PTR_ERR(host->base);
	}

	if (host->is_gemini) {
		host->moon0 = spsdv2_ioremap_shared_byname(pdev, "moon0");
		host->moon2 = spsdv2_ioremap_shared_byname(pdev, "moon2");
		host->pllh = spsdv2_ioremap_shared_byname(pdev, "pllh");
		host->qch = spsdv2_ioremap_shared_byname(pdev, "qch");
		host->axi_mon = spsdv2_ioremap_shared_byname(pdev, "axi-mon");
	}

	host->clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(host->clk))
		return dev_err_probe(dev, PTR_ERR(host->clk), "failed to get clock\n");

	host->rstc = devm_reset_control_get_optional_exclusive(dev, NULL);
	if (IS_ERR(host->rstc))
		return dev_err_probe(dev, PTR_ERR(host->rstc), "failed to get reset\n");

	/*
	 * Enable card1 Q-channel, clock gate, and deassert reset BEFORE
	 * reading/writing any 0x9c003e80 register (prevents AXI bus hang).
	 */
	if (host->is_gemini) {
		spsdv2_gemini_power_on(host);
		if (host->moon0)
			chip_id = readl(host->moon0 + GEMINI_MOON0_STAMP_OFF);
		if ((chip_id & 0xffff) == GEMINI_CHIP_ID_8368U || !host->moon0)
			host->is_gemini_650 = true;
	}

	host->src_clk_rate = spsdv2_get_src_clk_rate(host);

	host->irq = platform_get_irq(pdev, 0);
	if (host->irq < 0) {
		ret = host->irq;
		goto err_power_off;
	}

	/* Ensure interrupts are masked and cleared before requesting IRQ */
	spsdv2_controller_init(host);
	writel(SPSDC_SDINT_SDCMPCLR | SPSDC_SDINT_SDIOCLR,
	       host->base + SPSDC_SD_INT_REG);

	ret = devm_request_irq(dev, host->irq, spsdv2_irq, 0,
			       dev_name(dev), host);
	if (ret) {
		dev_err_probe(dev, ret, "failed to request IRQ %d\n", host->irq);
		goto err_power_off;
	}

	mmc->ops = &spsdv2_ops;
	mmc->f_min = SPSDV2_MIN_CLK;
	mmc->f_max = SPSDV2_MAX_CLK;
	mmc->ocr_avail = MMC_VDD_32_33 | MMC_VDD_33_34;
	mmc->max_segs = SPSDC_MAX_DMA_SEGS;
	mmc->max_blk_size = 512;
	mmc->max_blk_count = 65536;

	if (host->is_gemini_650) {
		mmc->max_seg_size = SZ_64K;
		mmc->max_req_size = SZ_64K;
	} else {
		mmc->max_seg_size = 32 * SZ_1M;
		mmc->max_req_size = 32 * SZ_1M;
	}

	ret = mmc_of_parse(mmc);
	if (ret)
		goto err_power_off;

	if (mmc->caps & MMC_CAP_SDIO_IRQ)
		mmc->caps2 |= MMC_CAP2_SDIO_IRQ_NOTHREAD;

	if ((mmc->caps2 & (MMC_CAP2_NO_SD | MMC_CAP2_NO_MMC)) ==
	    (MMC_CAP2_NO_SD | MMC_CAP2_NO_MMC))
		host->mode = SPSDV2_MODE_SDIO;

	platform_set_drvdata(pdev, host);

	ret = mmc_add_host(mmc);
	if (ret)
		goto err_power_off;

	return 0;

err_power_off:
	timer_shutdown_sync(&host->axi_timer);
	if (host->is_gemini)
		spsdv2_gemini_power_off(host);
	return ret;
}

static void spsdv2_remove(struct platform_device *pdev)
{
	struct spsdv2_host *host = platform_get_drvdata(pdev);

	mmc_remove_host(host->mmc);
	timer_shutdown_sync(&host->axi_timer);

	if (host->is_gemini)
		spsdv2_gemini_power_off(host);
}

static const struct spsdv2_of_data gemini_sdio_data = {
	.default_mode = SPSDV2_MODE_SDIO,
	.is_gemini = true,
};

static const struct of_device_id spsdv2_of_match[] = {
	{ .compatible = "sunplus,gemini-sdio", .data = &gemini_sdio_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, spsdv2_of_match);

static struct platform_driver spsdv2_driver = {
	.probe = spsdv2_probe,
	.remove = spsdv2_remove,
	.driver = {
		.name = SPSDV2_DRV_NAME,
		.of_match_table = spsdv2_of_match,
	},
};
module_platform_driver(spsdv2_driver);

MODULE_DESCRIPTION("Sunplus GEMINI 8368-U SDIO host driver");
MODULE_LICENSE("GPL");
