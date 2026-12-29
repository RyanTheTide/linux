// SPDX-License-Identifier: GPL-2.0
/*
 * Sunplus GEMINI (8368-U) USB 2.0 PHY driver
 *
 * Two USB 2.0 PHY ports, similar to the SP7021 one, except that:
 *  - the PLL controls are part of each PHY block instead of MOON4,
 *  - a Q-channel controller gates bus access to each port and has to be woken
 *    up before any PHY, EHCI or OHCI register is accessed,
 *  - the role of port 0 (host or device) is selected in MOON3.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/types.h>

#define GEMINI_USB_NUM_PORTS		2

/* Hi-16 write-mask helpers (MOON0 / MOON3 / Q-channel) */
#define HWM_SET(bits)			(((bits) << 16) | (bits))
#define HWM_CLR(bits)			((bits) << 16)

/* MOON0: clock enables and resets */
#define MOON0_CLKEN0			0x04
#define CLKEN0_OTP			BIT(5)

#define MOON0_CLKEN2			0x0c
#define MOON0_RESET2			0x5c
#define USB_BIT_USBC(port)		BIT(6 + (port))	/* bit 6 = USBC0, bit 7 = USBC1 */
#define USB_BIT_UPHY(port)		BIT(8 + (port))	/* bit 8 = UPHY0, bit 9 = UPHY1 */

/* MOON3: USB0 host/device role select */
#define MOON3_USBC_CTL			0x0c
#define USBC0_HOST_MODE_BITS		GENMASK(2, 0)

/* Q-channel bus-idle controller */
#define QCH_USB_REG			0x14
#define QCH_SHIFT(port)			((port) * 8)	/* port 0: [7:0], port 1: [15:8] */
#define QCH_STATUS_MASK			0x0d		/* QACCEPTn(3) | QDENY(2) | QACTIVE(0) */
#define QCH_STATE_RUN_IDLE		0x08		/* QACCEPTn=1, QDENY=0, QACTIVE=0 */
#define QCH_STATE_RUN_ACTIVE		0x09		/* QACCEPTn=1, QDENY=0, QACTIVE=1 */
#define QCH_STATE_DENY			0x05		/* QACCEPTn=0, QDENY=1, QACTIVE=1 */
#define QCH_CTRL_WAKE			0x38		/* bits [5:3]: clk/en + QREQn=1 */
#define QCH_CTRL_QREQN			0x08		/* bit 3: QREQn */
#define QCH_CTRL_CLKEN			0x20		/* bit 5: Q-ch clk/override */

/* Per-port UPHY registers */
#define UPHY_CFG3			0x0c		/* internal signal reg */
#define UPHY_CFG3_DEFAULT		0x17
#define UPHY_CFG7			0x1c		/* disconnect voltage [4:0] */
#define UPHY_CFG7_DISC_MASK		GENMASK(4, 0)
#define UPHY_CFG7_DISC_DEFAULT		0x0c
#define UPHY_CFG16			0x40		/* BC control */
#define UPHY_CFG16_BC_EN		BIT(0)
#define UPHY_CFG16_SDP_OR		0x18
#define UPHY_CFG17			0x44		/* BC trim */
#define UPHY_CFG17_DEFAULT		0x92
#define UPHY_CFG19			0x4c		/* UPHY intr / HW workaround */
#define UPHY_CFG19_WORKAROUND		GENMASK(3, 0)
#define UPHY_CFG25			0x64		/* RX squelch [2:0] */
#define UPHY_CFG25_SQ_MASK		GENMASK(2, 0)
#define UPHY_GCTRL0			0x70		/* packed CTL1|CTL0 */
#define UPHY0_GCTRL0_DEFAULT		0x87474002U
#define UPHY1_GCTRL0_DEFAULT		0x87474004U
#define UPHY_GCTRL2			0x78		/* PLL power control */
#define UPHY_GCTRL2_PLL_OFF		0x88		/* PLL_PWR_OFF_SEL | PLL_PWR_OFF */
#define UPHY_GCTRL2_PLL_ON		0x80		/* PLL_PWR_OFF_SEL */
#define UPHY_GCTRL2_PLL_AUTO		0x00		/* release manual override */

/* OTP: USB disconnect voltage & RX squelch trim */
#define OTP_USB_TRIM			0x18

struct gemini_usb_phy_ctrl;

struct gemini_usb_phy_port {
	struct gemini_usb_phy_ctrl *ctrl;
	struct phy *phy;
	void __iomem *regs;
	unsigned int index;
};

struct gemini_usb_phy_ctrl {
	struct device *dev;
	void __iomem *moon0;
	void __iomem *moon3;
	void __iomem *qch;
	void __iomem *otp;
	struct gemini_usb_phy_port ports[GEMINI_USB_NUM_PORTS];
};

static int gemini_qch_power_on(struct gemini_usb_phy_ctrl *ctrl,
			       unsigned int port)
{
	unsigned int shift = QCH_SHIFT(port);
	u32 mask = QCH_STATUS_MASK << shift;
	u32 run_idle = QCH_STATE_RUN_IDLE << shift;
	u32 run_active = QCH_STATE_RUN_ACTIVE << shift;
	u32 val;
	int ret;

	writel(HWM_SET(QCH_CTRL_WAKE << shift), ctrl->qch + QCH_USB_REG);

	ret = readl_poll_timeout_atomic(ctrl->qch + QCH_USB_REG, val,
					(val & mask) == run_idle ||
					(val & mask) == run_active,
					10, 1000);
	if (ret) {
		dev_err(ctrl->dev,
			"port%u: Q-channel wake timed out (0x%08x)\n",
			port, val);
		return ret;
	}

	return 0;
}

static void gemini_qch_power_off(struct gemini_usb_phy_ctrl *ctrl,
				 unsigned int port)
{
	unsigned int shift = QCH_SHIFT(port);
	u32 mask = QCH_STATUS_MASK << shift;
	u32 run_active = QCH_STATE_RUN_ACTIVE << shift;
	u32 deny = QCH_STATE_DENY << shift;
	u32 val;
	int i;

	val = readl(ctrl->qch + QCH_USB_REG);
	if ((val & mask) == run_active) {
		writel(HWM_CLR(QCH_CTRL_QREQN << shift),
		       ctrl->qch + QCH_USB_REG);
		for (i = 0; i < 100; i++) {
			val = readl(ctrl->qch + QCH_USB_REG) & mask;
			if (val == 0)
				break;
			if (val == deny) {
				/* Denied: restore QREQn and abort gating */
				writel(HWM_SET(QCH_CTRL_QREQN << shift),
				       ctrl->qch + QCH_USB_REG);
				dev_warn(ctrl->dev,
					 "port%u: Q-channel power-off denied (0x%08x)\n",
					 port, val);
				return;
			}
			udelay(10);
		}
		if ((readl(ctrl->qch + QCH_USB_REG) & mask) != 0) {
			dev_warn(ctrl->dev,
				 "port%u: Q-channel power-off timeout\n", port);
			return;
		}
	}

	/* Gate USBC + UPHY clocks, then clear Q-channel clk bit */
	writel(HWM_CLR(USB_BIT_USBC(port) | USB_BIT_UPHY(port)),
	       ctrl->moon0 + MOON0_CLKEN2);
	writel(HWM_CLR(QCH_CTRL_CLKEN << shift), ctrl->qch + QCH_USB_REG);
}

static void gemini_uphy_pll_power_on_seq(struct gemini_usb_phy_port *p)
{
	/* The PLL needs two off/on cycles to lock reliably */
	writel(UPHY_GCTRL2_PLL_OFF, p->regs + UPHY_GCTRL2);
	mdelay(1);
	writel(UPHY_GCTRL2_PLL_ON, p->regs + UPHY_GCTRL2);
	mdelay(1);
	writel(UPHY_GCTRL2_PLL_OFF, p->regs + UPHY_GCTRL2);
	mdelay(1);
	writel(UPHY_GCTRL2_PLL_ON, p->regs + UPHY_GCTRL2);
	mdelay(1);
	writel(UPHY_GCTRL2_PLL_AUTO, p->regs + UPHY_GCTRL2);
	mdelay(20);
}

static void gemini_uphy_apply_otp(struct gemini_usb_phy_port *p)
{
	struct gemini_usb_phy_ctrl *ctrl = p->ctrl;
	u32 otp_val = 0, disc = UPHY_CFG7_DISC_DEFAULT, sq = 0;
	u32 reg;

	if (ctrl->otp) {
		/* Ensure OTP clock (MOON0 clken[0] bit 5) is enabled before read */
		u32 clken0 = readl(ctrl->moon0 + MOON0_CLKEN0);

		if (!(clken0 & CLKEN0_OTP)) {
			writel(HWM_SET(CLKEN0_OTP), ctrl->moon0 + MOON0_CLKEN0);
			udelay(10);
		}

		otp_val = readl(ctrl->otp + OTP_USB_TRIM);
		if (p->index == 0) {
			disc = otp_val & 0x1f;
			sq = (otp_val >> 5) & 0x7;
		} else {
			disc = (otp_val >> 8) & 0x1f;
			sq = (otp_val >> 13) & 0x7;
		}

		/* 0 and 0x1f mean that the part is not trimmed */
		if (disc == 0 || disc == 0x1f)
			disc = UPHY_CFG7_DISC_DEFAULT;
	}

	reg = readl(p->regs + UPHY_CFG7);
	reg = (reg & ~UPHY_CFG7_DISC_MASK) | disc;
	writel(reg, p->regs + UPHY_CFG7);

	if (sq != 0) {
		reg = readl(p->regs + UPHY_CFG25);
		reg = (reg & ~UPHY_CFG25_SQ_MASK) | sq;
		writel(reg, p->regs + UPHY_CFG25);
	}
}

static void gemini_uphy_disable_charger(struct gemini_usb_phy_port *p)
{
	u32 val;

	/* Standard downstream port: battery charging detection off */
	val = readl(p->regs + UPHY_CFG16);
	val = (val & ~UPHY_CFG16_BC_EN) | UPHY_CFG16_SDP_OR;
	writel(val, p->regs + UPHY_CFG16);
	writel(UPHY_CFG17_DEFAULT, p->regs + UPHY_CFG17);
	writel(UPHY_CFG3_DEFAULT, p->regs + UPHY_CFG3);
}

static int gemini_uphy_init(struct phy *phy)
{
	struct gemini_usb_phy_port *p = phy_get_drvdata(phy);
	struct gemini_usb_phy_ctrl *ctrl = p->ctrl;
	unsigned int port = p->index;
	u32 usbc_bit = USB_BIT_USBC(port);
	u32 uphy_bit = USB_BIT_UPHY(port);
	u32 val;
	int ret;

	/* Bus access has to work before anything else is touched */
	ret = gemini_qch_power_on(ctrl, port);
	if (ret)
		return ret;

	writel(HWM_SET(usbc_bit), ctrl->moon0 + MOON0_CLKEN2);
	writel(HWM_SET(uphy_bit), ctrl->moon0 + MOON0_CLKEN2);

	writel(HWM_SET(uphy_bit), ctrl->moon0 + MOON0_RESET2);
	mdelay(1);
	writel(HWM_CLR(uphy_bit), ctrl->moon0 + MOON0_RESET2);
	mdelay(1);

	writel(port == 0 ? UPHY0_GCTRL0_DEFAULT : UPHY1_GCTRL0_DEFAULT,
	       p->regs + UPHY_GCTRL0);
	gemini_uphy_pll_power_on_seq(p);

	/* The controller reset needs a running PHY clock */
	writel(HWM_SET(usbc_bit), ctrl->moon0 + MOON0_RESET2);
	mdelay(1);
	writel(HWM_CLR(usbc_bit), ctrl->moon0 + MOON0_RESET2);

	val = readl(p->regs + UPHY_CFG19);
	writel(val | UPHY_CFG19_WORKAROUND, p->regs + UPHY_CFG19);

	gemini_uphy_apply_otp(p);

	/* Port 0 is dual-role, only host mode is supported so far */
	if (port == 0)
		writel(HWM_SET(USBC0_HOST_MODE_BITS),
		       ctrl->moon3 + MOON3_USBC_CTL);

	gemini_uphy_disable_charger(p);

	return 0;
}

static int gemini_uphy_power_on(struct phy *phy)
{
	struct gemini_usb_phy_port *p = phy_get_drvdata(phy);

	/* If PLL was previously powered down via power_off(), re-lock it */
	if (readl(p->regs + UPHY_GCTRL2) & BIT(3))
		gemini_uphy_pll_power_on_seq(p);

	return 0;
}

static int gemini_uphy_power_off(struct phy *phy)
{
	struct gemini_usb_phy_port *p = phy_get_drvdata(phy);
	u32 val;

	val = readl(p->regs + UPHY_CFG16);
	writel(val & ~UPHY_CFG16_BC_EN, p->regs + UPHY_CFG16);

	val = readl(p->regs + UPHY_GCTRL2);
	writel(val | UPHY_GCTRL2_PLL_OFF, p->regs + UPHY_GCTRL2);

	return 0;
}

static int gemini_uphy_exit(struct phy *phy)
{
	struct gemini_usb_phy_port *p = phy_get_drvdata(phy);

	gemini_qch_power_off(p->ctrl, p->index);
	return 0;
}

static const struct phy_ops gemini_uphy_ops = {
	.init		= gemini_uphy_init,
	.exit		= gemini_uphy_exit,
	.power_on	= gemini_uphy_power_on,
	.power_off	= gemini_uphy_power_off,
	.owner		= THIS_MODULE,
};

static struct phy *gemini_uphy_xlate(struct device *dev,
				     const struct of_phandle_args *args)
{
	struct gemini_usb_phy_ctrl *ctrl = dev_get_drvdata(dev);

	if (args->args_count != 1 || args->args[0] >= GEMINI_USB_NUM_PORTS)
		return ERR_PTR(-EINVAL);

	return ctrl->ports[args->args[0]].phy;
}

static void __iomem *gemini_map_shared_reg(struct platform_device *pdev,
					   const char *name, bool optional)
{
	struct resource *res;
	void __iomem *base;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return optional ? NULL : ERR_PTR(-EINVAL);

	base = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!base)
		return ERR_PTR(-ENOMEM);

	return base;
}

static int gemini_usb_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gemini_usb_phy_ctrl *ctrl;
	struct phy_provider *provider;
	unsigned int i;

	ctrl = devm_kzalloc(dev, sizeof(*ctrl), GFP_KERNEL);
	if (!ctrl)
		return -ENOMEM;

	ctrl->dev = dev;

	ctrl->ports[0].regs = devm_platform_ioremap_resource_byname(pdev, "uphy0");
	if (IS_ERR(ctrl->ports[0].regs))
		return PTR_ERR(ctrl->ports[0].regs);

	ctrl->ports[1].regs = devm_platform_ioremap_resource_byname(pdev, "uphy1");
	if (IS_ERR(ctrl->ports[1].regs))
		return PTR_ERR(ctrl->ports[1].regs);

	/* Shared SoC system-control blocks: use devm_ioremap (non-exclusive) */
	ctrl->moon0 = gemini_map_shared_reg(pdev, "moon0", false);
	if (IS_ERR(ctrl->moon0))
		return PTR_ERR(ctrl->moon0);

	ctrl->moon3 = gemini_map_shared_reg(pdev, "moon3", false);
	if (IS_ERR(ctrl->moon3))
		return PTR_ERR(ctrl->moon3);

	ctrl->qch = gemini_map_shared_reg(pdev, "qch", false);
	if (IS_ERR(ctrl->qch))
		return PTR_ERR(ctrl->qch);

	ctrl->otp = gemini_map_shared_reg(pdev, "otp", true);
	if (IS_ERR(ctrl->otp))
		return PTR_ERR(ctrl->otp);

	for (i = 0; i < GEMINI_USB_NUM_PORTS; i++) {
		struct gemini_usb_phy_port *p = &ctrl->ports[i];

		p->ctrl = ctrl;
		p->index = i;
		p->phy = devm_phy_create(dev, NULL, &gemini_uphy_ops);
		if (IS_ERR(p->phy))
			return PTR_ERR(p->phy);

		phy_set_drvdata(p->phy, p);
	}

	platform_set_drvdata(pdev, ctrl);

	provider = devm_of_phy_provider_register(dev, gemini_uphy_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id gemini_usb_phy_dt_ids[] = {
	{ .compatible = "sunplus,gemini-usb2-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, gemini_usb_phy_dt_ids);

static struct platform_driver sunplus_gemini_usb_phy_driver = {
	.probe		= gemini_usb_phy_probe,
	.driver		= {
		.name		= "sunplus-gemini-usb2-phy",
		.of_match_table	= gemini_usb_phy_dt_ids,
	},
};
module_platform_driver(sunplus_gemini_usb_phy_driver);

MODULE_DESCRIPTION("Sunplus GEMINI (8368-U) USB 2.0 PHY driver");
MODULE_LICENSE("GPL");
