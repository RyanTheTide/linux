// SPDX-License-Identifier: GPL-2.0-only
/*
 * Telechips TCC897x USB2 OTG PHY.
 *
 * Register sequence follows the TCC897x vendor GPLv2 PHY implementation.
 * The PCFG1 tuning word is board-specific and required in DT. Probe only
 * maps resources: hardware is changed solely when a consumer powers on PHY.
 */
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>

#define TCC_USB_PCFG0		0x00
#define TCC_USB_PCFG1		0x04
#define TCC_USB_PCFG2		0x08
#define TCC_USB_PCFG3		0x0c
#define TCC_USB_PCFG4		0x10
#define TCC_USB_LCFG0		0x18

#define TCC_USB_PCFG0_INIT	0x83000015
#define TCC_USB_PCFG0_RELEASE	(BIT(20) | BIT(24) | BIT(25) | BIT(31))
#define TCC_USB_LCFG0_PRSTN	BIT(29)
#define TCC_USB_LCFG0_VBUS_VALID	GENMASK(22, 21)

struct tcc897x_usb2_phy {
	void __iomem *base;
	struct clk_bulk_data *clks;
	int num_clks;
	u32 pcfg1;
	bool force_vbus_valid;
	bool powered;
};

static int tcc897x_usb2_power_on(struct phy *phy)
{
	struct tcc897x_usb2_phy *priv = phy_get_drvdata(phy);
	u32 pcfg0, lcfg0;
	int ret;

	if (priv->powered)
		return 0;

	ret = clk_bulk_prepare_enable(priv->num_clks, priv->clks);
	if (ret)
		return ret;

	/* Vendor phy-tcc-dwc_otg.c:184-217: assert POR/IDDQ and link reset. */
	writel(TCC_USB_PCFG0_INIT, priv->base + TCC_USB_PCFG0);
	writel(priv->pcfg1, priv->base + TCC_USB_PCFG1);
	writel(0x00000004, priv->base + TCC_USB_PCFG2);
	writel(0, priv->base + TCC_USB_PCFG3);
	writel(0, priv->base + TCC_USB_PCFG4);
	writel(0x30000000, priv->base + TCC_USB_LCFG0);
	lcfg0 = priv->force_vbus_valid ? TCC_USB_LCFG0_VBUS_VALID : 0;
	writel(lcfg0, priv->base + TCC_USB_LCFG0);

	/* Vendor phy-tcc-dwc_otg.c:218-224: release PHY reset, wait 10 ms. */
	pcfg0 = readl(priv->base + TCC_USB_PCFG0);
	pcfg0 &= ~TCC_USB_PCFG0_RELEASE;
	writel(pcfg0, priv->base + TCC_USB_PCFG0);
	msleep(10);
	writel(lcfg0 | TCC_USB_LCFG0_PRSTN, priv->base + TCC_USB_LCFG0);
	readl(priv->base + TCC_USB_LCFG0);

	priv->powered = true;
	return 0;
}

static int tcc897x_usb2_power_off(struct phy *phy)
{
	struct tcc897x_usb2_phy *priv = phy_get_drvdata(phy);

	if (!priv->powered)
		return 0;

	/* Preserve PHY and link registers; another processor may share them. */
	priv->powered = false;
	clk_bulk_disable_unprepare(priv->num_clks, priv->clks);
	return 0;
}

static const struct phy_ops tcc897x_usb2_ops = {
	.power_on = tcc897x_usb2_power_on,
	.power_off = tcc897x_usb2_power_off,
	.owner = THIS_MODULE,
};

static int tcc897x_usb2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tcc897x_usb2_phy *priv;
	struct phy_provider *provider;
	struct phy *phy;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	ret = of_property_read_u32(dev->of_node, "telechips,pcfg1", &priv->pcfg1);
	if (ret)
		return dev_err_probe(dev, ret, "board PCFG1 tuning is required\n");
	priv->force_vbus_valid = of_property_read_bool(dev->of_node,
						"telechips,force-vbus-valid");

	priv->num_clks = devm_clk_bulk_get_all(dev, &priv->clks);
	if (priv->num_clks < 0)
		return dev_err_probe(dev, priv->num_clks, "failed to get clocks\n");
	if (priv->num_clks != 2)
		return dev_err_probe(dev, -EINVAL,
				     "HSIO bus and isolation clocks required\n");

	phy = devm_phy_create(dev, NULL, &tcc897x_usb2_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	phy_set_drvdata(phy, priv);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id tcc897x_usb2_of_match[] = {
	{ .compatible = "telechips,tcc897x-usb2-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, tcc897x_usb2_of_match);

static struct platform_driver tcc897x_usb2_driver = {
	.probe = tcc897x_usb2_probe,
	.driver = {
		.name = "tcc897x-usb2-phy",
		.of_match_table = tcc897x_usb2_of_match,
	},
};
module_platform_driver(tcc897x_usb2_driver);

MODULE_DESCRIPTION("Telechips TCC897x USB2 OTG PHY");
MODULE_LICENSE("GPL");
