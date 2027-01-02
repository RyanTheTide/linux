// SPDX-License-Identifier: GPL-2.0-only
/*
 * Telechips TCC897x I2C master, polling path.
 *
 * Register commands and prescaler are derived from Telechips' GPLv2
 * i2c-tcc.c and the Z6350BT's captured device tree. This driver is for
 * later board bring-up; the first RAM-boot DT does not enable I2C.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define TCC_I2C_PRES		0x00
#define TCC_I2C_CTRL		0x04
#define TCC_I2C_TXR		0x08
#define TCC_I2C_CMD		0x0c
#define TCC_I2C_RXR		0x10
#define TCC_I2C_SR		0x14

#define TCC_I2C_CTRL_EN		BIT(7)
#define TCC_I2C_CMD_STA		BIT(7)
#define TCC_I2C_CMD_STO		BIT(6)
#define TCC_I2C_CMD_RD		BIT(5)
#define TCC_I2C_CMD_WR		BIT(4)
#define TCC_I2C_CMD_NACK	BIT(3)
#define TCC_I2C_CMD_IACK	BIT(0)
#define TCC_I2C_SR_RXACK	BIT(7)
#define TCC_I2C_SR_BUSY		BIT(6)
#define TCC_I2C_SR_TIP		BIT(1)

struct tcc897x_i2c {
	void __iomem *regs;
	void __iomem *port_cfg;
	struct i2c_adapter adapter;
};

static int tcc897x_i2c_wait(struct tcc897x_i2c *i2c)
{
	u32 cmd, status;
	int ret;

	ret = readl_poll_timeout(i2c->regs + TCC_I2C_CMD, cmd,
				 !(cmd & 0xf0), 10, 500000);
	if (ret)
		return ret;
	ret = readl_poll_timeout(i2c->regs + TCC_I2C_SR, status,
				 !(status & TCC_I2C_SR_TIP), 10, 500000);
	if (ret)
		return ret;
	writel(cmd | TCC_I2C_CMD_IACK, i2c->regs + TCC_I2C_CMD);
	return 0;
}

static int tcc897x_i2c_ack(struct tcc897x_i2c *i2c, bool ignore_nak)
{
	if (!(readl(i2c->regs + TCC_I2C_SR) & TCC_I2C_SR_RXACK) || ignore_nak)
		return 0;
	return -ENXIO;
}

static int tcc897x_i2c_xfer(struct i2c_adapter *adapter,
			    struct i2c_msg *messages, int count)
{
	struct tcc897x_i2c *i2c = i2c_get_adapdata(adapter);
	int i, j, ret;
	u32 status;

	if (count < 1)
		return -EINVAL;
	status = readl(i2c->regs + TCC_I2C_SR);
	if (status & TCC_I2C_SR_BUSY)
		return -EBUSY;

	for (i = 0; i < count; i++) {
		struct i2c_msg *msg = &messages[i];
		u8 address;

		if (msg->flags & ~(I2C_M_RD | I2C_M_IGNORE_NAK |
				   I2C_M_REV_DIR_ADDR | I2C_M_DMA_SAFE)) {
			ret = -EOPNOTSUPP;
			goto stop;
		}
		address = (msg->addr << 1) | !!(msg->flags & I2C_M_RD);
		if (msg->flags & I2C_M_REV_DIR_ADDR)
			address ^= 1;
		writel(address, i2c->regs + TCC_I2C_TXR);
		writel(TCC_I2C_CMD_STA | TCC_I2C_CMD_WR,
		       i2c->regs + TCC_I2C_CMD);
		ret = tcc897x_i2c_wait(i2c);
		if (ret)
			goto stop;
		ret = tcc897x_i2c_ack(i2c,
					 !!(msg->flags & I2C_M_IGNORE_NAK));
		if (ret)
			goto stop;

		for (j = 0; j < msg->len; j++) {
			if (msg->flags & I2C_M_RD) {
				u32 command = TCC_I2C_CMD_RD;

				if (j == msg->len - 1)
					command |= TCC_I2C_CMD_NACK;
				writel(command, i2c->regs + TCC_I2C_CMD);
				ret = tcc897x_i2c_wait(i2c);
				if (ret)
					goto stop;
				msg->buf[j] = readl(i2c->regs + TCC_I2C_RXR);
			} else {
				writel(msg->buf[j], i2c->regs + TCC_I2C_TXR);
				writel(TCC_I2C_CMD_WR, i2c->regs + TCC_I2C_CMD);
				ret = tcc897x_i2c_wait(i2c);
				if (ret)
					goto stop;
				ret = tcc897x_i2c_ack(i2c,
						 !!(msg->flags & I2C_M_IGNORE_NAK));
				if (ret)
					goto stop;
			}
		}
	}
	ret = count;

stop:
	writel(TCC_I2C_CMD_STO, i2c->regs + TCC_I2C_CMD);
	if (tcc897x_i2c_wait(i2c) && ret >= 0)
		ret = -ETIMEDOUT;
	return ret;
}

static u32 tcc897x_i2c_functionality(struct i2c_adapter *adapter)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm tcc897x_i2c_algorithm = {
	.master_xfer = tcc897x_i2c_xfer,
	.functionality = tcc897x_i2c_functionality,
};

static int tcc897x_i2c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tcc897x_i2c *i2c;
	struct clk *clk;
	u32 source_hz, scl_hz = I2C_MAX_STANDARD_MODE_FREQ;
	u32 port_mux, inherited_mux, prescale;
	int core, ret;

	i2c = devm_kzalloc(dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;
	i2c->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2c->regs))
		return PTR_ERR(i2c->regs);
	i2c->port_cfg = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(i2c->port_cfg))
		return PTR_ERR(i2c->port_cfg);

	core = of_alias_get_id(dev->of_node, "i2c");
	if (core < 0 || core > 3)
		return dev_err_probe(dev, -EINVAL, "I2C core alias 0..3 required\n");
	if (of_property_read_u32(dev->of_node, "telechips,port-mux", &port_mux))
		return dev_err_probe(dev, -EINVAL, "port-mux required\n");
	if (port_mux > 0xff)
		return -EINVAL;
	inherited_mux = (readl(i2c->port_cfg) >> (core * 8)) & 0xff;
	if (inherited_mux != port_mux)
		return dev_err_probe(dev, -ENODEV,
			"inherited I2C port mux differs: core=%d current=%#x requested=%#x\n",
			core, inherited_mux, port_mux);

	/* The stock node has both a bus gate and a peripheral source. A new DT
	 * must name the source "core" or supply its measured input rate;
	 * selecting the first unnamed clock could pick the wrong one.
	 */
	clk = devm_clk_get_optional_enabled(dev, "core");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "clock unavailable\n");
	if (clk) {
		source_hz = clk_get_rate(clk);
	} else if (of_property_read_u32(dev->of_node,
					 "telechips,input-clock-hz", &source_hz)) {
		return dev_err_probe(dev, -EINVAL, "input clock rate required\n");
	}
	/* Stock TCC DT uses scl-clock-frequency for the bus rate. Its
	 * clock-frequency field describes the core input (4 MHz on the saved
	 * board), so never treat it as the requested SCL.
	 */
	of_property_read_u32(dev->of_node, "scl-clock-frequency", &scl_hz);
	if (scl_hz < 10000 || scl_hz > I2C_MAX_FAST_MODE_FREQ ||
	    source_hz / (scl_hz * 5U) < 2)
		return dev_err_probe(dev, -EINVAL, "invalid clock rates\n");
	prescale = source_hz / (scl_hz * 5U) - 1;
	if (prescale > 0xffff)
		return -EINVAL;
	writel(prescale, i2c->regs + TCC_I2C_PRES);
	writel(TCC_I2C_CTRL_EN, i2c->regs + TCC_I2C_CTRL);
	writel(TCC_I2C_CMD_IACK, i2c->regs + TCC_I2C_CMD);

	strscpy(i2c->adapter.name, "TCC897x I2C", sizeof(i2c->adapter.name));
	i2c->adapter.owner = THIS_MODULE;
	i2c->adapter.algo = &tcc897x_i2c_algorithm;
	i2c->adapter.dev.parent = dev;
	i2c->adapter.dev.of_node = dev->of_node;
	i2c->adapter.nr = core;
	i2c_set_adapdata(&i2c->adapter, i2c);
	ret = devm_i2c_add_adapter(dev, &i2c->adapter);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register I2C bus\n");
	dev_info(dev, "I2C%d inherited mux=%#x source=%u Hz SCL=%u Hz\n",
		 core, port_mux, source_hz, scl_hz);
	return 0;
}

static const struct of_device_id tcc897x_i2c_of_match[] = {
	{ .compatible = "telechips,tcc897x-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, tcc897x_i2c_of_match);

static struct platform_driver tcc897x_i2c_driver = {
	.probe = tcc897x_i2c_probe,
	.driver = {
		.name = "tcc897x-i2c",
		.of_match_table = tcc897x_i2c_of_match,
	},
};
module_platform_driver(tcc897x_i2c_driver);

MODULE_DESCRIPTION("Telechips TCC897x polling I2C master");
MODULE_LICENSE("GPL");
