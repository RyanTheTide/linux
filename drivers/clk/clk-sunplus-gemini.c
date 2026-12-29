// SPDX-License-Identifier: GPL-2.0-only
/*
 * PLLs and dividers of the Sunplus GEMINI 8368-U
 *
 * The boot loader sets up all rates. This driver only reports them.
 */

#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/sunplus,gemini-clkc.h>

#define GEMINI_DCG_A		0x0c
#define GEMINI_DCG_B		0x10
#define GEMINI_PLLC0		0x20
#define  PLLC0_MUL5		BIT(3)
#define  PLLC0_FBDIV		GENMASK(8, 4)
#define  PLLC0_MUL3		BIT(11)
#define  PLLC0_HALF		BIT(15)
#define GEMINI_PLLC1		0x24
#define  PLLC1_QUARTER		BIT(1)
#define  PLLC1_PREDIV		GENMASK(5, 4)
#define GEMINI_PLLH		0x68
#define  PLLH_LOW		BIT(4)

#define GEMINI_NUM_CLKS		(GEMINI_CLK_DCG6 + 1)

struct gemini_clk {
	struct clk_hw hw;
	void __iomem *base;
	u8 reg;
	u8 shift;
};

struct gemini_clk_desc {
	const char *name;
	const struct clk_ops *ops;
	u8 reg;
	u8 shift;
};

/* Dividers of PLLH in half steps, the remaining selector values are invalid */
static const u8 gemini_half_divs[] = {
	6, 8, 10, 12, 14, 15, 16, 18, 20, 21, 24, 25,
};

static struct gemini_clk *to_gemini_clk(struct clk_hw *hw)
{
	return container_of(hw, struct gemini_clk, hw);
}

static unsigned long gemini_pllc_recalc_rate(struct clk_hw *hw,
					     unsigned long parent_rate)
{
	struct gemini_clk *clk = to_gemini_clk(hw);
	u32 val0 = readl(clk->base + GEMINI_PLLC0);
	u32 val1 = readl(clk->base + GEMINI_PLLC1);
	unsigned int div = FIELD_GET(PLLC1_PREDIV, val1) + 1;
	u64 rate = parent_rate;

	rate *= FIELD_GET(PLLC0_FBDIV, val0) + 1;
	if (val0 & PLLC0_MUL5)
		rate *= 5;
	if (val0 & PLLC0_MUL3)
		rate *= 3;
	if (val0 & PLLC0_HALF)
		div *= 2;
	if (val1 & PLLC1_QUARTER)
		div *= 4;

	return div_u64(rate, div);
}

static unsigned long gemini_pllh_recalc_rate(struct clk_hw *hw,
					     unsigned long parent_rate)
{
	struct gemini_clk *clk = to_gemini_clk(hw);

	if (readl(clk->base + GEMINI_PLLH) & PLLH_LOW)
		return parent_rate * 60;

	return parent_rate * 80;
}

static unsigned long gemini_div_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct gemini_clk *clk = to_gemini_clk(hw);
	u32 sel = (readl(clk->base + clk->reg) >> clk->shift) & 0xf;

	if (sel >= ARRAY_SIZE(gemini_half_divs))
		return 0;

	return div_u64((u64)parent_rate * 2, gemini_half_divs[sel]);
}

static const struct clk_ops gemini_pllc_ops = {
	.recalc_rate = gemini_pllc_recalc_rate,
};

static const struct clk_ops gemini_pllh_ops = {
	.recalc_rate = gemini_pllh_recalc_rate,
};

static const struct clk_ops gemini_div_ops = {
	.recalc_rate = gemini_div_recalc_rate,
};

static const struct gemini_clk_desc gemini_clks[GEMINI_NUM_CLKS] = {
	[GEMINI_CLK_PLLC]	= { "pllc", &gemini_pllc_ops },
	[GEMINI_CLK_PLLH]	= { "pllh", &gemini_pllh_ops },
	[GEMINI_CLK_SYSCLK]	= { "sysclk", &gemini_div_ops, GEMINI_PLLH, 0 },
	[GEMINI_CLK_DCG0]	= { "dcg0", &gemini_div_ops, GEMINI_DCG_A, 0 },
	[GEMINI_CLK_DCG1]	= { "dcg1", &gemini_div_ops, GEMINI_DCG_A, 4 },
	[GEMINI_CLK_DCG2]	= { "dcg2", &gemini_div_ops, GEMINI_DCG_A, 8 },
	[GEMINI_CLK_DCG3]	= { "dcg3", &gemini_div_ops, GEMINI_DCG_A, 12 },
	[GEMINI_CLK_DCG4]	= { "dcg4", &gemini_div_ops, GEMINI_DCG_B, 0 },
	[GEMINI_CLK_DCG5]	= { "dcg5", &gemini_div_ops, GEMINI_DCG_B, 4 },
	[GEMINI_CLK_DCG6]	= { "dcg6", &gemini_div_ops, GEMINI_DCG_B, 8 },
};

static int gemini_clk_probe(struct platform_device *pdev)
{
	const struct clk_parent_data osc = { .index = 0 };
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *data;
	struct gemini_clk *clks;
	void __iomem *base;
	int i, ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	clks = devm_kcalloc(dev, GEMINI_NUM_CLKS, sizeof(*clks), GFP_KERNEL);
	if (!clks)
		return -ENOMEM;

	data = devm_kzalloc(dev, struct_size(data, hws, GEMINI_NUM_CLKS),
			    GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->num = GEMINI_NUM_CLKS;

	for (i = 0; i < GEMINI_NUM_CLKS; i++) {
		const struct gemini_clk_desc *desc = &gemini_clks[i];
		const struct clk_hw *pllh = &clks[GEMINI_CLK_PLLH].hw;
		struct clk_init_data init = {
			.name = desc->name,
			.ops = desc->ops,
			.num_parents = 1,
		};

		if (desc->ops == &gemini_div_ops)
			init.parent_hws = &pllh;
		else
			init.parent_data = &osc;

		clks[i].base = base;
		clks[i].reg = desc->reg;
		clks[i].shift = desc->shift;
		clks[i].hw.init = &init;

		ret = devm_clk_hw_register(dev, &clks[i].hw);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register %s\n",
					     desc->name);

		data->hws[i] = &clks[i].hw;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static const struct of_device_id gemini_clk_of_match[] = {
	{ .compatible = "sunplus,gemini-clkc" },
	{ }
};
MODULE_DEVICE_TABLE(of, gemini_clk_of_match);

static struct platform_driver gemini_clk_driver = {
	.probe = gemini_clk_probe,
	.driver = {
		.name = "sunplus-gemini-clk",
		.of_match_table = gemini_clk_of_match,
	},
};
module_platform_driver(gemini_clk_driver);

MODULE_DESCRIPTION("Sunplus GEMINI 8368-U clock driver");
MODULE_LICENSE("GPL");
