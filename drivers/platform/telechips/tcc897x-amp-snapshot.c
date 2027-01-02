// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read the two pins named in the Z6350BT stock DT aud_amp pinctrl state.
 *
 * This is an opt-in inventory probe, not a GPIO driver or amplifier driver.
 * It never changes pinmux, direction or output level. It does not reserve the
 * GPIO controller resource, which remains owned by the pinctrl driver.
 */
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>

#define TCC897X_GPIO_BASE	0x74200000
#define TCC897X_GPIO_SIZE	0x300
#define TCC897X_GPC		0x080
#define TCC897X_GPG		0x180
#define TCC897X_DATA		0x000
#define TCC897X_OUTPUT_ENABLE	0x004
#define TCC897X_FUNC2		0x038

static void tcc897x_amp_pin_snapshot(void __iomem *base, const char *name,
				     u32 port, unsigned int pin)
{
	u32 data = readl_relaxed(base + port + TCC897X_DATA);
	u32 output_enable = readl_relaxed(base + port + TCC897X_OUTPUT_ENABLE);
	u32 func2 = readl_relaxed(base + port + TCC897X_FUNC2);
	u32 func = (func2 >> (4 * (pin - 16))) & 0xf;

	pr_info("tcc897x-amp-snapshot: %s data=%u output_enable=%u function=%u (raw data=%08x oe=%08x fn2=%08x)\n",
		name, !!(data & BIT(pin)), !!(output_enable & BIT(pin)),
		func, data, output_enable, func2);
}

static int __init tcc897x_amp_snapshot_init(void)
{
	void __iomem *gpio;

	gpio = ioremap(TCC897X_GPIO_BASE, TCC897X_GPIO_SIZE);
	if (!gpio)
		return -ENOMEM;

	tcc897x_amp_pin_snapshot(gpio, "gpc-16", TCC897X_GPC, 16);
	tcc897x_amp_pin_snapshot(gpio, "gpg-17", TCC897X_GPG, 17);
	iounmap(gpio);
	return 0;
}

static void __exit tcc897x_amp_snapshot_exit(void)
{
}

module_init(tcc897x_amp_snapshot_init);
module_exit(tcc897x_amp_snapshot_exit);

MODULE_DESCRIPTION("Z6350BT read-only amplifier GPIO state snapshot");
MODULE_AUTHOR("Z6350BT bringup team");
MODULE_LICENSE("GPL");
