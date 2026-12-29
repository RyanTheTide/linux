// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPIO driver for the Sunplus GEMINI 8368-U
 *
 * Every pin belongs either to a peripheral or to the GPIO block. This is
 * selected by two bits, one in the FIRST and one in the MASTER registers.
 * Except for FIRST and IN, the upper half of each register is a write mask
 * for the lower half.
 */

#include <linux/bits.h>
#include <linux/err.h>
#include <linux/gpio/driver.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#define GEMINI_NGPIO		96

#define GEMINI_GPIO_MASTER	0x00
#define GEMINI_GPIO_OE		0x20
#define GEMINI_GPIO_OUT		0x40
#define GEMINI_GPIO_IN		0x60

struct gemini_gpio {
	struct gpio_chip gc;
	void __iomem *base;
	void __iomem *first;
	spinlock_t lock;	/* protects the FIRST registers */
};

static void gemini_gpio_write(struct gemini_gpio *gpio, unsigned int reg,
			      unsigned int offset, bool val)
{
	u32 bit = BIT(offset % 16);

	writel((bit << 16) | (val ? bit : 0),
	       gpio->base + reg + offset / 16 * 4);
}

static bool gemini_gpio_read(struct gemini_gpio *gpio, unsigned int reg,
			     unsigned int offset)
{
	return readl(gpio->base + reg + offset / 16 * 4) & BIT(offset % 16);
}

static int gemini_gpio_request(struct gpio_chip *gc, unsigned int offset)
{
	struct gemini_gpio *gpio = gpiochip_get_data(gc);
	void __iomem *first = gpio->first + offset / 32 * 4;

	scoped_guard(spinlock_irqsave, &gpio->lock)
		writel(readl(first) | BIT(offset % 32), first);
	gemini_gpio_write(gpio, GEMINI_GPIO_MASTER, offset, true);

	return 0;
}

static int gemini_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct gemini_gpio *gpio = gpiochip_get_data(gc);

	if (gemini_gpio_read(gpio, GEMINI_GPIO_OE, offset))
		return GPIO_LINE_DIRECTION_OUT;

	return GPIO_LINE_DIRECTION_IN;
}

static int gemini_gpio_direction_input(struct gpio_chip *gc,
				       unsigned int offset)
{
	gemini_gpio_write(gpiochip_get_data(gc), GEMINI_GPIO_OE, offset, false);

	return 0;
}

static int gemini_gpio_set(struct gpio_chip *gc, unsigned int offset, int val)
{
	gemini_gpio_write(gpiochip_get_data(gc), GEMINI_GPIO_OUT, offset, val);

	return 0;
}

static int gemini_gpio_direction_output(struct gpio_chip *gc,
					unsigned int offset, int val)
{
	gemini_gpio_set(gc, offset, val);
	gemini_gpio_write(gpiochip_get_data(gc), GEMINI_GPIO_OE, offset, true);

	return 0;
}

static int gemini_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct gemini_gpio *gpio = gpiochip_get_data(gc);

	if (gemini_gpio_read(gpio, GEMINI_GPIO_OE, offset))
		return gemini_gpio_read(gpio, GEMINI_GPIO_OUT, offset);

	return gemini_gpio_read(gpio, GEMINI_GPIO_IN, offset);
}

static int gemini_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gemini_gpio *gpio;

	gpio = devm_kzalloc(dev, sizeof(*gpio), GFP_KERNEL);
	if (!gpio)
		return -ENOMEM;

	gpio->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(gpio->base))
		return PTR_ERR(gpio->base);

	gpio->first = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(gpio->first))
		return PTR_ERR(gpio->first);

	spin_lock_init(&gpio->lock);

	gpio->gc.label = dev_name(dev);
	gpio->gc.parent = dev;
	gpio->gc.owner = THIS_MODULE;
	gpio->gc.base = -1;
	gpio->gc.ngpio = GEMINI_NGPIO;
	gpio->gc.request = gemini_gpio_request;
	gpio->gc.get_direction = gemini_gpio_get_direction;
	gpio->gc.direction_input = gemini_gpio_direction_input;
	gpio->gc.direction_output = gemini_gpio_direction_output;
	gpio->gc.get = gemini_gpio_get;
	gpio->gc.set = gemini_gpio_set;

	return devm_gpiochip_add_data(dev, &gpio->gc, gpio);
}

static const struct of_device_id gemini_gpio_of_match[] = {
	{ .compatible = "sunplus,gemini-gpio" },
	{ }
};
MODULE_DEVICE_TABLE(of, gemini_gpio_of_match);

static struct platform_driver gemini_gpio_driver = {
	.probe = gemini_gpio_probe,
	.driver = {
		.name = "gpio-sunplus-gemini",
		.of_match_table = gemini_gpio_of_match,
	},
};
module_platform_driver(gemini_gpio_driver);

MODULE_DESCRIPTION("Sunplus GEMINI 8368-U GPIO driver");
MODULE_LICENSE("GPL");
