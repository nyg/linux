// SPDX-License-Identifier: GPL-2.0-only
/*
 * The iPhone 7's I2C bus shared with the Always-On Processor
 *
 * The force sensor under the Home button sits on an I2C bus of the AOP, next
 * to the bottom speaker's and the Taptic Engine's amplifiers. The AOP's
 * firmware only uses the bus to change an amplifier's state, which the AP
 * asks its SPUApp service for. So the AP takes the two pads as GPIOs for one
 * transfer at a time, under the lock of those requests, and routes them back
 * to the AOP's controller afterwards.
 *
 * The AOP announces the service after it has looked for its own devices on
 * the bus, and this driver waits for the service.
 */

#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c-algo-bit.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/aop-spuapp.h>

struct apple_aop_i2c {
	struct i2c_adapter adap;
	struct i2c_algo_bit_data bit;
	struct apple_spuapp *spuapp;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_aop;
	struct pinctrl_state *pins_gpio;
	struct gpio_desc *sda;
	struct gpio_desc *scl;
};

static void apple_aop_i2c_setsda(void *data, int state)
{
	struct apple_aop_i2c *i2c = data;

	gpiod_set_value(i2c->sda, state);
}

static void apple_aop_i2c_setscl(void *data, int state)
{
	struct apple_aop_i2c *i2c = data;

	gpiod_set_value(i2c->scl, state);
}

static int apple_aop_i2c_getsda(void *data)
{
	struct apple_aop_i2c *i2c = data;

	return gpiod_get_value(i2c->sda);
}

static int apple_aop_i2c_getscl(void *data)
{
	struct apple_aop_i2c *i2c = data;

	return gpiod_get_value(i2c->scl);
}

static int apple_aop_i2c_pre_xfer(struct i2c_adapter *adap)
{
	struct apple_aop_i2c *i2c = container_of(adap, struct apple_aop_i2c, adap);
	int ret;

	apple_spuapp_i2c_lock(i2c->spuapp);

	/* The pads can be read while the AOP has them: a low line is a transfer. */
	if (gpiod_get_value(i2c->sda) != 1 || gpiod_get_value(i2c->scl) != 1) {
		ret = -EAGAIN;
		goto err_unlock;
	}

	/* Both GPIOs are released, as probe or the last stop condition left them. */
	ret = pinctrl_select_state(i2c->pinctrl, i2c->pins_gpio);
	if (ret)
		goto err_unlock;
	return 0;

err_unlock:
	apple_spuapp_i2c_unlock(i2c->spuapp);
	return ret;
}

static void apple_aop_i2c_post_xfer(struct i2c_adapter *adap)
{
	struct apple_aop_i2c *i2c = container_of(adap, struct apple_aop_i2c, adap);
	int ret;

	ret = pinctrl_select_state(i2c->pinctrl, i2c->pins_aop);
	if (ret)
		dev_err_ratelimited(adap->dev.parent,
				    "pads not handed back to the AOP: %d\n", ret);
	apple_spuapp_i2c_unlock(i2c->spuapp);
}

/* The GPIOs can only be requested while the pads are not routed to the AOP. */
static int apple_aop_i2c_get_gpios(struct device *dev, struct apple_aop_i2c *i2c)
{
	int ret, err;

	apple_spuapp_i2c_lock(i2c->spuapp);
	ret = pinctrl_select_state(i2c->pinctrl, i2c->pins_gpio);
	if (ret)
		goto out_unlock;

	i2c->sda = devm_gpiod_get(dev, "sda", GPIOD_OUT_HIGH_OPEN_DRAIN);
	ret = PTR_ERR_OR_ZERO(i2c->sda);
	if (!ret) {
		i2c->scl = devm_gpiod_get(dev, "scl", GPIOD_OUT_HIGH_OPEN_DRAIN);
		ret = PTR_ERR_OR_ZERO(i2c->scl);
	}

	err = pinctrl_select_state(i2c->pinctrl, i2c->pins_aop);
	if (!ret)
		ret = err;
out_unlock:
	apple_spuapp_i2c_unlock(i2c->spuapp);
	return ret;
}

static int apple_aop_i2c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_aop_i2c *i2c;
	int ret;

	i2c = devm_kzalloc(dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;

	i2c->spuapp = devm_apple_spuapp_get(dev);
	if (IS_ERR(i2c->spuapp))
		return dev_err_probe(dev, PTR_ERR(i2c->spuapp), "no SPUApp service\n");

	i2c->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(i2c->pinctrl))
		return dev_err_probe(dev, PTR_ERR(i2c->pinctrl), "no pinctrl\n");
	i2c->pins_aop = pinctrl_lookup_state(i2c->pinctrl, PINCTRL_STATE_DEFAULT);
	if (IS_ERR(i2c->pins_aop))
		return dev_err_probe(dev, PTR_ERR(i2c->pins_aop), "no default pins\n");
	i2c->pins_gpio = pinctrl_lookup_state(i2c->pinctrl, "gpio");
	if (IS_ERR(i2c->pins_gpio))
		return dev_err_probe(dev, PTR_ERR(i2c->pins_gpio), "no gpio pins\n");

	ret = apple_aop_i2c_get_gpios(dev, i2c);
	if (ret)
		return dev_err_probe(dev, ret, "no GPIOs\n");

	i2c->bit.data = i2c;
	i2c->bit.setsda = apple_aop_i2c_setsda;
	i2c->bit.setscl = apple_aop_i2c_setscl;
	i2c->bit.getsda = apple_aop_i2c_getsda;
	i2c->bit.getscl = apple_aop_i2c_getscl;
	i2c->bit.pre_xfer = apple_aop_i2c_pre_xfer;
	i2c->bit.post_xfer = apple_aop_i2c_post_xfer;
	i2c->bit.udelay = 5;			/* 100 kHz */
	i2c->bit.timeout = msecs_to_jiffies(10);

	i2c->adap.owner = THIS_MODULE;
	i2c->adap.algo_data = &i2c->bit;
	i2c->adap.dev.parent = dev;
	i2c->adap.dev.of_node = dev->of_node;
	strscpy(i2c->adap.name, dev_name(dev), sizeof(i2c->adap.name));

	platform_set_drvdata(pdev, i2c);
	return i2c_bit_add_bus(&i2c->adap);
}

static void apple_aop_i2c_remove(struct platform_device *pdev)
{
	struct apple_aop_i2c *i2c = platform_get_drvdata(pdev);

	i2c_del_adapter(&i2c->adap);
}

static const struct of_device_id apple_aop_i2c_of_match[] = {
	{ .compatible = "apple,t8010-aop-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_aop_i2c_of_match);

static struct platform_driver apple_aop_i2c_driver = {
	.driver = {
		.name = "i2c-apple-aop",
		.of_match_table = apple_aop_i2c_of_match,
	},
	.probe = apple_aop_i2c_probe,
	.remove = apple_aop_i2c_remove,
};
module_platform_driver(apple_aop_i2c_driver);

MODULE_DESCRIPTION("iPhone 7 I2C bus shared with the Always-On Processor");
MODULE_LICENSE("GPL");
