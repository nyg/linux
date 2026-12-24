// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Solid-state Home button of the iPhone 8 and 8 Plus
 *
 * The button does not move: a force sensor under it (an AD7149, the
 * firmware's "turtle" service) and the finger detection of the Touch ID
 * sensor in it (the "mesa" service) feed the click detection of the
 * Always-On Processor's firmware (the "aop-button" service). Three things
 * make it report clicks:
 *
 *   - the mesa service watches the sensor's finger detection only between
 *     the times the operating system uses the sensor itself: it is taken
 *     (command 0x20) and given back (0x21) once;
 *   - the turtle service holds its scans back until it has the unit's
 *     calibration or was told there is none (property 0x3d), else for a
 *     minute;
 *   - the button service drops a click that has no "click slot": a slot
 *     (property 0xd8) says for a kind of click, at one of the three click
 *     strengths, whether to report it and what the Taptic Engine plays.
 *
 * With a slot enabled, the service reports while a finger is on the button
 * and twice a second otherwise (EPIC subtype 0xc4, 118 bytes):
 *
 *   1   u8 clicked
 *   2   u8 finger detected
 *   17  the turtle service's report of the scan: raw value at 13 (u16),
 *       force at 25 (s16)
 *
 * The Taptic Engine is not driven yet: the slots ask for no click to be
 * played.
 */

#include <linux/input.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/aop.h>
#include <linux/unaligned.h>

#define AOP_REPORT_BUTTON		0xc4
#define AOP_BUTTON_CLICKED		1
#define AOP_BUTTON_MIN_LEN		2

#define AOP_BUTTON_PROP_CLICK_SLOT	0xd8
#define AOP_BUTTON_SPEEDS		3
#define AOP_BUTTON_NO_ASSET		0xffffffff

/*
 * The kinds of click, press and release of each: single, double, triple and
 * long. The firmware counts presses that follow each other quickly, and drops
 * a press together with its release if its kind has no slot.
 */
static const u8 apple_aop_button_states[] = { 0, 1, 2, 3, 4, 5, 14, 15 };

#define AOP_MESA_CMD_TAKE		0x20
#define AOP_MESA_CMD_GIVE_BACK		0x21

#define AOP_TURTLE_PROP_MODULE		0xd7

static void apple_aop_button_report(void *cookie, u16 subtype, const void *data, size_t len)
{
	struct input_dev *input = cookie;
	const u8 *report = data;

	if (subtype != AOP_REPORT_BUTTON || len < AOP_BUTTON_MIN_LEN)
		return;

	input_report_key(input, KEY_HOMEPAGE, !!report[AOP_BUTTON_CLICKED]);
	input_sync(input);
}

/*
 * A click slot: u32 kind of click, u32 click strength, u8 enabled, u32 gain,
 * u64 shortest and u64 longest time (of a double or triple click), s32 the
 * Taptic Engine asset to play (-1: none), u32 zero.
 */
static int apple_aop_button_slot(const struct apple_aop_service *service, u32 state, u32 speed)
{
	u8 slot[37] = { };

	put_unaligned_le32(state, slot);
	put_unaligned_le32(speed, slot + 4);
	slot[8] = 1;
	put_unaligned_le32(AOP_BUTTON_NO_ASSET, slot + 29);

	return apple_aop_set_property(service, AOP_BUTTON_PROP_CLICK_SLOT, slot, sizeof(slot));
}

static void apple_aop_button_unlisten(void *data)
{
	apple_aop_unlisten(data);
}

static int apple_aop_button_probe(struct platform_device *pdev)
{
	const struct apple_aop_service *service = dev_get_platdata(&pdev->dev);
	struct device *dev = &pdev->dev;
	struct input_dev *input;
	unsigned int i, speed;
	int ret;

	if (!service)
		return -ENODEV;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	input->name = "Apple Home Button";
	input->phys = "apple-aop-button/input0";
	input->id.bustype = BUS_HOST;
	input_set_capability(input, EV_KEY, KEY_HOMEPAGE);

	ret = input_register_device(input);
	if (ret)
		return ret;

	ret = apple_aop_listen(service, apple_aop_button_report, input);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, apple_aop_button_unlisten, (void *)service);
	if (ret)
		return ret;

	for (speed = 0; speed < AOP_BUTTON_SPEEDS; speed++) {
		for (i = 0; i < ARRAY_SIZE(apple_aop_button_states); i++) {
			ret = apple_aop_button_slot(service, apple_aop_button_states[i], speed);
			if (ret)
				return dev_err_probe(dev, ret, "click slot %u at strength %u\n",
						     apple_aop_button_states[i], speed);
		}
	}

	return 0;
}

static const struct of_device_id apple_aop_button_of_match[] = {
	{ .compatible = "apple,t8015-aop-button" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_aop_button_of_match);

static struct platform_driver apple_aop_button_driver = {
	.driver = {
		.name = "apple-aop-aop-button",
		.of_match_table = apple_aop_button_of_match,
	},
	.probe = apple_aop_button_probe,
};

/*
 * The Touch ID sensor's service. Giving the sensor back makes the firmware
 * reset it and watch its finger detection once the sensor says it is ready.
 * An original sensor does so only with the firmware the Secure Enclave hands
 * out. Once per start of the firmware: it counts the takers and stops with a
 * panic when one gives back more than it took.
 */
static int apple_aop_mesa_probe(struct platform_device *pdev)
{
	const struct apple_aop_service *service = dev_get_platdata(&pdev->dev);
	struct device *dev = &pdev->dev;
	int ret;

	if (!service)
		return -ENODEV;

	ret = apple_aop_call(service, AOP_MESA_CMD_TAKE, NULL, 0, NULL, 0);
	if (ret)
		return dev_err_probe(dev, ret > 0 ? -EIO : ret, "sensor not taken\n");
	ret = apple_aop_call(service, AOP_MESA_CMD_GIVE_BACK, NULL, 0, NULL, 0);
	if (ret)
		return dev_err_probe(dev, ret > 0 ? -EIO : ret, "sensor not given back\n");

	return 0;
}

static const struct of_device_id apple_aop_mesa_of_match[] = {
	{ .compatible = "apple,t8015-aop-mesa" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_aop_mesa_of_match);

static struct platform_driver apple_aop_mesa_driver = {
	.driver = {
		.name = "apple-aop-mesa",
		.of_match_table = apple_aop_mesa_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = apple_aop_mesa_probe,
};

/*
 * The force sensor's service. The firmware takes each calibration once: a
 * second copy of one clears it again.
 */
static const struct apple_aop_calibration apple_aop_turtle_calibration[] = {
	{ "apple,bt-pico-cal", 0x0b, 1 },
	{ "apple,orb-offset-cal", 0xd0, 2 },
	{ "apple,bt-inverse-filter-cal", 0xd1, 3 },
	{ "apple,turtle-hot-probe-cal", 0xd6, 4 },
};

static int apple_aop_turtle_probe(struct platform_device *pdev)
{
	const struct apple_aop_service *service = dev_get_platdata(&pdev->dev);
	struct device *dev = &pdev->dev;
	const char *module;
	int ret;

	if (!service)
		return -ENODEV;

	/* which button module it is: the sensor's settings follow it */
	if (!of_property_read_string(dev->of_node, "apple,module-revision", &module)) {
		ret = apple_aop_set_property(service, AOP_TURTLE_PROP_MODULE, module,
					     strlen(module) + 1);
		if (ret)
			dev_warn(dev, "module revision %s not applied: %d\n", module, ret);
	}

	return apple_aop_calibrate(service, dev, apple_aop_turtle_calibration,
				   ARRAY_SIZE(apple_aop_turtle_calibration));
}

static const struct of_device_id apple_aop_turtle_of_match[] = {
	{ .compatible = "apple,t8015-aop-turtle" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_aop_turtle_of_match);

static struct platform_driver apple_aop_turtle_driver = {
	.driver = {
		.name = "apple-aop-turtle",
		.of_match_table = apple_aop_turtle_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = apple_aop_turtle_probe,
};

static struct platform_driver * const apple_aop_button_drivers[] = {
	&apple_aop_turtle_driver,
	&apple_aop_mesa_driver,
	&apple_aop_button_driver,
};

static int __init apple_aop_button_init(void)
{
	return platform_register_drivers(apple_aop_button_drivers,
					 ARRAY_SIZE(apple_aop_button_drivers));
}
module_init(apple_aop_button_init);

static void __exit apple_aop_button_exit(void)
{
	platform_unregister_drivers(apple_aop_button_drivers,
				    ARRAY_SIZE(apple_aop_button_drivers));
}
module_exit(apple_aop_button_exit);

MODULE_DESCRIPTION("Apple AOP solid-state Home button driver");
MODULE_LICENSE("Dual MIT/GPL");
