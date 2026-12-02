// SPDX-License-Identifier: GPL-2.0
/*
 * Sophgo CV1800 series SoC restart
 *
 * A warm reset request to the state machine in the RTC subsystem
 * (cv1800-rtcsys): the whole chip resets and the boot ROM starts again.
 */

#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/regmap.h>

/* Offsets in the RTC subsystem's syscon (RTC_CTRL at 0, RTC core at 0x1000) */
#define RTC_CTRL0_UNLOCKKEY	0x0004
#define RTC_CTRL0		0x0008
#define RTC_EN_WARM_RST_REQ	0x10cc

#define CTRL0_UNLOCK_MAGIC	0xab18
#define CTRL0_REQ_WARM_RST	0xffff0810	/* write mask, request bit 4 */

static int cv1800_restart(struct sys_off_data *data)
{
	struct regmap *map = data->cb_data;

	regmap_write(map, RTC_EN_WARM_RST_REQ, 1);
	regmap_write(map, RTC_CTRL0_UNLOCKKEY, CTRL0_UNLOCK_MAGIC);
	regmap_write(map, RTC_CTRL0, CTRL0_REQ_WARM_RST);
	mdelay(1000);

	return NOTIFY_DONE;
}

static int cv1800_reboot_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regmap *map;

	map = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(map))
		return PTR_ERR(map);

	return devm_register_restart_handler(dev, cv1800_restart, map);
}

static struct platform_driver cv1800_reboot_driver = {
	.probe	= cv1800_reboot_probe,
	.driver	= {
		.name	= "cv1800-reboot",
	},
};
module_platform_driver(cv1800_reboot_driver);

MODULE_ALIAS("platform:cv1800-reboot");
MODULE_DESCRIPTION("Sophgo CV1800 series SoC restart driver");
MODULE_LICENSE("GPL");
