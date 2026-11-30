// SPDX-License-Identifier: GPL-2.0-only
/*
 * Support for the Sharp SL-Cxx00 series of PDAs
 * Models: SL-C3000 (Spitz), SL-C1000 (Akita) and SL-C3100 (Borzoi)
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/of.h>
#include <linux/io.h>
#include <linux/reboot.h>
#include <linux/pm.h>

#include <asm/mach/sharpsl_param.h>

#include "generic.h"
#include "reset.h"
#include "smemc.h"
#include "spitz.h"

/* ON_RESET gpio, toggled to reset the CPU */
static struct gpio_desc *spitz_reset_gpio;

/*
 * Reset the CPU by pulsing ON_RESET low-high-low, then fall back to the
 * watchdog reset if that does not take effect. The bootloader reads MSC0
 * after the reset to tell power-off from reboot.
 */
static void spitz_poweroff(void)
{
	gpiod_set_value(spitz_reset_gpio, 0);
	mdelay(2);
	gpiod_set_value(spitz_reset_gpio, 1);
	mdelay(2);
	gpiod_set_value(spitz_reset_gpio, 0);
	mdelay(10);
	pxa_restart(REBOOT_HARD, NULL);
}

/*
 * The bootloader selects reboot or power-off from the high half of MSC0:
 * 0x7ff0 is power-off, 0x7ee0 is reboot. Both bits 24 and 20 must be cleared
 * for a reboot; the low half (timing configuration) is kept.
 */
static int spitz_restart_notify(struct notifier_block *nb,
				unsigned long action, void *cmd)
{
	uint32_t msc0 = __raw_readl(MSC0);

	__raw_writel((msc0 & 0xffff) | 0x7ee00000, MSC0);
	spitz_poweroff();
	return NOTIFY_DONE;
}

static struct notifier_block spitz_restart_nb = {
	.notifier_call = spitz_restart_notify,
	/* Run before the machine_desc restart bridge (priority 128) */
	.priority = 256,
};

static int spitz_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;

	spitz_reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(spitz_reset_gpio))
		return dev_err_probe(dev, PTR_ERR(spitz_reset_gpio),
				     "failed to get reset GPIO\n");

	if (!pm_power_off)
		pm_power_off = spitz_poweroff;

	if (register_restart_handler(&spitz_restart_nb))
		dev_warn(dev, "failed to register restart handler\n");

	return 0;
}

static const struct of_device_id spitz_dt_ids[] = {
	{ .compatible = "sharp,spitz", },
	{ .compatible = "sharp,akita", },
	{ .compatible = "sharp,borzoi", },
	{ .compatible = "sharp,terrier", },
	{ }
};
MODULE_DEVICE_TABLE(of, spitz_dt_ids);

static struct platform_driver spitz_driver = {
	.driver = {
		.name = "spitz-machine",
		.of_match_table = spitz_dt_ids,
	},
	.probe = spitz_probe,
};

#define SPITZ_COMADJ_MAGIC	0x44414d43u	/* 'C','M','A','D' */
#define SPITZ_COMADJ_DEFAULT	125

/*
 * Load the per-unit parameters (LCD common voltage, touch calibration) that
 * the Sharp bootloader leaves in RAM. This must run before the corgi-lcd
 * driver probes: it reads sharpsl_param.comadj to set the panel common
 * voltage, and a value of 0 renders the background grey. If the parameter
 * area is not valid, use the default common voltage.
 */
static int __init spitz_sharpsl_param_init(void)
{
	sharpsl_save_param();
	if (sharpsl_param.comadj_keyword != SPITZ_COMADJ_MAGIC)
		sharpsl_param.comadj = SPITZ_COMADJ_DEFAULT;
	return 0;
}
early_initcall(spitz_sharpsl_param_init);

module_platform_driver(spitz_driver);

MODULE_DESCRIPTION("Sharp Zaurus SL-Cxx00 machine driver");
MODULE_LICENSE("GPL");
