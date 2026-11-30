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
#include "mfp-pxa27x.h"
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

/*
 * The PC Card control signals (nPOE, nPWE, nPIOR/W, nPCE1/2, nPREG, nPWAIT,
 * nPIOIS16, PSKTSEL) and the static chip selects (nCS_2 SD, nCS_3 NAND, nCS_4
 * CF) are multiplexed pins that default to plain GPIO. Without this setup the
 * PXA drives nothing onto the slot: the card is powered but never decodes and
 * its memory windows read a stuck 0x88. The pinctrl nodes of the device tree
 * only mux the LCD and MMC pins.
 */
static unsigned long spitz_cf_mfp_config[] __initdata = {
	GPIO78_nCS_2,
	GPIO79_nCS_3,
	GPIO80_nCS_4,

	GPIO48_nPOE,
	GPIO49_nPWE,
	GPIO50_nPIOR,
	GPIO51_nPIOW,
	GPIO85_nPCE_1,
	GPIO54_nPCE_2,
	GPIO55_nPREG,
	GPIO56_nPWAIT,
	GPIO57_nIOIS16,
	GPIO104_PSKTSEL,

	GPIO94_GPIO,	/* CF_CD */
	GPIO105_GPIO,	/* CF_IRQ, socket 0 */
	GPIO106_GPIO,	/* CF2_IRQ, socket 1 */

	/* Audio: the device tree does not mux the I2S pins either */
	GPIO28_I2S_BITCLK_OUT,
	GPIO29_I2S_SDATA_IN,
	GPIO30_I2S_SDATA_OUT,
	GPIO31_I2S_SYNC,

	/* The codec control bus is i2c-gpio, so these must be plain GPIO */
	GPIO117_GPIO,
	GPIO118_GPIO,
};

/*
 * Run at arch_initcall: pxa2xx_mfp_config() skips pins until the postcore
 * pxa2xx_mfp_init() has marked them valid, and the PCMCIA probe needs the
 * pins before the first card insert.
 */
static int __init spitz_cf_slot_init(void)
{
	pxa2xx_mfp_config(ARRAY_AND_SIZE(spitz_cf_mfp_config));
	return 0;
}
arch_initcall(spitz_cf_slot_init);

module_platform_driver(spitz_driver);

MODULE_DESCRIPTION("Sharp Zaurus SL-Cxx00 machine driver");
MODULE_LICENSE("GPL");
