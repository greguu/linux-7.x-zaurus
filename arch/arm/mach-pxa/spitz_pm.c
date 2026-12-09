// SPDX-License-Identifier: GPL-2.0-only
/*
 * Battery and Power Management code for the Sharp SL-Cxx00
 *
 * Copyright (c) 2005 Richard Purdie
 *
 * The charge circuit and the indicator LED are driven through the SCOOP1 GPIO
 * expander (gpio numbers PXA_NR_BUILTIN_GPIO + offset) and PXA GPIOs. The
 * charge-enable line (CHRG_ON) is active-low. Offline charging while the CPU
 * sleeps is left to the SCOOP suspend registers, so only the awake path is
 * implemented here.
 *
 * No device tree node is bound: this file creates the "sharpsl-pm" platform
 * device, with its machine info as platform data, for sharpsl_pm.c.
 */

#include <linux/kernel.h>
#include <linux/platform_device.h>
#include <linux/gpio/legacy.h>

#include "sharpsl_pm.h"
#include "spitz.h"

#define SHARPSL_CHARGE_ON_VOLT         0x99  /* ~2.9V */
#define SHARPSL_CHARGE_ON_TEMP         0xe0
#define SHARPSL_CHARGE_ON_ACIN_HIGH    0x9b  /* ~6V  */
#define SHARPSL_CHARGE_ON_ACIN_LOW     0x34  /* ~2V  */
#define SHARPSL_FATAL_ACIN_VOLT        182   /* ~3.45V */
#define SHARPSL_FATAL_NOACIN_VOLT      170   /* ~3.40V */

static void spitz_charger_init(void)
{
	/* Sense inputs */
	gpio_request(SPITZ_GPIO_AC_IN, "Charger Detection");
	gpio_direction_input(SPITZ_GPIO_AC_IN);
	gpio_request(SPITZ_GPIO_CHRG_FULL, "Battery Full");
	gpio_direction_input(SPITZ_GPIO_CHRG_FULL);
	gpio_request(SPITZ_GPIO_BAT_COVER, "Battery Cover");
	gpio_direction_input(SPITZ_GPIO_BAT_COVER);
	gpio_request(SPITZ_GPIO_FATAL_BAT, "Fatal Battery");
	gpio_direction_input(SPITZ_GPIO_FATAL_BAT);
	gpio_request(SPITZ_GPIO_ON_KEY, "Power Key");
	gpio_direction_input(SPITZ_GPIO_ON_KEY);
	gpio_request(SPITZ_GPIO_SWB, "Lid Closed");
	gpio_direction_input(SPITZ_GPIO_SWB);

	/* Control outputs, in a safe state */
	gpio_request(SPITZ_GPIO_ADC_TEMP_ON, "ADC Temp On");
	gpio_direction_output(SPITZ_GPIO_ADC_TEMP_ON, 0);
	gpio_request(SPITZ_GPIO_JK_B, "JK B");
	gpio_direction_output(SPITZ_GPIO_JK_B, 0);
	gpio_request(SPITZ_GPIO_CHRG_ON, "Charger On");
	gpio_direction_output(SPITZ_GPIO_CHRG_ON, 1);	/* 1 = charging off (active-low) */
	gpio_request(SPITZ_GPIO_JK_A, "JK A");
	gpio_direction_output(SPITZ_GPIO_JK_A, 0);
	gpio_request(SPITZ_GPIO_LED_ORANGE, "Charge LED");
	gpio_direction_output(SPITZ_GPIO_LED_ORANGE, 0);
}

static void spitz_measure_temp(int on)
{
	gpio_set_value(SPITZ_GPIO_ADC_TEMP_ON, on);
}

/* CHRG_ON is active-low. Awake charging uses JK_B = 0 */
static void spitz_charge(int on)
{
	if (on) {
		gpio_set_value(SPITZ_GPIO_JK_B, 0);
		gpio_set_value(SPITZ_GPIO_CHRG_ON, 0);
	} else {
		gpio_set_value(SPITZ_GPIO_JK_B, 0);
		gpio_set_value(SPITZ_GPIO_CHRG_ON, 1);
	}
}

static void spitz_discharge(int on)
{
	gpio_set_value(SPITZ_GPIO_JK_A, on);
}

static unsigned long spitzpm_read_devdata(int type)
{
	switch (type) {
	case SHARPSL_STATUS_ACIN:
		return !gpio_get_value(SPITZ_GPIO_AC_IN);
	case SHARPSL_STATUS_LOCK:
		return gpio_get_value(SPITZ_GPIO_BAT_COVER);
	case SHARPSL_STATUS_CHRGFULL:
		return gpio_get_value(SPITZ_GPIO_CHRG_FULL);
	case SHARPSL_STATUS_FATAL:
		return gpio_get_value(SPITZ_GPIO_FATAL_BAT);
	case SHARPSL_ACIN_VOLT:
		return sharpsl_pm_pxa_read_max1111(MAX1111_ACIN_VOLT);
	case SHARPSL_BATT_TEMP:
		return sharpsl_pm_pxa_read_max1111(MAX1111_BATT_TEMP);
	case SHARPSL_BATT_VOLT:
	default:
		return sharpsl_pm_pxa_read_max1111(MAX1111_BATT_VOLT);
	}
}

struct sharpsl_charger_machinfo spitz_pm_machinfo = {
	.init             = spitz_charger_init,
	.gpio_batlock     = SPITZ_GPIO_BAT_COVER,
	.gpio_acin        = SPITZ_GPIO_AC_IN,
	.gpio_batfull     = SPITZ_GPIO_CHRG_FULL,
	.batfull_irq      = 1,
	.gpio_fatal       = SPITZ_GPIO_FATAL_BAT,
	.gpio_power       = SPITZ_GPIO_ON_KEY,
	.gpio_lid         = SPITZ_GPIO_SWB,
	.gpio_led         = SPITZ_GPIO_LED_ORANGE,
	.discharge        = spitz_discharge,
	.charge           = spitz_charge,
	.measure_temp     = spitz_measure_temp,
	.read_devdata     = spitzpm_read_devdata,
	.charge_on_volt   = SHARPSL_CHARGE_ON_VOLT,
	.charge_on_temp   = SHARPSL_CHARGE_ON_TEMP,
	.charge_acin_high = SHARPSL_CHARGE_ON_ACIN_HIGH,
	.charge_acin_low  = SHARPSL_CHARGE_ON_ACIN_LOW,
	.fatal_acin_volt  = SHARPSL_FATAL_ACIN_VOLT,
	.fatal_noacin_volt= SHARPSL_FATAL_NOACIN_VOLT,
	.bat_levels       = 40,
	.bat_levels_noac  = sharpsl_battery_levels_noac,
	.bat_levels_acin  = sharpsl_battery_levels_acin,
	.status_high_acin = 188,
	.status_low_acin  = 178,
	.status_high_noac = 185,
	.status_low_noac  = 175,
};
EXPORT_SYMBOL_GPL(spitz_pm_machinfo);

static struct platform_device *spitzpm_device;

static int __init spitzpm_init(void)
{
	int ret;

	spitzpm_device = platform_device_alloc("sharpsl-pm", -1);
	if (!spitzpm_device)
		return -ENOMEM;

	spitzpm_device->dev.platform_data = &spitz_pm_machinfo;
	ret = platform_device_add(spitzpm_device);
	if (ret) {
		platform_device_put(spitzpm_device);
		return ret;
	}

	return 0;
}

module_init(spitzpm_init);
