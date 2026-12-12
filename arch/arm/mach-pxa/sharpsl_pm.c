// SPDX-License-Identifier: GPL-2.0-only
/*
 * Battery and Power Management code for the Sharp SL-Cxx00 series of PDAs
 *
 * Copyright (c) 2004-2005 Richard Purdie
 *
 * Based on code written by Sharp for 2.4 kernels.
 *
 * The MAX1111 is read through the hwmon driver (raw 0-255 values). The charge
 * LED is driven directly from the GPIO the machine provides. Suspend uses the
 * generic PXA27x suspend-to-RAM path: the On/Off key and the lid switch queue
 * an APM critical suspend, and offline charging while asleep is left to the
 * SCOOP suspend registers.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/apm-emulation.h>
#include <linux/timer.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/property.h>
#include <linux/suspend.h>
#include <linux/power_supply.h>
#include <linux/of.h>
#include <linux/bitops.h>
#include <linux/ktime.h>

#include "sharpsl_pm.h"
#include "pxa2xx-regs.h"

/*
 * Constants
 */
#define SHARPSL_CHARGE_FINISH_TIME             (secs_to_jiffies(10*60))
#define SHARPSL_BATCHK_TIME                    (secs_to_jiffies(15))

#define SHARPSL_CHECK_BATTERY_WAIT_TIME_TEMP   10  /* 10 msec */
#define SHARPSL_CHECK_BATTERY_WAIT_TIME_ACIN   10  /* 10 msec */
#define SHARPSL_CHARGE_WAIT_TIME               15  /* 15 msec */

/*
 * Prototypes
 */
static int sharpsl_check_battery_temp(void);
static int sharpsl_ac_check(void);
static int sharpsl_average_value(int ad);
static void sharpsl_average_clear(void);
static int get_select_val(int *val);
static void sharpsl_charge_toggle(struct work_struct *private_);
static void sharpsl_battery_thread(struct work_struct *private_);
static void spitz_ps_changed(void);

/*
 * Variables
 */
struct sharpsl_pm_status sharpsl_pm;
EXPORT_SYMBOL_GPL(sharpsl_pm);
static DECLARE_DELAYED_WORK(toggle_charger, sharpsl_charge_toggle);
static DECLARE_DELAYED_WORK(sharpsl_bat, sharpsl_battery_thread);

/* MAX1111 hwmon driver (drivers/hwmon/max1111.c) exports a raw 0-255 read. */
extern int max1111_read_channel(int channel);

/*
 * power_supply class: expose the battery and the AC adapter in
 * /sys/class/power_supply/ with uevents on change. The MAX1111 has no fuel
 * gauge, so energy_full/energy_now are derived from a design capacity read
 * from DT (sharp,spitz-battery "design-capacity-mah", default 1800 mAh) at the
 * nominal 3.7 V.
 */
#define SPITZ_BATT_NOMINAL_MV	3700
#define SPITZ_BATT_DESIGN_MAH	1800
/*
 * Raw MAX1111 0-255 -> uV, from the spitz_pm.c thresholds (0x99 ~ 2.9 V
 * battery, 0x9b ~ 6 V AC). Approximate, for display only.
 */
#define SPITZ_BATT_UV_PER_RAW	(2900000 / 153)
#define SPITZ_AC_UV_PER_RAW	(6000000 / 155)

static int spitz_batt_design_mah = SPITZ_BATT_DESIGN_MAH;
static struct power_supply *spitz_battery_psy;
static struct power_supply *spitz_ac_psy;

struct battery_thresh sharpsl_battery_levels_acin[] = {
	{ 213, 100}, { 212,  98}, { 211,  95}, { 210,  93}, { 209,  90},
	{ 208,  88}, { 207,  85}, { 206,  83}, { 205,  80}, { 204,  78},
	{ 203,  75}, { 202,  73}, { 201,  70}, { 200,  68}, { 199,  65},
	{ 198,  63}, { 197,  60}, { 196,  58}, { 195,  55}, { 194,  53},
	{ 193,  50}, { 192,  48}, { 192,  45}, { 191,  43}, { 191,  40},
	{ 190,  38}, { 190,  35}, { 189,  33}, { 188,  30}, { 187,  28},
	{ 186,  25}, { 185,  23}, { 184,  20}, { 183,  18}, { 182,  15},
	{ 181,  13}, { 180,  10}, { 179,   8}, { 178,   5}, {   0,   0},
};
EXPORT_SYMBOL_GPL(sharpsl_battery_levels_acin);

struct battery_thresh sharpsl_battery_levels_noac[] = {
	{ 213, 100}, { 212,  98}, { 211,  95}, { 210,  93}, { 209,  90},
	{ 208,  88}, { 207,  85}, { 206,  83}, { 205,  80}, { 204,  78},
	{ 203,  75}, { 202,  73}, { 201,  70}, { 200,  68}, { 199,  65},
	{ 198,  63}, { 197,  60}, { 196,  58}, { 195,  55}, { 194,  53},
	{ 193,  50}, { 192,  48}, { 191,  45}, { 190,  43}, { 189,  40},
	{ 188,  38}, { 187,  35}, { 186,  33}, { 185,  30}, { 184,  28},
	{ 183,  25}, { 182,  23}, { 181,  20}, { 180,  18}, { 179,  15},
	{ 178,  13}, { 177,  10}, { 176,   8}, { 175,   5}, {   0,   0},
};
EXPORT_SYMBOL_GPL(sharpsl_battery_levels_noac);

/*
 * Read the MAX1111 ADC. Channels are encoded 0-7 here and passed to the hwmon
 * driver as 0-3 (channel >> 1).
 */
int sharpsl_pm_pxa_read_max1111(int channel)
{
	return max1111_read_channel(channel >> 1);
}
EXPORT_SYMBOL_GPL(sharpsl_pm_pxa_read_max1111);

/*
 * Charger and sense lines. All GPIO values are logical: the device tree
 * carries the polarity (AC in and charge enable are active low).
 */
static void sharpsl_hw_charge(int on)
{
	struct sharpsl_charger_machinfo *mi = sharpsl_pm.machinfo;

	/* Awake charging uses JK_B = 0 */
	gpiod_set_value(mi->gpio_jk_b, 0);
	gpiod_set_value(mi->gpio_charge_on, !!on);
}

static void sharpsl_hw_measure_temp(int on)
{
	gpiod_set_value(sharpsl_pm.machinfo->gpio_temp_on, on);
}

static unsigned long sharpsl_read_devdata(int type)
{
	struct sharpsl_charger_machinfo *mi = sharpsl_pm.machinfo;

	switch (type) {
	case SHARPSL_STATUS_ACIN:
		return gpiod_get_value(mi->gpio_acin);
	case SHARPSL_STATUS_LOCK:
		return gpiod_get_value(mi->gpio_batlock);
	case SHARPSL_STATUS_CHRGFULL:
		return gpiod_get_value(mi->gpio_batfull);
	case SHARPSL_STATUS_FATAL:
		return gpiod_get_value(mi->gpio_fatal);
	case SHARPSL_ACIN_VOLT:
		return sharpsl_pm_pxa_read_max1111(MAX1111_ACIN_VOLT);
	case SHARPSL_BATT_TEMP:
		return sharpsl_pm_pxa_read_max1111(MAX1111_BATT_TEMP);
	case SHARPSL_BATT_VOLT:
	default:
		return sharpsl_pm_pxa_read_max1111(MAX1111_BATT_VOLT);
	}
}

/*
 * MAX1111 temperature channel (NTC thermistor) -> tenths of a degree C.
 *
 * A higher temperature gives a lower ADC code. The table is an approximate
 * calibration, good enough for a display value. Values are interpolated
 * linearly and clamped to the end points.
 */
struct adc_to_temp_map {
	u8 adc_code;
	int temp_deci_celsius;
};
static const struct adc_to_temp_map zaurus_extended_temp_table[] = {
	{ 249, -150 },
	{ 242, -100 },
	{ 235,  -50 },
	{ 224,    0 }, /* 0.0 C - SHARPSL_CHARGE_ON_TEMP boundary */
	{ 211,   50 },
	{ 197,  100 },
	{ 182,  150 },
	{ 167,  200 },
	{ 151,  250 }, /* 25.0 C - Ambient Calibration Mark */
	{ 136,  300 },
	{ 123,  350 },
	{ 111,  400 },
	{ 100,  450 },
	{  90,  500 },
	{  80,  550 },
	{  72,  600 },
	{  64,  650 },
	{  57,  700 },
};

static int max1111_temp_to_deci_celsius(int raw)
{
	const struct adc_to_temp_map *t = zaurus_extended_temp_table;
	unsigned int n = ARRAY_SIZE(zaurus_extended_temp_table);
	unsigned int i;

	/* Colder than the top of the table: clamp to the lowest value. */
	if (raw >= t[0].adc_code)
		return t[0].temp_deci_celsius;
	/* Hotter than the bottom of the table: clamp to the highest value. */
	if (raw <= t[n - 1].adc_code)
		return t[n - 1].temp_deci_celsius;

	/* Table is descending in adc_code, ascending in temperature. */
	for (i = 0; i + 1 < n; i++) {
		if (raw < t[i].adc_code && raw >= t[i + 1].adc_code) {
			int span = t[i].adc_code - t[i + 1].adc_code;

			return t[i].temp_deci_celsius +
			       (t[i + 1].temp_deci_celsius - t[i].temp_deci_celsius) *
			       (t[i].adc_code - raw) / span;
		}
	}
	return t[n - 1].temp_deci_celsius;
}

static int get_percentage(int voltage)
{
	int i = sharpsl_pm.machinfo->bat_levels - 1;
	struct battery_thresh *thresh;

	if (sharpsl_pm.charge_mode == CHRG_ON)
		thresh = sharpsl_pm.machinfo->bat_levels_acin;
	else
		thresh = sharpsl_pm.machinfo->bat_levels_noac;

	while (i > 0 && (voltage > thresh[i].voltage))
		i--;

	return thresh[i].percentage;
}

static int get_apm_status(int voltage)
{
	int low_thresh, high_thresh;

	if (sharpsl_pm.charge_mode == CHRG_ON) {
		high_thresh = sharpsl_pm.machinfo->status_high_acin;
		low_thresh = sharpsl_pm.machinfo->status_low_acin;
	} else {
		high_thresh = sharpsl_pm.machinfo->status_high_noac;
		low_thresh = sharpsl_pm.machinfo->status_low_noac;
	}

	if (voltage >= high_thresh)
		return APM_BATTERY_STATUS_HIGH;
	if (voltage >= low_thresh)
		return APM_BATTERY_STATUS_LOW;
	return APM_BATTERY_STATUS_CRITICAL;
}

void sharpsl_battery_kick(void)
{
	schedule_delayed_work(&sharpsl_bat, msecs_to_jiffies(125));
}

static void sharpsl_battery_thread(struct work_struct *private_)
{
	int voltage, percent, apm_status, i;

	if (!sharpsl_pm.machinfo)
		return;

	sharpsl_pm.battstat.ac_status = (sharpsl_read_devdata(SHARPSL_STATUS_ACIN) ?
					 APM_AC_ONLINE : APM_AC_OFFLINE);

	for (i = 0; i < 5; i++) {
		voltage = sharpsl_read_devdata(SHARPSL_BATT_VOLT);
		if (voltage > 0)
			break;
	}
	if (voltage <= 0) {
		voltage = sharpsl_pm.machinfo->bat_levels_noac[0].voltage;
		dev_warn(sharpsl_pm.dev, "Warning: Cannot read main battery!\n");
	}

	voltage = sharpsl_average_value(voltage);
	apm_status = get_apm_status(voltage);
	percent = get_percentage(voltage);

	/* At low battery voltages the reading creeps back up, so ignore it */
	if ((sharpsl_pm.battstat.ac_status == APM_AC_ONLINE)
	    || (apm_status == APM_BATTERY_STATUS_HIGH)
	    || percent <= sharpsl_pm.battstat.mainbat_percent) {
		sharpsl_pm.battstat.mainbat_voltage = voltage;
		sharpsl_pm.battstat.mainbat_status = apm_status;
		sharpsl_pm.battstat.mainbat_percent = percent;
	}

	/*
	 * Battery temperature: gate the NTC, take 5 samples, convert and cache.
	 * If the max1111 has not probed yet or a read fails, keep the last good
	 * value.
	 */
	{
		int tbuf[5];
		int tval;

		for (i = 0; i < 5; i++) {
			mdelay(SHARPSL_CHECK_BATTERY_WAIT_TIME_TEMP);
			sharpsl_hw_measure_temp(1);
			mdelay(SHARPSL_CHECK_BATTERY_WAIT_TIME_TEMP);
			tbuf[i] = sharpsl_read_devdata(SHARPSL_BATT_TEMP);
			sharpsl_hw_measure_temp(0);
		}

		if (tbuf[0] != -ENODEV) {
			tval = get_select_val(tbuf);
			if (tval >= 0 && tval <= 255) {
				sharpsl_pm.battstat.mainbat_temp =
					max1111_temp_to_deci_celsius(tval);
				sharpsl_pm.battstat.mainbat_temp_valid = 1;
			}
		}
	}

	dev_dbg(sharpsl_pm.dev,
		"Battery: voltage: %d, status: %d, percentage: %d, temp: %d\n",
		voltage, sharpsl_pm.battstat.mainbat_status,
		sharpsl_pm.battstat.mainbat_percent,
		sharpsl_pm.battstat.mainbat_temp);

	/* Suspend at a critical battery level (no AC). */
	if ((sharpsl_pm.battstat.ac_status != APM_AC_ONLINE)
	     && (sharpsl_pm.battstat.mainbat_status == APM_BATTERY_STATUS_CRITICAL)
	     && !(sharpsl_pm.flags & SHARPSL_APM_QUEUED)) {
		sharpsl_pm.flags |= SHARPSL_APM_QUEUED;
		dev_err(sharpsl_pm.dev, "Fatal Off\n");
		apm_queue_event(APM_CRITICAL_SUSPEND);
	}

	/* Notify power_supply users (capacity, status, AC online) */
	spitz_ps_changed();

	schedule_delayed_work(&sharpsl_bat, SHARPSL_BATCHK_TIME);
}

void sharpsl_pm_led(int val)
{
	if (!sharpsl_pm.machinfo)
		return;

	if (val == SHARPSL_LED_ERROR) {
		dev_err(sharpsl_pm.dev, "Charging Error!\n");
	} else if (val == SHARPSL_LED_ON) {
		dev_dbg(sharpsl_pm.dev, "Charge LED On\n");
		gpiod_set_value(sharpsl_pm.machinfo->gpio_led, 1);
	} else {
		dev_dbg(sharpsl_pm.dev, "Charge LED Off\n");
		gpiod_set_value(sharpsl_pm.machinfo->gpio_led, 0);
	}
}
EXPORT_SYMBOL_GPL(sharpsl_pm_led);

static void sharpsl_charge_on(void)
{
	dev_dbg(sharpsl_pm.dev, "Turning Charger On\n");

	sharpsl_pm.full_count = 0;
	sharpsl_pm.charge_mode = CHRG_ON;
	schedule_delayed_work(&toggle_charger, msecs_to_jiffies(250));
	schedule_delayed_work(&sharpsl_bat, msecs_to_jiffies(500));
}

static void sharpsl_charge_off(void)
{
	dev_dbg(sharpsl_pm.dev, "Turning Charger Off\n");

	sharpsl_hw_charge(0);
	sharpsl_pm_led(SHARPSL_LED_OFF);
	sharpsl_pm.charge_mode = CHRG_OFF;

	schedule_delayed_work(&sharpsl_bat, 0);
}

static void sharpsl_charge_error(void)
{
	sharpsl_pm_led(SHARPSL_LED_ERROR);
	sharpsl_hw_charge(0);
	sharpsl_pm.charge_mode = CHRG_ERROR;

	/* Re-evaluate, so the power_supply status shows the error at once */
	schedule_delayed_work(&sharpsl_bat, 0);
}

static void sharpsl_charge_toggle(struct work_struct *private_)
{
	int temp_rc, ac_rc;

	dev_dbg(sharpsl_pm.dev, "Toggling Charger at time: %lx\n", jiffies);

	if (!sharpsl_read_devdata(SHARPSL_STATUS_ACIN)) {
		sharpsl_charge_off();
		return;
	}

	temp_rc = sharpsl_check_battery_temp();
	ac_rc = sharpsl_ac_check();

	/* -ENODEV: the max1111 SPI device has not probed yet. Retry until it is there */
	if (temp_rc == -ENODEV || ac_rc == -ENODEV) {
		dev_info(sharpsl_pm.dev,
			 "max1111 not ready yet, retrying charge check\n");
		schedule_delayed_work(&toggle_charger, msecs_to_jiffies(500));
		return;
	}

	if (temp_rc < 0 || ac_rc < 0) {
		sharpsl_charge_error();
		return;
	}

	sharpsl_pm_led(SHARPSL_LED_ON);
	sharpsl_hw_charge(0);
	mdelay(SHARPSL_CHARGE_WAIT_TIME);
	sharpsl_hw_charge(1);

	sharpsl_pm.charge_start_time = jiffies;
}

static void sharpsl_ac_timer(struct timer_list *unused)
{
	int acin = sharpsl_read_devdata(SHARPSL_STATUS_ACIN);

	dev_dbg(sharpsl_pm.dev, "AC Status: %d\n", acin);

	sharpsl_average_clear();
	if (acin && (sharpsl_pm.charge_mode != CHRG_ON))
		sharpsl_charge_on();
	else if (sharpsl_pm.charge_mode == CHRG_ON)
		sharpsl_charge_off();

	schedule_delayed_work(&sharpsl_bat, 0);
}

static irqreturn_t sharpsl_ac_isr(int irq, void *dev_id)
{
	/* Debounce; must be smaller than the charge-full debounce below */
	mod_timer(&sharpsl_pm.ac_timer, jiffies + msecs_to_jiffies(250));

	return IRQ_HANDLED;
}

static void sharpsl_chrg_full_timer(struct timer_list *unused)
{
	dev_dbg(sharpsl_pm.dev, "Charge Full at time: %lx\n", jiffies);

	sharpsl_pm.full_count++;

	if (!sharpsl_read_devdata(SHARPSL_STATUS_ACIN)) {
		dev_dbg(sharpsl_pm.dev, "Charge Full: AC removed - stop charging!\n");
		if (sharpsl_pm.charge_mode == CHRG_ON)
			sharpsl_charge_off();
	} else if (sharpsl_pm.full_count < 2) {
		dev_dbg(sharpsl_pm.dev, "Charge Full: Count too low\n");
		schedule_delayed_work(&toggle_charger, 0);
	} else if (time_after(jiffies, sharpsl_pm.charge_start_time + SHARPSL_CHARGE_FINISH_TIME)) {
		dev_dbg(sharpsl_pm.dev, "Charge Full: Interrupt generated too slowly - retry.\n");
		schedule_delayed_work(&toggle_charger, 0);
	} else {
		sharpsl_charge_off();
		sharpsl_pm.charge_mode = CHRG_DONE;
		dev_dbg(sharpsl_pm.dev, "Charge Full: Charging Finished\n");
	}
}

/* Charging-finished (CO) interrupt. It can fire with an AC change, so delay it */
static irqreturn_t sharpsl_chrg_full_isr(int irq, void *dev_id)
{
	if (sharpsl_pm.flags & SHARPSL_SUSPENDED)
		return IRQ_HANDLED;

	mod_timer(&sharpsl_pm.chrg_full_timer, jiffies + msecs_to_jiffies(500));

	return IRQ_HANDLED;
}

static irqreturn_t sharpsl_fatal_isr(int irq, void *dev_id)
{
	int is_fatal = 0;

	if (!sharpsl_read_devdata(SHARPSL_STATUS_LOCK)) {
		dev_err(sharpsl_pm.dev, "Battery now Unlocked! Suspending.\n");
		is_fatal = 1;
	}

	if (!sharpsl_read_devdata(SHARPSL_STATUS_FATAL)) {
		dev_err(sharpsl_pm.dev, "Fatal Batt Error! Suspending.\n");
		is_fatal = 1;
	}

	if (!(sharpsl_pm.flags & SHARPSL_APM_QUEUED) && is_fatal) {
		sharpsl_pm.flags |= SHARPSL_APM_QUEUED;
		apm_queue_event(APM_CRITICAL_SUSPEND);
	}

	return IRQ_HANDLED;
}

/*
 * On/Off key (suspend toggle). A press while awake queues a critical
 * suspend, which kapmd turns into pm_suspend(PM_SUSPEND_MEM). The same key
 * wakes the CPU from S2RAM, and that wake edge fires here right after resume.
 * sharpsl_pm_suspend() arms power_wake_pending so the first edge after a
 * sleep is swallowed and the device stays awake.
 *
 * The IRQ is taken on both edges (the press polarity is not known at probe),
 * so one physical press generates two edges. power_wake_pending only swallows
 * the first edge of a wake press, so a short debounce swallows the second
 * one. The debounce is armed per accepted edge (0 at boot) and is therefore
 * never stuck on before a sleep.
 */

/*
 * Lid-close suspend policy. The clamshell "Lid Closed" slide switch (SWB,
 * gpio 96) goes HIGH when the lid closes. A closing (rising) edge queues a
 * critical suspend. The opening edge is not taken, so opening the lid never
 * suspends again. The policy is on by default and can be turned off with the
 * sharpsl_pm.lid_suspend=0 kernel command line option, or at run time in
 * /sys/module/sharpsl_pm/parameters/lid_suspend.
 */
static int lid_suspend = 1;
module_param(lid_suspend, int, 0644);
MODULE_PARM_DESC(lid_suspend,
		 "Suspend when the clamshell lid closes (1=on, 0=off); default on");

#define SHARPSL_POWER_KEY_DEBOUNCE_MS	300
static irqreturn_t sharpsl_power_isr(int irq, void *dev_id)
{
	/* The debounce is timed with ktime_get_ns(), not jiffies */
	u64 now = ktime_get_ns();

	/* Ignore the release edge (and any bounce) that follows a press. */
	if (now < sharpsl_pm.power_key_debounce)
		return IRQ_HANDLED;
	sharpsl_pm.power_key_debounce =
		now + (u64)SHARPSL_POWER_KEY_DEBOUNCE_MS * 1000000ULL;

	if (sharpsl_pm.power_wake_pending) {
		sharpsl_pm.power_wake_pending = 0;
		return IRQ_HANDLED;
	}

	if (!(sharpsl_pm.flags & SHARPSL_APM_QUEUED)) {
		sharpsl_pm.flags |= SHARPSL_APM_QUEUED;
		apm_queue_event(APM_CRITICAL_SUSPEND);
	}

	return IRQ_HANDLED;
}

/*
 * Lid switch: closing the lid raises the line, which queues a critical
 * suspend. The lid is not a wake source (the power key wakes), so no wake
 * edge needs to be swallowed. A short debounce ignores hinge bounce.
 */
#define SHARPSL_LID_DEBOUNCE_MS	100
static irqreturn_t sharpsl_lid_isr(int irq, void *dev_id)
{
	u64 now = ktime_get_ns();

	if (now < sharpsl_pm.lid_debounce)
		return IRQ_HANDLED;
	sharpsl_pm.lid_debounce =
		now + (u64)SHARPSL_LID_DEBOUNCE_MS * 1000000ULL;

	if (!lid_suspend)
		return IRQ_HANDLED;

	if (!(sharpsl_pm.flags & SHARPSL_APM_QUEUED)) {
		sharpsl_pm.flags |= SHARPSL_APM_QUEUED;
		apm_queue_event(APM_CRITICAL_SUSPEND);
	}

	return IRQ_HANDLED;
}

/*
 * Maintain an average of the last 10 readings.
 */
#define SHARPSL_CNV_VALUE_NUM    10
static int sharpsl_ad_index;

static void sharpsl_average_clear(void)
{
	sharpsl_ad_index = 0;
}

static int sharpsl_average_value(int ad)
{
	int i, ad_val = 0;
	static int sharpsl_ad[SHARPSL_CNV_VALUE_NUM + 1];

	if (sharpsl_pm.battstat.mainbat_status != APM_BATTERY_STATUS_HIGH) {
		sharpsl_ad_index = 0;
		return ad;
	}

	sharpsl_ad[sharpsl_ad_index] = ad;
	sharpsl_ad_index++;
	if (sharpsl_ad_index >= SHARPSL_CNV_VALUE_NUM) {
		for (i = 0; i < (SHARPSL_CNV_VALUE_NUM - 1); i++)
			sharpsl_ad[i] = sharpsl_ad[i + 1];
		sharpsl_ad_index = SHARPSL_CNV_VALUE_NUM - 1;
	}
	for (i = 0; i < sharpsl_ad_index; i++)
		ad_val += sharpsl_ad[i];

	return ad_val / sharpsl_ad_index;
}

/*
 * Take an array of 5 integers, drop the max and min, return the average.
 */
static int get_select_val(int *val)
{
	int i, j, k, temp, sum = 0;

	temp = val[0];
	j = 0;
	for (i = 1; i < 5; i++) {
		if (temp < val[i]) {
			temp = val[i];
			j = i;
		}
	}

	temp = val[4];
	k = 4;
	for (i = 3; i >= 0; i--) {
		if (temp > val[i]) {
			temp = val[i];
			k = i;
		}
	}

	for (i = 0; i < 5; i++)
		if (i != j && i != k)
			sum += val[i];

	return sum / 3;
}

static int sharpsl_check_battery_temp(void)
{
	int val, i, buff[5];
	int adc_absent = 0;

	/* Check battery temperature. */
	for (i = 0; i < 5; i++) {
		mdelay(SHARPSL_CHECK_BATTERY_WAIT_TIME_TEMP);
		sharpsl_hw_measure_temp(1);
		mdelay(SHARPSL_CHECK_BATTERY_WAIT_TIME_TEMP);
		buff[i] = sharpsl_read_devdata(SHARPSL_BATT_TEMP);
		if (buff[i] == -ENODEV)
			adc_absent = 1;
		sharpsl_hw_measure_temp(0);
	}

	/* -ENODEV: max1111 SPI device not probed yet. Caller retries. */
	if (adc_absent)
		return -ENODEV;

	val = get_select_val(buff);

	dev_dbg(sharpsl_pm.dev, "Temperature: %d\n", val);
	if (val > sharpsl_pm.machinfo->charge_on_temp) {
		dev_warn(sharpsl_pm.dev, "Not charging: temperature out of limits.\n");
		return -1;
	}

	return 0;
}

static int sharpsl_ac_check(void)
{
	int temp, i, buff[5];
	int adc_absent = 0;

	for (i = 0; i < 5; i++) {
		buff[i] = sharpsl_read_devdata(SHARPSL_ACIN_VOLT);
		if (buff[i] == -ENODEV)
			adc_absent = 1;
		mdelay(SHARPSL_CHECK_BATTERY_WAIT_TIME_ACIN);
	}

	/* -ENODEV: max1111 SPI device not probed yet. Caller retries. */
	if (adc_absent)
		return -ENODEV;

	temp = get_select_val(buff);
	dev_dbg(sharpsl_pm.dev, "AC Voltage: %d\n", temp);

	if ((temp > sharpsl_pm.machinfo->charge_acin_high) ||
	    (temp < sharpsl_pm.machinfo->charge_acin_low)) {
		dev_err(sharpsl_pm.dev, "Error: AC check failed: voltage %d.\n", temp);
		return -1;
	}

	return 0;
}

static ssize_t battery_percentage_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%d\n", sharpsl_pm.battstat.mainbat_percent);
}

static ssize_t battery_voltage_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%d\n", sharpsl_pm.battstat.mainbat_voltage);
}

static const struct device_attribute battery_percentage_attr =
	__ATTR(battery_percentage, 0444, battery_percentage_show, NULL);

static const struct device_attribute battery_voltage_attr =
	__ATTR(battery_voltage, 0444, battery_voltage_show, NULL);

extern void (*apm_get_power_status)(struct apm_power_info *);

static void sharpsl_apm_get_power_status(struct apm_power_info *info)
{
	info->ac_line_status = sharpsl_pm.battstat.ac_status;

	if (sharpsl_pm.charge_mode == CHRG_ON)
		info->battery_status = APM_BATTERY_STATUS_CHARGING;
	else
		info->battery_status = sharpsl_pm.battstat.mainbat_status;

	info->battery_flag = (1 << info->battery_status);
	info->battery_life = sharpsl_pm.battstat.mainbat_percent;
}

#ifdef CONFIG_PM
static int sharpsl_pm_suspend(struct device *dev)
{
	sharpsl_pm.flags |= SHARPSL_SUSPENDED;
	/* Arm the wake-edge flag: the key press that wakes us must not suspend again */
	sharpsl_pm.power_wake_pending = 1;
	flush_delayed_work(&toggle_charger);
	/*
	 * Do not run the battery work now: the max1111 SPI device is already
	 * suspended and every read fails. Resume schedules it again.
	 */
	cancel_delayed_work_sync(&sharpsl_bat);

	return 0;
}

static int sharpsl_pm_resume(struct device *dev)
{
	/*
	 * power_wake_pending is cleared by the power key ISR when it swallows
	 * the wake edge, not here.
	 */
	sharpsl_average_clear();
	sharpsl_pm.flags &= ~SHARPSL_APM_QUEUED;
	sharpsl_pm.flags &= ~SHARPSL_SUSPENDED;

	return 0;
}

/*
 * Re-evaluate the charge state once every device is awake again. The battery
 * work reads the MAX1111, whose SPI controller resumes after this device.
 */
static void sharpsl_pm_complete(struct device *dev)
{
	schedule_delayed_work(&sharpsl_bat, 0);
}

static const struct dev_pm_ops sharpsl_pm_devops = {
	.suspend = sharpsl_pm_suspend,
	.resume  = sharpsl_pm_resume,
	.complete = sharpsl_pm_complete,
};
#endif

/* Emit a power_supply change uevent on both supplies. Called from the battery work only. */
static void spitz_ps_changed(void)
{
	if (!IS_ERR_OR_NULL(spitz_battery_psy))
		power_supply_changed(spitz_battery_psy);
	if (!IS_ERR_OR_NULL(spitz_ac_psy))
		power_supply_changed(spitz_ac_psy);
}

static int spitz_battery_get_property(struct power_supply *psy,
				      enum power_supply_property psp,
				      union power_supply_propval *val)
{
	int raw;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		switch (sharpsl_pm.charge_mode) {
		case CHRG_ON:
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
			break;
		case CHRG_DONE:
			val->intval = POWER_SUPPLY_STATUS_FULL;
			break;
		case CHRG_ERROR:
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
			break;
		default:
			val->intval = sharpsl_read_devdata(SHARPSL_STATUS_ACIN) ?
					POWER_SUPPLY_STATUS_FULL :
					POWER_SUPPLY_STATUS_DISCHARGING;
		}
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = !!sharpsl_read_devdata(SHARPSL_STATUS_LOCK);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = (sharpsl_read_devdata(SHARPSL_STATUS_LOCK) &&
			       sharpsl_read_devdata(SHARPSL_STATUS_FATAL)) ?
				POWER_SUPPLY_HEALTH_GOOD :
				POWER_SUPPLY_HEALTH_NO_BATTERY;
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = !!sharpsl_read_devdata(SHARPSL_STATUS_ACIN);
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = sharpsl_pm.battstat.mainbat_percent;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		raw = sharpsl_pm.battstat.mainbat_voltage;
		if (raw < 0)
			raw = 0;
		val->intval = raw * SPITZ_BATT_UV_PER_RAW;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		val->intval = spitz_batt_design_mah * SPITZ_BATT_NOMINAL_MV;
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		val->intval = spitz_batt_design_mah * SPITZ_BATT_NOMINAL_MV *
			      sharpsl_pm.battstat.mainbat_percent / 100;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		if (!sharpsl_pm.battstat.mainbat_temp_valid)
			return -ENODATA;
		val->intval = sharpsl_pm.battstat.mainbat_temp;
		break;
	case POWER_SUPPLY_PROP_TYPE:
		val->intval = POWER_SUPPLY_TYPE_BATTERY;
		break;
	default:
		return -EOPNOTSUPP;
	}
	return 0;
}

static const enum power_supply_property spitz_battery_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_TYPE,
};

static struct power_supply_desc spitz_battery_desc = {
	.name		= "battery",
	.type		= POWER_SUPPLY_TYPE_BATTERY,
	.get_property	= spitz_battery_get_property,
	.properties	= spitz_battery_props,
	.num_properties = ARRAY_SIZE(spitz_battery_props),
};

static int spitz_ac_get_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 union power_supply_propval *val)
{
	int raw;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = !!sharpsl_read_devdata(SHARPSL_STATUS_ACIN);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		raw = sharpsl_read_devdata(SHARPSL_ACIN_VOLT);
		if (raw < 0)
			raw = 0;
		val->intval = raw * SPITZ_AC_UV_PER_RAW;
		break;
	case POWER_SUPPLY_PROP_TYPE:
		val->intval = POWER_SUPPLY_TYPE_MAINS;
		break;
	default:
		return -EOPNOTSUPP;
	}
	return 0;
}

static const enum power_supply_property spitz_ac_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_TYPE,
};

static struct power_supply_desc spitz_ac_desc = {
	.name		= "AC",
	.type		= POWER_SUPPLY_TYPE_MAINS,
	.get_property	= spitz_ac_get_property,
	.properties	= spitz_ac_props,
	.num_properties = ARRAY_SIZE(spitz_ac_props),
};

/* Default thresholds (raw MAX1111 readings), overridden by "sharp,*" properties */
#define SHARPSL_CHARGE_ON_VOLT		0x99	/* ~2.9V */
#define SHARPSL_CHARGE_ON_TEMP		0xe0
#define SHARPSL_CHARGE_ON_ACIN_HIGH	0x9b	/* ~6V  */
#define SHARPSL_CHARGE_ON_ACIN_LOW	0x34	/* ~2V  */
#define SHARPSL_FATAL_ACIN_VOLT		182	/* ~3.45V */
#define SHARPSL_FATAL_NOACIN_VOLT	170	/* ~3.40V */

static void sharpsl_pm_read_u32(struct device *dev, const char *prop, int *val,
				int def)
{
	u32 v;

	*val = def;
	if (!device_property_read_u32(dev, prop, &v))
		*val = v;
}

static int sharpsl_pm_parse(struct device *dev,
			    struct sharpsl_charger_machinfo *mi)
{
	/* Sense inputs */
	mi->gpio_acin = devm_gpiod_get(dev, "ac-in", GPIOD_IN);
	if (IS_ERR(mi->gpio_acin))
		return dev_err_probe(dev, PTR_ERR(mi->gpio_acin), "ac-in\n");
	mi->gpio_batfull = devm_gpiod_get(dev, "charge-full", GPIOD_IN);
	if (IS_ERR(mi->gpio_batfull))
		return dev_err_probe(dev, PTR_ERR(mi->gpio_batfull), "charge-full\n");
	mi->gpio_batlock = devm_gpiod_get(dev, "battery-cover", GPIOD_IN);
	if (IS_ERR(mi->gpio_batlock))
		return dev_err_probe(dev, PTR_ERR(mi->gpio_batlock), "battery-cover\n");
	mi->gpio_fatal = devm_gpiod_get(dev, "fatal-battery", GPIOD_IN);
	if (IS_ERR(mi->gpio_fatal))
		return dev_err_probe(dev, PTR_ERR(mi->gpio_fatal), "fatal-battery\n");
	mi->gpio_power = devm_gpiod_get_optional(dev, "power-key", GPIOD_IN);
	if (IS_ERR(mi->gpio_power))
		return dev_err_probe(dev, PTR_ERR(mi->gpio_power), "power-key\n");
	mi->gpio_lid = devm_gpiod_get_optional(dev, "lid", GPIOD_IN);
	if (IS_ERR(mi->gpio_lid))
		return dev_err_probe(dev, PTR_ERR(mi->gpio_lid), "lid\n");

	/* Control outputs, in a safe state (charger off, LED off) */
	mi->gpio_temp_on = devm_gpiod_get(dev, "adc-temp-on", GPIOD_OUT_LOW);
	if (IS_ERR(mi->gpio_temp_on))
		return dev_err_probe(dev, PTR_ERR(mi->gpio_temp_on), "adc-temp-on\n");
	mi->gpio_jk_b = devm_gpiod_get(dev, "jk-b", GPIOD_OUT_LOW);
	if (IS_ERR(mi->gpio_jk_b))
		return dev_err_probe(dev, PTR_ERR(mi->gpio_jk_b), "jk-b\n");
	mi->gpio_charge_on = devm_gpiod_get(dev, "charge-on", GPIOD_OUT_LOW);
	if (IS_ERR(mi->gpio_charge_on))
		return dev_err_probe(dev, PTR_ERR(mi->gpio_charge_on), "charge-on\n");
	mi->gpio_jk_a = devm_gpiod_get(dev, "jk-a", GPIOD_OUT_LOW);
	if (IS_ERR(mi->gpio_jk_a))
		return dev_err_probe(dev, PTR_ERR(mi->gpio_jk_a), "jk-a\n");
	mi->gpio_led = devm_gpiod_get(dev, "charge-led", GPIOD_OUT_LOW);
	if (IS_ERR(mi->gpio_led))
		return dev_err_probe(dev, PTR_ERR(mi->gpio_led), "charge-led\n");

	sharpsl_pm_read_u32(dev, "sharp,charge-on-volt", &mi->charge_on_volt,
			    SHARPSL_CHARGE_ON_VOLT);
	sharpsl_pm_read_u32(dev, "sharp,charge-on-temp", &mi->charge_on_temp,
			    SHARPSL_CHARGE_ON_TEMP);
	sharpsl_pm_read_u32(dev, "sharp,charge-acin-high", &mi->charge_acin_high,
			    SHARPSL_CHARGE_ON_ACIN_HIGH);
	sharpsl_pm_read_u32(dev, "sharp,charge-acin-low", &mi->charge_acin_low,
			    SHARPSL_CHARGE_ON_ACIN_LOW);
	sharpsl_pm_read_u32(dev, "sharp,fatal-acin-volt", &mi->fatal_acin_volt,
			    SHARPSL_FATAL_ACIN_VOLT);
	sharpsl_pm_read_u32(dev, "sharp,fatal-noacin-volt", &mi->fatal_noacin_volt,
			    SHARPSL_FATAL_NOACIN_VOLT);
	sharpsl_pm_read_u32(dev, "sharp,status-high-acin", &mi->status_high_acin, 188);
	sharpsl_pm_read_u32(dev, "sharp,status-low-acin", &mi->status_low_acin, 178);
	sharpsl_pm_read_u32(dev, "sharp,status-high-noac", &mi->status_high_noac, 185);
	sharpsl_pm_read_u32(dev, "sharp,status-low-noac", &mi->status_low_noac, 175);

	mi->bat_levels = 40;
	mi->bat_levels_noac = sharpsl_battery_levels_noac;
	mi->bat_levels_acin = sharpsl_battery_levels_acin;

	return 0;
}

static int sharpsl_pm_probe(struct platform_device *pdev)
{
	struct sharpsl_charger_machinfo *mi;
	int ret, irq;

	mi = devm_kzalloc(&pdev->dev, sizeof(*mi), GFP_KERNEL);
	if (!mi)
		return -ENOMEM;

	ret = sharpsl_pm_parse(&pdev->dev, mi);
	if (ret)
		return ret;

	sharpsl_pm.dev = &pdev->dev;
	sharpsl_pm.machinfo = mi;
	sharpsl_pm.charge_mode = CHRG_OFF;
	sharpsl_pm.flags = 0;
	sharpsl_pm.power_wake_pending = 0;
	sharpsl_pm.power_key_debounce = 0;
	sharpsl_pm.lid_debounce = 0;

	timer_setup(&sharpsl_pm.ac_timer, sharpsl_ac_timer, 0);
	timer_setup(&sharpsl_pm.chrg_full_timer, sharpsl_chrg_full_timer, 0);

	irq = gpiod_to_irq(mi->gpio_acin);
	if (request_irq(irq, sharpsl_ac_isr,
			IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
			"AC Input Detect", sharpsl_pm.dev))
		dev_err(sharpsl_pm.dev, "Could not get irq %d (AC).\n", irq);

	irq = gpiod_to_irq(mi->gpio_batlock);
	if (request_irq(irq, sharpsl_fatal_isr, IRQF_TRIGGER_FALLING,
			"Battery Cover", sharpsl_pm.dev))
		dev_err(sharpsl_pm.dev, "Could not get irq %d (cover).\n", irq);

	if (mi->gpio_power) {
		irq = gpiod_to_irq(mi->gpio_power);
		if (request_irq(irq, sharpsl_power_isr,
				IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
				"Power Key", sharpsl_pm.dev))
			dev_err(sharpsl_pm.dev, "Could not get irq %d (power key).\n", irq);
	}

	if (mi->gpio_lid) {
		/* The lid switch is active-high: a rising edge is the lid closing */
		irq = gpiod_to_irq(mi->gpio_lid);
		if (request_irq(irq, sharpsl_lid_isr,
				IRQF_TRIGGER_RISING,
				"Lid Closed", sharpsl_pm.dev))
			dev_err(sharpsl_pm.dev, "Could not get irq %d (lid).\n", irq);
	}

	irq = gpiod_to_irq(mi->gpio_fatal);
	if (request_irq(irq, sharpsl_fatal_isr, IRQF_TRIGGER_FALLING,
			"Fatal Battery", sharpsl_pm.dev))
		dev_err(sharpsl_pm.dev, "Could not get irq %d (fatal).\n", irq);

	irq = gpiod_to_irq(mi->gpio_batfull);
	if (request_irq(irq, sharpsl_chrg_full_isr, IRQF_TRIGGER_RISING,
			"CO", sharpsl_pm.dev))
		dev_err(sharpsl_pm.dev, "Could not get irq %d (CO).\n", irq);

	ret = device_create_file(&pdev->dev, &battery_percentage_attr);
	ret |= device_create_file(&pdev->dev, &battery_voltage_attr);
	if (ret != 0)
		dev_warn(&pdev->dev, "Failed to register attributes (%d)\n", ret);

	apm_get_power_status = sharpsl_apm_get_power_status;

	/* Battery design capacity, set in DT for aftermarket packs */
	device_property_read_u32(&pdev->dev, "design-capacity-mah",
				 &spitz_batt_design_mah);

	spitz_battery_psy = power_supply_register(&pdev->dev, &spitz_battery_desc,
						  NULL);
	if (IS_ERR(spitz_battery_psy))
		dev_warn(&pdev->dev, "battery power_supply register failed\n");
	spitz_ac_psy = power_supply_register(&pdev->dev, &spitz_ac_desc, NULL);
	if (IS_ERR(spitz_ac_psy))
		dev_warn(&pdev->dev, "AC power_supply register failed\n");

	/* Evaluate the charge state shortly after probe */
	mod_timer(&sharpsl_pm.ac_timer, jiffies + msecs_to_jiffies(250));

	return 0;
}

static void sharpsl_pm_remove(struct platform_device *pdev)
{
	if (!IS_ERR_OR_NULL(spitz_battery_psy)) {
		power_supply_unregister(spitz_battery_psy);
		spitz_battery_psy = NULL;
	}
	if (!IS_ERR_OR_NULL(spitz_ac_psy)) {
		power_supply_unregister(spitz_ac_psy);
		spitz_ac_psy = NULL;
	}

	device_remove_file(&pdev->dev, &battery_percentage_attr);
	device_remove_file(&pdev->dev, &battery_voltage_attr);

	if (sharpsl_pm.machinfo) {
		struct sharpsl_charger_machinfo *mi = sharpsl_pm.machinfo;

		free_irq(gpiod_to_irq(mi->gpio_acin), sharpsl_pm.dev);
		free_irq(gpiod_to_irq(mi->gpio_batlock), sharpsl_pm.dev);
		if (mi->gpio_power)
			free_irq(gpiod_to_irq(mi->gpio_power), sharpsl_pm.dev);
		if (mi->gpio_lid)
			free_irq(gpiod_to_irq(mi->gpio_lid), sharpsl_pm.dev);
		free_irq(gpiod_to_irq(mi->gpio_fatal), sharpsl_pm.dev);
		free_irq(gpiod_to_irq(mi->gpio_batfull), sharpsl_pm.dev);
	}

	apm_get_power_status = NULL;

	timer_delete_sync(&sharpsl_pm.chrg_full_timer);
	timer_delete_sync(&sharpsl_pm.ac_timer);
}

static const struct of_device_id sharpsl_pm_of_match[] = {
	{ .compatible = "sharp,spitz-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, sharpsl_pm_of_match);

static struct platform_driver sharpsl_pm_driver = {
	.probe		= sharpsl_pm_probe,
	.remove		= sharpsl_pm_remove,
	.driver		= {
		.name		= "sharpsl-pm",
		.of_match_table	= sharpsl_pm_of_match,
#ifdef CONFIG_PM
		.pm		= &sharpsl_pm_devops,
#endif
	},
};

static int __init sharpsl_pm_init(void)
{
	return platform_driver_register(&sharpsl_pm_driver);
}

late_initcall(sharpsl_pm_init);
