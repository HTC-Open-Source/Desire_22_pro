/*
 * ETA696x battery charging driver
 *
 * Copyright (C) 2013 Texas Instruments
 *
 * This package is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.

 * THIS PACKAGE IS PROVIDED ``AS IS'' AND WITHOUT ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, WITHOUT LIMITATION, THE IMPLIED
 * WARRANTIES OF MERCHANTIBILITY AND FITNESS FOR A PARTICULAR PURPOSE.
 */

#define pr_fmt(fmt)	"eta696x: %s: " fmt, __func__

#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/kernel.h>
#include <linux/sched.h>
#include <linux/kthread.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_gpio.h>
#include <linux/err.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/regulator/machine.h>
#include <linux/debugfs.h>
#include <linux/bitops.h>
#include <linux/math64.h>
#include <linux/alarmtimer.h>

#include "eta696x_reg.h"
#include "eta696x.h"

#if 1
#undef pr_info
#define pr_info pr_err
#undef dev_dbg
#define dev_dbg dev_err
#else
#undef pr_info
#define pr_info pr_err
#endif

#define USB_PSY 0
#define BMS_PSY 1

#define USB_SDP_CURRENT			500
#define USB_CDP_CURRENT			1500
#define USB_DCP_CURRENT			2400

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
#define EPP_ICL		800
extern int IS_EPP;
bool SOC_95 = false;
EXPORT_SYMBOL_GPL(SOC_95);
#endif

enum eta696x_vbus_type {
	ETA696X_VBUS_NONE = REG08_VBUS_TYPE_NONE,
	ETA696X_VBUS_USB = REG08_VBUS_TYPE_USB,
	ETA696X_VBUS_ADAPTER = REG08_VBUS_TYPE_ADAPTER,
	ETA696X_VBUS_OTG = REG08_VBUS_TYPE_OTG,
};

enum eta696x_part_no {
	ETA6963 = 0x07,
	ETA6965 = 0x07,
};

enum {
	USER		= BIT(0),
	JEITA		= BIT(1),
	BATT_FC		= BIT(2),
	BATT_PRES	= BIT(3),
};

enum wakeup_src {
	WAKEUP_SRC_MONITOR = 0,
	WAKEUP_SRC_JEITA,
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	WAKEUP_SRC_ICL_MANUAL,
#endif
	WAKEUP_SRC_MAX,
};
#if 0
static const unsigned char* vbus_stat_str[8] = {
	"No Input",
	"SDP",
	"CDP",
	"DCP",
	"NA",
	"Unknown",
	"Non-Standard",
	"OTG",
};
#else
static const unsigned char* vbus_stat_str[18] = {
	"No Input",
	"BATTERY",
	"UPS",
	"MAINS",
	"USB",
	"DCP",
	"CDP",
	"ACA",
	"TYPE_C",
	"PD",
	"PD_DRP",
	"APPLE_BRICK_ID",
	"WIRELESS",
	"HVDCP",
	"HVDCP_3",
	"HVDCP_3P5",
	"FLOAT",
};
#endif

#define WAKEUP_SRC_MASK (~(~0 << WAKEUP_SRC_MAX))
struct eta696x_wakeup_source {
	struct wakeup_source *source;
	unsigned long enabled_bitmap;
	spinlock_t ws_lock;
};

enum eta696x_charge_state {
	CHARGE_STATE_IDLE = REG08_CHRG_STAT_IDLE,
	CHARGE_STATE_PRECHG = REG08_CHRG_STAT_PRECHG,
	CHARGE_STATE_FASTCHG = REG08_CHRG_STAT_FASTCHG,
	CHARGE_STATE_CHGDONE = REG08_CHRG_STAT_CHGDONE,
};

struct eta696x_otg_regulator {
	struct regulator_desc	rdesc;
	struct regulator_dev	*rdev;
};


struct eta696x {
	struct device *dev;
	struct i2c_client *client;

	enum eta696x_part_no part_no;
	int revision;

	int gpio_ce;

	int vbus_type;

	int status;

	struct mutex data_lock;
	struct mutex i2c_rw_lock;
	struct mutex profile_change_lock;
	struct mutex charging_disable_lock;
	struct mutex irq_complete;

	struct eta696x_wakeup_source eta696x_ws;

	bool irq_waiting;
	bool irq_disabled;
	bool resume_completed;

	bool batt_present;
	bool usb_present;

	bool batt_full;

	bool charge_enabled;/* Register bit status */
	bool otg_enabled;
	bool batfet_enabled;
	bool in_hiz;
	bool dis_safety;

	bool vindpm_triggered;
	bool iindpm_triggered;

	bool in_therm_regulation;
	bool in_vsys_regulation;

	bool power_good;
	bool vbus_good;

	bool topoff_active;
	bool acov_triggered;

	/* if use software jeita in case of NTC is connected to gauge */
	bool software_jeita_supported;
	bool jeita_active;

	bool batt_hot;
	bool batt_cold;
	bool batt_warm;
	bool batt_cool;

	int batt_hot_degc;
	int batt_warm_degc;
	int batt_cool_degc;
	int batt_cold_degc;
	int hot_temp_hysteresis;
	int cold_temp_hysteresis;

	int batt_cool_ma;
	int batt_warm_ma;
	int batt_cool_mv;
	int batt_warm_mv;


	int batt_temp;

	int jeita_ma;
	int jeita_mv;

	unsigned int thermal_levels;
	unsigned int therm_lvl_sel;
	unsigned int *thermal_mitigation;

	int usb_psy_ma;
	int charge_state;
	int charging_disabled_status;

	int fault_status;

	int skip_writes;
	int skip_reads;

	struct eta696x_platform_data* platform_data;

	struct delayed_work discharge_jeita_work; /*normal no charge mode*/
	struct delayed_work charge_jeita_work; /*charge mode jeita work*/

	struct alarm jeita_alarm;

	struct dentry *debug_root;

	struct eta696x_otg_regulator otg_vreg;

	struct power_supply *usb_psy;
	struct power_supply *bms_psy;
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010) && !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	struct power_supply_desc parallel_psy_d;
	struct power_supply *parallel_psy;
#endif
#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	bool icl_manual_adjust_enable;
	int icl_manual_adjust_retry;
	unsigned long icl_manual_adjust_time;
	int icl_manual_adjust_wait;
	int icl_manual_adjust_ma;
	int icl_manual_adjust_handled_ma;
	struct delayed_work icl_manual_adjust_work;
	int  thermal_cooling_state;
	int  thermal_cooling_chg_ma;
#endif
};

static int BatteryTestStatus_enable = 0;
int CHARG_STAT = 0;
bool ETA696X_STAT = 0;
struct eta696x *this_eta;

EXPORT_SYMBOL_GPL(CHARG_STAT);
EXPORT_SYMBOL_GPL(ETA696X_STAT);

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
static int eta696x_thermal_cooling_init(struct eta696x *eta);
static int eta696x_thermal_cooling_reset(struct eta696x *eta);
#endif

static int __eta696x_read_reg(struct eta696x* eta, u8 reg, u8 *data)
{
	s32 ret;

	ret = i2c_smbus_read_byte_data(eta->client, reg);
	if (ret < 0) {
		pr_err("i2c read fail: can't read from reg 0x%02X\n", reg);
		return ret;
	}

	*data = (u8)ret;

	return 0;
}

static int __eta696x_write_reg(struct eta696x* eta, int reg, u8 val)
{
	s32 ret;

	ret = i2c_smbus_write_byte_data(eta->client, reg, val);
	if (ret < 0) {
		pr_err("i2c write fail: can't write 0x%02X to reg 0x%02X: %d\n",
				val, reg, ret);
		return ret;
	}
	return 0;
}

static int eta696x_read_byte(struct eta696x *eta, u8 *data, u8 reg)
{
	int ret;

	if (eta->skip_reads) {
		*data = 0;
		return 0;
	}

	mutex_lock(&eta->i2c_rw_lock);
	ret = __eta696x_read_reg(eta, reg, data);
	mutex_unlock(&eta->i2c_rw_lock);

	return ret;
}


static int eta696x_write_byte(struct eta696x *eta, u8 reg, u8 data)
{
	int ret;

	if (eta->skip_writes) {
		return 0;
	}

	mutex_lock(&eta->i2c_rw_lock);
	ret = __eta696x_write_reg(eta, reg, data);
	mutex_unlock(&eta->i2c_rw_lock);

	if (ret) {
		pr_err("Failed: reg=%02X, ret=%d\n", reg, ret);
	}

	return ret;
}


static int eta696x_update_bits(struct eta696x *eta, u8 reg,
				u8 mask, u8 data)
{
	int ret;
	u8 tmp;


	if (eta->skip_reads || eta->skip_writes)
		return 0;

	mutex_lock(&eta->i2c_rw_lock);
	ret = __eta696x_read_reg(eta, reg, &tmp);
	if (ret) {
		pr_err("Failed: reg=%02X, ret=%d\n", reg, ret);
		goto out;
	}

	tmp &= ~mask;
	tmp |= data & mask;

	ret = __eta696x_write_reg(eta, reg, tmp);
	if (ret) {
		pr_err("Failed: reg=%02X, ret=%d\n", reg, ret);
	}

out:
	mutex_unlock(&eta->i2c_rw_lock);
	return ret;
}
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010)
static void eta696x_stay_awake(struct eta696x_wakeup_source *source,
	enum wakeup_src wk_src)
{
	unsigned long flags;

	spin_lock_irqsave(&source->ws_lock, flags);

	if (!__test_and_set_bit(wk_src, &source->enabled_bitmap)) {
		__pm_stay_awake(source->source);
		pr_err("enabled source %s, wakeup_src %d\n",
			source->source->name, wk_src);
	}
	spin_unlock_irqrestore(&source->ws_lock, flags);
}

static void eta696x_relax(struct eta696x_wakeup_source *source,
	enum wakeup_src wk_src)
{
	unsigned long flags;

	spin_lock_irqsave(&source->ws_lock, flags);
	if (__test_and_clear_bit(wk_src, &source->enabled_bitmap) &&
		!(source->enabled_bitmap & WAKEUP_SRC_MASK)) {
		__pm_relax(source->source);
		pr_err("disabled source %s\n", source->source->name);
	}
	spin_unlock_irqrestore(&source->ws_lock, flags);

	pr_debug("relax source %s, wakeup_src %d\n",
		source->source->name, wk_src);
}
#endif

#if 0
static void wakeup_source_prepare(struct wakeup_source *ws, const char *name)
{
	if (ws) {
		memset(ws, 0, sizeof(*ws));
		ws->name = name;
	}
}
#endif

static void eta696x_wakeup_src_init(struct eta696x *eta)
{
	spin_lock_init(&eta->eta696x_ws.ws_lock);
	eta->eta696x_ws.source = wakeup_source_register(NULL, "eta696x");
//	wakeup_source_prepare(&eta->eta696x_ws.source, "eta696x");
//	wakeup_source_add(&eta->eta696x_ws.source);
}

static void eta696x_wakeup_src_deinit(struct eta696x *eta)
{
	wakeup_source_unregister(eta->eta696x_ws.source);
}

#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010) && !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
static int eta696x_enable_otg(struct eta696x *eta)
{
	u8 val = REG01_OTG_ENABLE << REG01_OTG_CONFIG_SHIFT;

	return eta696x_update_bits(eta, ETA696X_REG_01,
				REG01_OTG_CONFIG_MASK, val);

}

static int eta696x_disable_otg(struct eta696x *eta)
{
	u8 val = REG01_OTG_DISABLE << REG01_OTG_CONFIG_SHIFT;

	return eta696x_update_bits(eta, ETA696X_REG_01,
				   REG01_OTG_CONFIG_MASK, val);

}
#endif
static int eta696x_enable_charger(struct eta696x *eta)
{
	int ret;
	u8 val = REG01_CHG_ENABLE << REG01_CHG_CONFIG_SHIFT;

	ret = eta696x_update_bits(eta, ETA696X_REG_01, REG01_CHG_CONFIG_MASK, val);

	return ret;
}

static int eta696x_disable_charger(struct eta696x *eta)
{
	int ret;
	u8 val = REG01_CHG_DISABLE << REG01_CHG_CONFIG_SHIFT;

	ret = eta696x_update_bits(eta, ETA696X_REG_01, REG01_CHG_CONFIG_MASK, val);
	return ret;
}

int eta696x_set_chargecurrent(struct eta696x *eta, int curr)
{
	u8 ichg;

	if (curr < REG02_ICHG_BASE)
		curr = REG02_ICHG_BASE;

	ichg = (curr - REG02_ICHG_BASE)/REG02_ICHG_LSB;
	return eta696x_update_bits(eta, ETA696X_REG_02, REG02_ICHG_MASK,
				ichg << REG02_ICHG_SHIFT);

}

int eta696x_set_term_current(struct eta696x *eta, int curr)
{
	u8 iterm;

	if (curr < REG03_ITERM_BASE)
		curr = REG03_ITERM_BASE;

	iterm = (curr - REG03_ITERM_BASE) / REG03_ITERM_LSB;

	return eta696x_update_bits(eta, ETA696X_REG_03, REG03_ITERM_MASK,
				iterm << REG03_ITERM_SHIFT);
}


int eta696x_set_prechg_current(struct eta696x *eta, int curr)
{
	u8 iprechg;

	if (curr < REG03_IPRECHG_BASE)
		curr = REG03_IPRECHG_BASE;

	iprechg = (curr - REG03_IPRECHG_BASE) / REG03_IPRECHG_LSB;

	return eta696x_update_bits(eta, ETA696X_REG_03, REG03_IPRECHG_MASK,
				iprechg << REG03_IPRECHG_SHIFT);
}

int eta696x_set_chargevolt(struct eta696x *eta, int volt)
{
	u8 val;

	if (volt < REG04_VREG_BASE)
		volt = REG04_VREG_BASE;

	val = (volt - REG04_VREG_BASE)/REG04_VREG_LSB;
	return eta696x_update_bits(eta, ETA696X_REG_04, REG04_VREG_MASK,
				val << REG04_VREG_SHIFT);
}


int eta696x_set_input_volt_limit(struct eta696x *eta, int volt)
{
	u8 val;

	if (volt < REG06_VINDPM_BASE)
		volt = REG06_VINDPM_BASE;

	val = (volt - REG06_VINDPM_BASE) / REG06_VINDPM_LSB;
	return eta696x_update_bits(eta, ETA696X_REG_06, REG06_VINDPM_MASK,
				val << REG06_VINDPM_SHIFT);
}

int eta696x_set_input_current_limit(struct eta696x *eta, int curr)
{
	u8 val;

	if (curr < REG00_IINLIM_BASE)
		curr = REG00_IINLIM_BASE;

	val = (curr - REG00_IINLIM_BASE) / REG00_IINLIM_LSB;
	return eta696x_update_bits(eta, ETA696X_REG_00, REG00_IINLIM_MASK,
				val << REG00_IINLIM_SHIFT);
}

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
static int eta696x_get_input_current_limit(struct eta696x *eta, int *curr)
{
	int ret;
	u8 val;

	ret=eta696x_read_byte(eta, &val, ETA696X_REG_00);
	if (ret){
		pr_err("read failed: reg=%03X, rc=%d\n", ETA696X_REG_00, ret);
		return ret;
	}
	val&=REG00_IINLIM_MASK;
	*curr=REG00_IINLIM_BASE+REG00_IINLIM_LSB*val;

	return 0;
}
#endif

int eta696x_set_watchdog_timer(struct eta696x *eta, u8 timeout)
{
	u8 temp;

	temp = (u8)(((timeout - REG05_WDT_BASE) / REG05_WDT_LSB) << REG05_WDT_SHIFT);

	return eta696x_update_bits(eta, ETA696X_REG_05, REG05_WDT_MASK, temp);
}
EXPORT_SYMBOL_GPL(eta696x_set_watchdog_timer);

int eta696x_disable_watchdog_timer(struct eta696x *eta)
{
	u8 val = REG05_WDT_DISABLE << REG05_WDT_SHIFT;

	return eta696x_update_bits(eta, ETA696X_REG_05, REG05_WDT_MASK, val);
}
EXPORT_SYMBOL_GPL(eta696x_disable_watchdog_timer);

int eta696x_reset_watchdog_timer(struct eta696x *eta)
{
	u8 val = REG01_WDT_RESET << REG01_WDT_RESET_SHIFT;

	return eta696x_update_bits(eta, ETA696X_REG_01, REG01_WDT_RESET_MASK, val);
}
EXPORT_SYMBOL_GPL(eta696x_reset_watchdog_timer);

int eta696x_reset_chip(struct eta696x *eta)
{
	int ret;
	u8 val = REG0B_REG_RESET << REG0B_REG_RESET_SHIFT;

	ret = eta696x_update_bits(eta, ETA696X_REG_0B, REG0B_REG_RESET_MASK, val);
	return ret;
}
EXPORT_SYMBOL_GPL(eta696x_reset_chip);

int eta696x_enter_hiz_mode(struct eta696x *eta)
{
	u8 val = REG00_HIZ_ENABLE << REG00_ENHIZ_SHIFT;

	return eta696x_update_bits(eta, ETA696X_REG_00, REG00_ENHIZ_MASK, val);

}
EXPORT_SYMBOL_GPL(eta696x_enter_hiz_mode);

int eta696x_exit_hiz_mode(struct eta696x *eta)
{

	u8 val = REG00_HIZ_DISABLE << REG00_ENHIZ_SHIFT;

	return eta696x_update_bits(eta, ETA696X_REG_00, REG00_ENHIZ_MASK, val);

}
EXPORT_SYMBOL_GPL(eta696x_exit_hiz_mode);

int eta696x_get_hiz_mode(struct eta696x *eta, u8 *state)
{
	u8 val;
	int ret;

	ret = eta696x_read_byte(eta, &val, ETA696X_REG_00);
	if (ret)
		return ret;
	*state = (val & REG00_ENHIZ_MASK) >> REG00_ENHIZ_SHIFT;

	return 0;
}
EXPORT_SYMBOL_GPL(eta696x_get_hiz_mode);


static int eta696x_enable_term(struct eta696x* eta, bool enable)
{
	u8 val;
	int ret;

	if (enable)
		val = REG05_TERM_ENABLE << REG05_EN_TERM_SHIFT;
	else
		val = REG05_TERM_DISABLE << REG05_EN_TERM_SHIFT;

	ret = eta696x_update_bits(eta, ETA696X_REG_05, REG05_EN_TERM_MASK, val);

	return ret;
}
EXPORT_SYMBOL_GPL(eta696x_enable_term);

int eta696x_set_boost_current(struct eta696x *eta, int curr)
{
	u8 val;

	val = REG02_BOOST_LIM_0P5A;
	if (curr == BOOSTI_1200)
		val = REG02_BOOST_LIM_1P2A;

	return eta696x_update_bits(eta, ETA696X_REG_02, REG02_BOOST_LIM_MASK,
				val << REG02_BOOST_LIM_SHIFT);
}

int eta696x_set_boost_voltage(struct eta696x *eta, int volt)
{
	u8 val;

	if (volt == BOOSTV_4850)
		val = REG06_BOOSTV_4P85V;
	else if (volt == BOOSTV_5150)
		val = REG06_BOOSTV_5P15V;
	else if (volt == BOOSTV_5300)
		val = REG06_BOOSTV_5P3V;
	else
		val = REG06_BOOSTV_5V;

	return eta696x_update_bits(eta, ETA696X_REG_06, REG06_BOOSTV_MASK,
				val << REG06_BOOSTV_SHIFT);
}

static int eta696x_set_acovp_threshold(struct eta696x *eta, int volt)
{
	u8 val;

	if (volt == VAC_OVP_14300)
		val = REG06_OVP_14P3V;
	else if (volt == VAC_OVP_10500)
		val = REG06_OVP_10P5V;
	else if (volt == VAC_OVP_6200)
		val = REG06_OVP_6P2V;
	else
		val = REG06_OVP_5P5V;

	return eta696x_update_bits(eta, ETA696X_REG_06, REG06_OVP_MASK,
				val << REG06_OVP_SHIFT);
}


static int eta696x_set_stat_ctrl(struct eta696x *eta, int ctrl)
{
	u8 val;

	val = ctrl;

	return eta696x_update_bits(eta, ETA696X_REG_00, REG00_STAT_CTRL_MASK,
				val << REG00_STAT_CTRL_SHIFT);
}


static int eta696x_set_int_mask(struct eta696x *eta, int mask)
{
	u8 val;

	val = mask;

	return eta696x_update_bits(eta, ETA696X_REG_0A, REG0A_INT_MASK_MASK,
				val << REG0A_INT_MASK_SHIFT);
}


static int eta696x_enable_batfet(struct eta696x *eta)
{
	const u8 val = REG07_BATFET_ON << REG07_BATFET_DIS_SHIFT;

	return eta696x_update_bits(eta, ETA696X_REG_07, REG07_BATFET_DIS_MASK,
				val);
}
EXPORT_SYMBOL_GPL(eta696x_enable_batfet);


static int eta696x_disable_batfet(struct eta696x *eta)
{
	const u8 val = REG07_BATFET_OFF << REG07_BATFET_DIS_SHIFT;

	return eta696x_update_bits(eta, ETA696X_REG_07, REG07_BATFET_DIS_MASK,
				val);
}
EXPORT_SYMBOL_GPL(eta696x_disable_batfet);

#if 0
static int eta696x_set_batfet_delay(struct eta696x *eta, uint8_t delay)
{
	u8 val;

	if (delay == 0)
		val = REG07_BATFET_DLY_0S;
	else
		val = REG07_BATFET_DLY_10S;

	val <<= REG07_BATFET_DLY_SHIFT;

	return eta696x_update_bits(eta, ETA696X_REG_07, REG07_BATFET_DLY_MASK,
								val);
}
EXPORT_SYMBOL_GPL(eta696x_set_batfet_delay);
#endif

static int eta696x_set_vdpm_bat_track(struct eta696x *eta)
{
	const u8 val = REG07_VDPM_BAT_TRACK_DISABLE << REG07_VDPM_BAT_TRACK_SHIFT;//REG07_VDPM_BAT_TRACK_200MV

	return eta696x_update_bits(eta, ETA696X_REG_07, REG07_VDPM_BAT_TRACK_MASK,
				val);
}
//EXPORT_SYMBOL_GPL(eta696x_set_vdpm_bat_track);

static int eta696x_enable_safety_timer(struct eta696x *eta)
{
	const u8 val = REG05_CHG_TIMER_ENABLE << REG05_EN_TIMER_SHIFT;

	return eta696x_update_bits(eta, ETA696X_REG_05, REG05_EN_TIMER_MASK,
				val);
}
//EXPORT_SYMBOL_GPL(eta696x_enable_safety_timer);


static int eta696x_disable_safety_timer(struct eta696x *eta)
{
	const u8 val = REG05_CHG_TIMER_DISABLE << REG05_EN_TIMER_SHIFT;

	return eta696x_update_bits(eta, ETA696X_REG_05, REG05_EN_TIMER_MASK,
				val);
}
//EXPORT_SYMBOL_GPL(eta696x_disable_safety_timer);

static int eta696x_charging_disable(struct eta696x *eta, int reason,
					int disable)
{
	int ret = 0;
	int disabled;

	mutex_lock(&eta->charging_disable_lock);

	disabled = eta->charging_disabled_status;

	pr_debug("reason=%d requested_disable=%d disabled_status=%d\n",
					reason, disable, disabled);

	if (disable == true)
		disabled |= reason;
	else
		disabled &= ~reason;

	if (disabled && eta->charge_enabled)
		ret = eta696x_disable_charger(eta);
	else if (!disabled && !eta->charge_enabled)
		ret = eta696x_enable_charger(eta);

	if (ret) {
		pr_err("Couldn't disable/enable charging for reason=%d ret=%d\n",
							ret, reason);
	} else {
		eta->charging_disabled_status = disabled;
		mutex_lock(&eta->data_lock);
		eta->charge_enabled = !disabled;
		mutex_unlock(&eta->data_lock);
	}
	mutex_unlock(&eta->charging_disable_lock);

	return ret;
}

#if BMS_PSY
static struct power_supply *get_bms_psy(struct eta696x *eta)
{
	if (eta->bms_psy)
		return eta->bms_psy;
	eta->bms_psy = power_supply_get_by_name("bq27542-0");
	if (!eta->bms_psy)
		pr_err("bms power supply not found\n");

	return eta->bms_psy;
}

static int eta696x_get_batt_property(struct eta696x *eta,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct power_supply *bms_psy = get_bms_psy(eta);

	int ret;

	if (!bms_psy)
		return -EINVAL;

	ret = power_supply_get_property(bms_psy, psp, val);

	return ret;
}
#endif
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010) && !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
static inline bool is_device_suspended(struct eta696x *eta);
static int eta696x_get_prop_charge_type(struct eta696x *eta)
{
	u8 val = 0;
	if (is_device_suspended(eta))
		return POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;

	eta696x_read_byte(eta, &val, ETA696X_REG_08);
	val &= REG08_CHRG_STAT_MASK;
	val >>= REG08_CHRG_STAT_SHIFT;
	switch (val) {
	case CHARGE_STATE_FASTCHG:
		return POWER_SUPPLY_CHARGE_TYPE_FAST;
	case CHARGE_STATE_PRECHG:
		return POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
	case CHARGE_STATE_CHGDONE:
	case CHARGE_STATE_IDLE:
		return POWER_SUPPLY_CHARGE_TYPE_NONE;
	default:
		return POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
	}
}

static int eta696x_get_prop_batt_present(struct eta696x *eta)
{
#if BMS_PSY
	union power_supply_propval batt_prop = {0,};
	int ret;

	ret = eta696x_get_batt_property(eta,
			POWER_SUPPLY_PROP_PRESENT, &batt_prop);
	if (!ret){
		mutex_lock(&eta->data_lock);
		eta->batt_present = batt_prop.intval;
		mutex_unlock(&eta->data_lock);
	}
	return ret;
#endif
	eta->batt_present = 1;
	return 0;
}

static int eta696x_get_prop_batt_full(struct eta696x *eta)
{
#if BMS_PSY
	union power_supply_propval batt_prop = {0,};
	int ret;

	ret = eta696x_get_batt_property(eta,
			POWER_SUPPLY_PROP_STATUS, &batt_prop);
	if (!ret) {
		mutex_lock(&eta->data_lock);
		eta->batt_full = (batt_prop.intval == POWER_SUPPLY_STATUS_FULL);
		mutex_unlock(&eta->data_lock);
	}

	return ret;
#endif

	eta->batt_full = 0;
	return 0;
}

static int eta696x_get_prop_charge_status(struct eta696x *eta)
{
	int ret;
	u8 status;
#if BMS_PSY
	union power_supply_propval batt_prop = {0,};

	ret = eta696x_get_batt_property(eta,
			POWER_SUPPLY_PROP_STATUS, &batt_prop);
	if (!ret && batt_prop.intval == POWER_SUPPLY_STATUS_FULL)
		return POWER_SUPPLY_STATUS_FULL;
#endif
	ret = eta696x_read_byte(eta, &status, ETA696X_REG_08);
	if (ret) {
		return 	POWER_SUPPLY_STATUS_UNKNOWN;
	}

	mutex_lock(&eta->data_lock);
	eta->charge_state = (status & REG08_CHRG_STAT_MASK) >> REG08_CHRG_STAT_SHIFT;
	mutex_unlock(&eta->data_lock);

	if (eta->usb_present && eta->jeita_active
			&& (eta->batt_warm || eta->batt_cool)
			&& eta->charge_state == CHARGE_STATE_CHGDONE)
		return POWER_SUPPLY_STATUS_FULL;

	switch(eta->charge_state) {
		case CHARGE_STATE_FASTCHG:
		case CHARGE_STATE_PRECHG:
			return POWER_SUPPLY_STATUS_CHARGING;
		case CHARGE_STATE_CHGDONE:
			return POWER_SUPPLY_STATUS_NOT_CHARGING;
		case CHARGE_STATE_IDLE:
			return POWER_SUPPLY_STATUS_DISCHARGING;
		default:
			return 	POWER_SUPPLY_STATUS_UNKNOWN;
	}

}

static int eta696x_get_prop_health(struct eta696x *eta)
{
	int ret;
#if BMS_PSY
	union power_supply_propval batt_prop = {0,};
#endif
	if (eta->software_jeita_supported) {
		if (eta->jeita_active) {
			if (eta->batt_hot)
				ret = POWER_SUPPLY_HEALTH_OVERHEAT;
			else if (eta->batt_warm)
				ret = POWER_SUPPLY_HEALTH_WARM;
			else if (eta->batt_cool)
				ret = POWER_SUPPLY_HEALTH_COOL;
			else if (eta->batt_cold)
				ret = POWER_SUPPLY_HEALTH_COLD;
			else
				ret = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;//panloong add for a short time
		} else {
			ret = POWER_SUPPLY_HEALTH_GOOD;
		}
	} else {/* get health status from gauge */
#if BMS_PSY
		ret = eta696x_get_batt_property(eta,
					POWER_SUPPLY_PROP_HEALTH, &batt_prop);
		if (!ret)
			ret = batt_prop.intval;
		else
#endif
			ret = POWER_SUPPLY_HEALTH_UNKNOWN;
	}
	return ret;
}


static enum power_supply_property eta696x_charger_props[] = {

	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_PRESENT,
//	POWER_SUPPLY_PROP_CHARGING_ENABLED,
	POWER_SUPPLY_PROP_INPUT_POWER_LIMIT,

	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,

	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_FULL,

	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
//	POWER_SUPPLY_PROP_SYSTEM_TEMP_LEVEL,
	POWER_SUPPLY_PROP_TEMP_AMBIENT,

	POWER_SUPPLY_PROP_TECHNOLOGY,
//	POWER_SUPPLY_PROP_RESISTANCE_ID,
};

void static runin_work(struct eta696x *eta, int batt_capacity)
{
	int rc;

	printk("%s:BatteryTestStatus_enable = %d eta->usb_present = %d \n",
			__func__,BatteryTestStatus_enable,eta->usb_present);

	if (/*!eta->usb_present || */!BatteryTestStatus_enable) {
		if (eta->in_hiz) {
			rc = eta696x_exit_hiz_mode(eta);
			if (rc) {
				dev_err(eta->dev, "Couldn't enable charge rc=%d\n", rc);
			} else {
				pr_err("Exit Hiz Successfully\n");
				eta->in_hiz = false;
			}
		}
		return;
	}

	if (batt_capacity >= 80) {
		pr_err("eta696x_get_prop_batt_capacity > 80\n");
		//rc = eta696x_charging_disable(eta, USER, true);
		if (!eta->in_hiz) {
			rc = eta696x_enter_hiz_mode(eta);
			if (rc) {
				dev_err(eta->dev, "Couldn't disenable charge rc=%d\n", rc);
			} else {
				pr_err("Enter Hiz Successfully\n");
				eta->in_hiz = true;
			}
		}
	} else if (batt_capacity < 60) {
		pr_err("eta696x_get_prop_batt_capacity < 60\n");
		//rc = eta696x_charging_disable(eta, USER, false);
		if (eta->in_hiz) {
			rc = eta696x_exit_hiz_mode(eta);
			if (rc) {
				dev_err(eta->dev, "Couldn't enable charge rc=%d\n", rc);
			} else {
				pr_err("Exit Hiz Successfully\n");
				eta->in_hiz = false;
			}
		}
	}
}

static int eta696x_update_charging_profile(struct eta696x *eta);

static int eta696x_charger_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{

	struct eta696x *eta = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = eta696x_get_prop_charge_type(eta);
		pr_err("POWER_SUPPLY_PROP_CHARGE_TYPE:%d\n", val->intval);
		break;
//	case POWER_SUPPLY_PROP_CHARGING_ENABLED:
	case POWER_SUPPLY_PROP_INPUT_POWER_LIMIT:
		val->intval = eta->charge_enabled;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = 3080;
		break;

	case POWER_SUPPLY_PROP_STATUS:
		val->intval = eta696x_get_prop_charge_status(eta);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = eta696x_get_prop_health(eta);
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
#if BMS_PSY
		eta696x_get_batt_property(eta, psp, val);
#endif
		runin_work(eta, 82);
		break;
//	case POWER_SUPPLY_PROP_SYSTEM_TEMP_LEVEL:
	case POWER_SUPPLY_PROP_TEMP_AMBIENT:
		val->intval = eta->therm_lvl_sel;
		break;
#if 1
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = eta->usb_psy_ma;
		break;
#endif
	case POWER_SUPPLY_PROP_PRESENT:
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
	case POWER_SUPPLY_PROP_TEMP:
	case POWER_SUPPLY_PROP_CHARGE_FULL:
	case POWER_SUPPLY_PROP_TECHNOLOGY:
//	case POWER_SUPPLY_PROP_RESISTANCE_ID:
#if BMS_PSY
		return eta696x_get_batt_property(eta, psp, val);
#endif
	default:
		return -EINVAL;

	}

	return 0;
}

static int eta696x_system_temp_level_set(struct eta696x *eta, int);

static int eta696x_charger_set_property(struct power_supply *psy,
				       enum power_supply_property prop,
				       const union power_supply_propval *val)
{
	struct eta696x *eta = power_supply_get_drvdata(psy);

	switch (prop) {
//	case POWER_SUPPLY_PROP_CHARGING_ENABLED:
	case POWER_SUPPLY_PROP_INPUT_POWER_LIMIT:
		eta696x_charging_disable(eta, USER, !val->intval);

		power_supply_changed(eta->parallel_psy);
#if USB_PSY
		power_supply_changed(eta->usb_psy);
#endif
		pr_info("POWER_SUPPLY_PROP_INPUT_POWER_LIMIT: %s\n",
				val->intval ? "enable" : "disable");
		break;
//	case POWER_SUPPLY_PROP_SYSTEM_TEMP_LEVEL:
	case POWER_SUPPLY_PROP_TEMP_AMBIENT:
		eta696x_system_temp_level_set(eta, val->intval);
		break;
#if 1
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		eta->usb_psy_ma = val->intval;
		eta696x_update_charging_profile(eta);
		break;
#endif
	default:
		return -EINVAL;
	}

	return 0;
}

static int eta696x_charger_is_writeable(struct power_supply *psy,
				       enum power_supply_property prop)
{
	int ret;

	switch (prop) {
//	case POWER_SUPPLY_PROP_CHARGING_ENABLED:
	case POWER_SUPPLY_PROP_INPUT_POWER_LIMIT:
//	case POWER_SUPPLY_PROP_SYSTEM_TEMP_LEVEL:
	case POWER_SUPPLY_PROP_TEMP_AMBIENT:
#if 1
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
#endif
		ret = 1;
		break;
	default:
		ret = 0;
		break;
	}
	return ret;
}
#endif

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
int (*smb1351_icl_manual_adjust_fp)(int stage, int set_ma, int reduce_ma);
EXPORT_SYMBOL_GPL(smb1351_icl_manual_adjust_fp);
static int eta696x_update_charging_profile(struct eta696x *eta);
#define ETA696X_ICL_MANUAL_ADJUST_RETRY_TIMES  1
#define ETA696X_ICL_MANUAL_ADJUST_MIN_MA  500
static int eta696x_icl_manual_adjust_post(struct eta696x *eta)
{
	mutex_lock(&eta->data_lock);
	eta->icl_manual_adjust_ma=eta->icl_manual_adjust_handled_ma;
	mutex_unlock(&eta->data_lock);
	pr_err("icl_manual_adjust_ma=%d\n",eta->icl_manual_adjust_ma);
	return eta696x_update_charging_profile(eta);
	}

static int eta696x_icl_manual_adjust_pre(struct eta696x *eta, int set_ma, int reduce_ma)
{
	int	curr_icl_ma;
	int ret;

	if(set_ma<0 || reduce_ma<0)
		return -1;

	ret=eta696x_get_input_current_limit(eta, &curr_icl_ma);
	if(ret)
		return ret;
	if(curr_icl_ma <= set_ma){
		pr_err("curr_icl_ma:%d not greater than set_ma:%d\n",curr_icl_ma,set_ma);
		return -1;
	}
	ret=eta696x_set_input_current_limit(eta,set_ma);
	if(ret){
		pr_err("ret=%d\n",ret);
	}
	pr_err("curr_icl_ma=%d,set_ma=%d\n",curr_icl_ma,set_ma);
	
	mutex_lock(&eta->data_lock);
	eta->icl_manual_adjust_ma=set_ma;
	
	if(0 == eta->icl_manual_adjust_handled_ma){
		eta->icl_manual_adjust_handled_ma=eta->platform_data->ta.ilim;
	} 
	if(curr_icl_ma > eta->icl_manual_adjust_handled_ma)
		pr_err("icl is boosted unknown\n");
	else
		eta->icl_manual_adjust_handled_ma-=reduce_ma;
	if(eta->icl_manual_adjust_handled_ma<ETA696X_ICL_MANUAL_ADJUST_MIN_MA)
		eta->icl_manual_adjust_handled_ma=ETA696X_ICL_MANUAL_ADJUST_MIN_MA;
	mutex_unlock(&eta->data_lock);
	pr_err("reduce_ma=%d,icl_manual_adjust_handled_ma=%d\n",reduce_ma,eta->icl_manual_adjust_handled_ma);

	return 0;
}

static void eta696x_icl_manual_trigger_handle(struct work_struct *work)
{
	struct eta696x *eta = container_of(work, struct eta696x, icl_manual_adjust_work.work);
	int ret;
	u8 status;

	ret = eta696x_read_byte(eta, &status, ETA696X_REG_0A);
	if (ret) {
		pr_err("read fail %d\n", ret);
	} else {
		pr_err("REG0A=%x\n", status);
		eta->vindpm_triggered = !!(status & REG0A_VINDPM_STAT_MASK);
		if(eta->vindpm_triggered){
			int wait;
			pr_err("VINDPM remains\n");
			mutex_lock(&eta->data_lock);
			wait=eta->icl_manual_adjust_wait;
			if(eta->icl_manual_adjust_wait>0)
				eta->icl_manual_adjust_wait--;
			mutex_unlock(&eta->data_lock);
			if(wait>0) {
				schedule_delayed_work(&eta->icl_manual_adjust_work, 60*HZ);
				return ;
			}
		}
	}

	eta696x_icl_manual_adjust_post(eta);
	if(smb1351_icl_manual_adjust_fp)
		smb1351_icl_manual_adjust_fp(1,0,0);

	mutex_lock(&eta->data_lock);
	eta->icl_manual_adjust_time=jiffies;
	mutex_unlock(&eta->data_lock);

	eta696x_relax(&eta->eta696x_ws, WAKEUP_SRC_ICL_MANUAL);
}

static int eta696x_icl_manual_trigger(struct eta696x *eta)
{
	int ret,smb1351_ret;
	int retry;

	if(!eta->icl_manual_adjust_enable)
		return 0;

	mutex_lock(&eta->data_lock);
	if(eta->icl_manual_adjust_retry>0 && eta->icl_manual_adjust_time && time_is_after_jiffies(eta->icl_manual_adjust_time + 120 * HZ)) {
		eta->icl_manual_adjust_retry--;
	} else {
		eta->icl_manual_adjust_retry=ETA696X_ICL_MANUAL_ADJUST_RETRY_TIMES;
		eta->icl_manual_adjust_time=0;
	}
	retry = eta->icl_manual_adjust_retry;
	mutex_unlock(&eta->data_lock);
	pr_err("%d\n", retry);

	ret=eta696x_icl_manual_adjust_pre(eta, 100, retry>0?0:250);
	if(smb1351_icl_manual_adjust_fp)
		smb1351_ret=smb1351_icl_manual_adjust_fp(0, 500, retry>0?0:250);
	if(ret && smb1351_ret)
		return -1;
	
	mutex_lock(&eta->data_lock);
	eta->icl_manual_adjust_wait=10;
	mutex_unlock(&eta->data_lock);
	eta696x_stay_awake(&eta->eta696x_ws, WAKEUP_SRC_ICL_MANUAL);
	cancel_delayed_work_sync(&eta->icl_manual_adjust_work);
	schedule_delayed_work(&eta->icl_manual_adjust_work, 20*HZ);

	return 0;
}

static int eta696x_icl_manual_adjust_init(struct eta696x *eta)
{
	pr_err("\n");

	disable_irq(eta-> client->irq);
	INIT_DELAYED_WORK(&eta->icl_manual_adjust_work, eta696x_icl_manual_trigger_handle);
	mutex_lock(&eta->data_lock);
	eta->icl_manual_adjust_retry=ETA696X_ICL_MANUAL_ADJUST_RETRY_TIMES;
	eta->icl_manual_adjust_time=0;
	eta->icl_manual_adjust_wait=0;
	eta->icl_manual_adjust_ma=0;
	eta->icl_manual_adjust_handled_ma=0;
	mutex_unlock(&eta->data_lock);

	eta->icl_manual_adjust_enable=1;

	return 0;
}

static int eta696x_icl_manual_adjust_deinit(struct eta696x *eta)
{
	pr_err("\n");

	eta->icl_manual_adjust_enable=0;

	disable_irq(eta-> client->irq);
	cancel_delayed_work_sync(&eta->icl_manual_adjust_work);
	eta696x_relax(&eta->eta696x_ws, WAKEUP_SRC_ICL_MANUAL);
	mutex_lock(&eta->data_lock);
	eta->icl_manual_adjust_retry=ETA696X_ICL_MANUAL_ADJUST_RETRY_TIMES;
	eta->icl_manual_adjust_time=0;
	eta->icl_manual_adjust_wait=0;
	eta->icl_manual_adjust_ma=0;
	eta->icl_manual_adjust_handled_ma=0;
	mutex_unlock(&eta->data_lock);

	return 0;
}

static int eta696x_icl_manual_adjust_start(struct eta696x *eta)
{
	if(!eta->icl_manual_adjust_enable)
		return 0;

	pr_debug("\n");

	cancel_delayed_work_sync(&eta->icl_manual_adjust_work);
	eta696x_relax(&eta->eta696x_ws, WAKEUP_SRC_ICL_MANUAL);
	mutex_lock(&eta->data_lock);
	eta->icl_manual_adjust_retry=ETA696X_ICL_MANUAL_ADJUST_RETRY_TIMES;
	eta->icl_manual_adjust_time=0;
	eta->icl_manual_adjust_wait=0;
	eta->icl_manual_adjust_ma=0;
	eta->icl_manual_adjust_handled_ma=0;
	mutex_unlock(&eta->data_lock);
	enable_irq(eta->client->irq);

	return 0;
}

static int eta696x_icl_manual_adjust_stop(struct eta696x *eta)
{
	pr_debug("\n");

	disable_irq(eta-> client->irq);
	cancel_delayed_work_sync(&eta->icl_manual_adjust_work);
	eta696x_relax(&eta->eta696x_ws, WAKEUP_SRC_ICL_MANUAL);
	mutex_lock(&eta->data_lock);
	eta->icl_manual_adjust_retry=ETA696X_ICL_MANUAL_ADJUST_RETRY_TIMES;
	eta->icl_manual_adjust_time=0;
	eta->icl_manual_adjust_wait=0;
	eta->icl_manual_adjust_ma=0;
	eta->icl_manual_adjust_handled_ma=0;
	mutex_unlock(&eta->data_lock);

	return 0;
}
#endif

static int eta696x_update_charging_profile(struct eta696x *eta)
{
	int ret = 0;
	int chg_ma = 0;
	int chg_mv = 0;
	int icl = 0;
	int therm_ma = 0;
//	u8 val = 2;

	if (!eta->usb_present)
		return 0;

#if USB_PSY //get usb charger type
	union power_supply_propval prop = {0,};

	if (!eta->usb_present)
		return 0;

	ret = power_supply_get_property(eta->usb_psy,
				POWER_SUPPLY_PROP_TYPE, &prop);

	if (ret < 0) {
		pr_err("couldn't read USB TYPE property, ret=%d\n", ret);
		return ret;
	}
	pr_info("charge type = %d\n", prop.intval);
#endif
	//eta696x_read_byte(eta, &val, ETA696X_REG_08);
	//val &= REG08_VBUS_STAT_MASK;
	//val >>= REG08_VBUS_STAT_SHIFT;

	pr_err("charge type = %s\n", vbus_stat_str[CHARG_STAT]);

	mutex_lock(&eta->profile_change_lock);
	if (CHARG_STAT) {
		//jeta is work
		if (eta->jeita_active) {
			chg_ma = eta->jeita_ma;
			chg_mv = eta->jeita_mv;
		} else {
			//if (val == 3 || val == 2) {
			if (CHARG_STAT == POWER_SUPPLY_TYPE_USB_DCP ||
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
                           CHARG_STAT == POWER_SUPPLY_TYPE_WIRELESS ||
#endif
			    CHARG_STAT == POWER_SUPPLY_TYPE_USB_CDP ||
			    CHARG_STAT == POWER_SUPPLY_TYPE_USB_HVDCP) {
				chg_ma = eta->platform_data->ta.ichg;
				chg_mv = eta->platform_data->ta.vreg;
			}
			else {
				chg_ma = eta->platform_data->usb.ichg;
				chg_mv = eta->platform_data->usb.vreg;
			}
#if USB_PSY //set charger current by usb type
			if (prop.intval == POWER_SUPPLY_TYPE_USB_DCP
				|| prop.intval == POWER_SUPPLY_TYPE_USB_CDP) {
				chg_ma = eta->platform_data->ta.ichg;
				chg_mv = eta->platform_data->ta.vreg;
			} else {
				chg_ma = eta->platform_data->usb.ichg;
				chg_mv = eta->platform_data->usb.vreg;
			}
#endif
		}
	/*icl = eta->usb_psy_ma;
	if (eta->usb_psy_ma < chg_ma) {
		chg_ma = eta->usb_psy_ma;*/
	}
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	if(CHARG_STAT == POWER_SUPPLY_TYPE_USB_DCP || CHARG_STAT == POWER_SUPPLY_TYPE_USB_HVDCP)
		icl = eta->platform_data->ta.ilim;
	else
#endif
	if (eta->usb_psy_ma) {
		icl = eta->usb_psy_ma;
		if (eta->usb_psy_ma < chg_ma) {
			chg_ma = eta->usb_psy_ma;
		}
	}
	else icl = chg_ma;

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	if (CHARG_STAT == POWER_SUPPLY_TYPE_WIRELESS && IS_EPP) {
		icl = (!SOC_95 ? EPP_ICL : EPP_ICL / 2);
		chg_ma = (!SOC_95 ? 1400 : 480);
	}

	if(eta->thermal_cooling_state)
		if(eta->thermal_cooling_chg_ma<chg_ma) 
			chg_ma=eta->thermal_cooling_chg_ma;

	if(eta->icl_manual_adjust_ma) {
		if(eta->icl_manual_adjust_ma<icl) 
			icl=eta->icl_manual_adjust_ma;
	}
#endif

	if (eta->therm_lvl_sel > 0
			&& eta->therm_lvl_sel < (eta->thermal_levels - 1))
		/*
		 * consider thermal limit only when it is active and not at
		 * the highest level
		 */
		therm_ma = eta->thermal_mitigation[eta->therm_lvl_sel];
	else
		therm_ma = chg_ma;

	chg_ma = min(therm_ma, chg_ma);

	pr_err("charge volt = %d, charge curr = %d, input curr limit = %d\n",
				chg_mv, chg_ma, icl);

	ret = eta696x_set_input_current_limit(eta, icl);
	if (ret < 0)
		pr_err("couldn't set input current limit, ret=%d\n", ret);

	ret = eta696x_set_input_volt_limit(eta, eta->platform_data->ta.vlim);
	if (ret < 0)
		pr_err("couldn't set input voltage limit, ret=%d\n", ret);

	ret = eta696x_set_chargevolt(eta, chg_mv);
	if (ret < 0)
		pr_err("couldn't set charge voltage ret=%d\n", ret);

	ret = eta696x_set_chargecurrent(eta, chg_ma);
	if (ret < 0)
		pr_err("couldn't set charge current, ret=%d\n", ret);

	pr_info("eta696x set charge current = %d\n", chg_ma);

	mutex_unlock(&eta->profile_change_lock);

	return 0;
}
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010) && !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
static int eta696x_system_temp_level_set(struct eta696x *eta,
							int lvl_sel)
{
	int ret = 0;
	int prev_therm_lvl;

	pr_debug("lvl_sel=%d, eta->therm_lvl_sel = %d\n", lvl_sel, eta->therm_lvl_sel);
	if (BatteryTestStatus_enable)
		return 0;

	if (!eta->thermal_mitigation) {
		pr_err("Thermal mitigation not supported\n");
		return -EINVAL;
	}

	if (lvl_sel < 0) {
		pr_err("Unsupported level selected %d\n", lvl_sel);
		return -EINVAL;
	}

	if (lvl_sel >= eta->thermal_levels) {
		pr_err("Unsupported level selected %d forcing %d\n", lvl_sel,
				eta->thermal_levels - 1);
		lvl_sel = eta->thermal_levels - 1;
	}

	if (lvl_sel == eta->therm_lvl_sel)
		return 0;

	prev_therm_lvl = eta->therm_lvl_sel;
	eta->therm_lvl_sel = lvl_sel;

	ret = eta696x_update_charging_profile(eta);
	if (ret)
		pr_err("Couldn't set USB current ret = %d\n", ret);

	return ret;
}


static void eta696x_external_power_changed(struct power_supply *psy)
{
	struct eta696x *eta = power_supply_get_drvdata(psy);

#if USB_PSY
	union power_supply_propval prop = {0,};
	int ret, current_limit = 0;

	//get current limit from usb psy
	ret = power_supply_get_property(eta->usb_psy,
				POWER_SUPPLY_PROP_CURRENT_MAX, &prop);
	if (ret < 0)
		pr_err("could not read USB current_max property, ret=%d\n", ret);
	else
		current_limit = prop.intval / 1000;

	pr_info("current_limit = %d\n", current_limit);

	if (eta->usb_psy_ma != current_limit) {
		eta->usb_psy_ma = current_limit;
		eta696x_update_charging_profile(eta);
	}

	//get usb online status from usb psy
	ret = power_supply_get_property(eta->usb_psy,
				POWER_SUPPLY_PROP_ONLINE, &prop);
	if (ret < 0)
		pr_err("could not read USB ONLINE property, ret=%d\n", ret);
	else
		pr_info("usb online status =%d\n", prop.intval);

	ret = 0;
#if 0
	eta696x_get_prop_charge_status(eta);
	if (eta->usb_present// && eta->charge_state != CHARGE_STATE_IDLE*//* && eta->charge_enabled !eta->charging_disabled_status
				//&& eta->usb_psy_ma != 0) {
		if (prop.intval == 0){
			pr_err("set usb online\n");
			ret = power_supply_set_online(eta->usb_psy, true);
		}
	} else {
		if (prop.intval == 1) {
			pr_err("set usb offline\n");
			ret = power_supply_set_online(eta->usb_psy, false);
		}
	}

	if (ret < 0)
		pr_info("could not set usb online state, ret=%d\n", ret);
#endif //set usb online status
#endif //USB_PSY

	eta696x_update_charging_profile(eta);

	pr_info("eta696x_update_charging_profile  work\n");
	eta696x_get_prop_charge_status(eta);
}


static int eta696x_psy_register(struct eta696x *eta)
{
	struct power_supply_config parallel_psy_cfg = {};
	int ret;

	eta->parallel_psy_d.name = "parallel";
	eta->parallel_psy_d.type = POWER_SUPPLY_TYPE_BATTERY;
	eta->parallel_psy_d.properties = eta696x_charger_props;
	eta->parallel_psy_d.num_properties = ARRAY_SIZE(eta696x_charger_props);
	eta->parallel_psy_d.get_property = eta696x_charger_get_property;
	eta->parallel_psy_d.set_property = eta696x_charger_set_property;
	eta->parallel_psy_d.external_power_changed = eta696x_external_power_changed;
	eta->parallel_psy_d.property_is_writeable = eta696x_charger_is_writeable;

	parallel_psy_cfg.drv_data = eta;
	parallel_psy_cfg.num_supplicants = 0;

	eta->parallel_psy = devm_power_supply_register(eta->dev,
			&eta->parallel_psy_d,
			&parallel_psy_cfg);

	if (IS_ERR(eta->parallel_psy)) {
		pr_err("Couldn't register parallel psy rc=%ld\n",
				PTR_ERR(eta->parallel_psy));
		ret = PTR_ERR(eta->parallel_psy);
		return ret;
	}


	return 0;
}

static void eta696x_psy_unregister(struct eta696x *eta)
{
	power_supply_unregister(eta->parallel_psy);
}


static int eta696x_otg_regulator_enable(struct regulator_dev *rdev)
{
	int ret;
	struct eta696x *eta = rdev_get_drvdata(rdev);

	ret = eta696x_enable_otg(eta);
	if (ret) {
		pr_err("Couldn't enable OTG mode ret=%d\n", ret);
	} else {
		eta->otg_enabled = true;
		pr_info("eta696x OTG mode Enabled!\n");
	}

	return ret;
}


static int eta696x_otg_regulator_disable(struct regulator_dev *rdev)
{
	int ret;
	struct eta696x *eta = rdev_get_drvdata(rdev);

	ret = eta696x_disable_otg(eta);
	if (ret) {
		pr_err("Couldn't disable OTG mode, ret=%d\n", ret);
	} else {
		eta->otg_enabled = false;
		pr_info("eta696x OTG mode Disabled\n");
	}

	return ret;
}


static int eta696x_otg_regulator_is_enable(struct regulator_dev *rdev)
{
	int ret;
	u8 status;
	u8 enabled;
	struct eta696x *eta = rdev_get_drvdata(rdev);

	ret = eta696x_read_byte(eta, &status, ETA696X_REG_01);
	if (ret)
		return ret;
	enabled = ((status & REG01_OTG_CONFIG_MASK) >> REG01_OTG_CONFIG_SHIFT);

	return (enabled == REG01_OTG_ENABLE) ? 1 : 0;

}


struct regulator_ops eta696x_otg_reg_ops = {
	.enable		= eta696x_otg_regulator_enable,
	.disable	= eta696x_otg_regulator_disable,
	.is_enabled = eta696x_otg_regulator_is_enable,
};

static int eta696x_regulator_init(struct eta696x *eta)
{
	int ret = 0;
	struct regulator_init_data *init_data;
	struct regulator_config cfg = {};

	init_data = of_get_regulator_init_data(eta->dev, eta->dev->of_node, &eta->otg_vreg.rdesc);
	if (!init_data) {
		dev_err(eta->dev, "Unable to allocate memory\n");
		return -ENOMEM;
	}

	if (init_data->constraints.name) {
		eta->otg_vreg.rdesc.owner = THIS_MODULE;
		eta->otg_vreg.rdesc.type = REGULATOR_VOLTAGE;
		eta->otg_vreg.rdesc.ops = &eta696x_otg_reg_ops;
		eta->otg_vreg.rdesc.name = init_data->constraints.name;
		pr_info("regualtor name = %s\n", eta->otg_vreg.rdesc.name);

		cfg.dev = eta->dev;
		cfg.init_data = init_data;
		cfg.driver_data = eta;
		cfg.of_node = eta->dev->of_node;

		init_data->constraints.valid_ops_mask
			|= REGULATOR_CHANGE_STATUS;

		eta->otg_vreg.rdev = regulator_register(
					&eta->otg_vreg.rdesc, &cfg);
		if (IS_ERR(eta->otg_vreg.rdev)) {
			ret = PTR_ERR(eta->otg_vreg.rdev);
			eta->otg_vreg.rdev = NULL;
			if (ret != -EPROBE_DEFER)
				dev_err(eta->dev,
					"OTG reg failed, rc=%d\n", ret);
		}
	}

	return ret;
}
#endif

static int eta696x_parse_jeita_dt(struct device *dev, struct eta696x* eta)
{
    struct device_node *np = dev->of_node;
	int ret;

	ret = of_property_read_u32(np,"eta696x,jeita-hot-degc",
						&eta->batt_hot_degc);
    if(ret) {
		pr_err("Failed to read eta696x,jeita-hot-degc\n");
		return ret;
	}

	ret = of_property_read_u32(np,"eta696x,jeita-warm-degc",
						&eta->batt_warm_degc);
    if(ret) {
		pr_err("Failed to read eta696x,jeita-warm-degc\n");
		return ret;
	}

	ret = of_property_read_u32(np,"eta696x,jeita-cool-degc",
						&eta->batt_cool_degc);
    if(ret) {
		pr_err("Failed to read eta696x,jeita-cool-degc\n");
		return ret;
	}
	ret = of_property_read_u32(np,"eta696x,jeita-cold-degc",
						&eta->batt_cold_degc);
    if(ret) {
		pr_err("Failed to read eta696x,jeita-cold-degc\n");
		return ret;
	}

	ret = of_property_read_u32(np,"eta696x,jeita-hot-hysteresis",
						&eta->hot_temp_hysteresis);
    if(ret) {
		pr_err("Failed to read eta696x,jeita-hot-hysteresis\n");
		return ret;
	}

	ret = of_property_read_u32(np,"eta696x,jeita-cold-hysteresis",
						&eta->cold_temp_hysteresis);
    if(ret) {
		pr_err("Failed to read eta696x,jeita-cold-hysteresis\n");
		return ret;
	}

	ret = of_property_read_u32(np,"eta696x,jeita-cool-ma",
						&eta->batt_cool_ma);
    if(ret) {
		pr_err("Failed to read eta696x,jeita-cool-ma\n");
		return ret;
	}

	ret = of_property_read_u32(np,"eta696x,jeita-cool-mv",
						&eta->batt_cool_mv);
    if(ret) {
		pr_err("Failed to read eta696x,jeita-cool-mv\n");
		return ret;
	}

	ret = of_property_read_u32(np,"eta696x,jeita-warm-ma",
						&eta->batt_warm_ma);
    if(ret) {
		pr_err("Failed to read eta696x,jeita-warm-ma\n");
		return ret;
	}

	ret = of_property_read_u32(np,"eta696x,jeita-warm-mv",
						&eta->batt_warm_mv);
    if(ret) {
		pr_err("Failed to read eta696x,jeita-warm-mv\n");
		return ret;
	}

	eta->software_jeita_supported =
		of_property_read_bool(np,"eta696x,software-jeita-supported");

	return 0;
}


static struct eta696x_platform_data* eta696x_parse_dt(struct device *dev,
							struct eta696x * eta)
{
    int ret;
    struct device_node *np = dev->of_node;
	struct eta696x_platform_data* pdata;

	pdata = devm_kzalloc(dev, sizeof(struct eta696x_platform_data),
						GFP_KERNEL);
	if (!pdata) {
		pr_err("Out of memory\n");
		return NULL;
	}

	eta->gpio_ce = of_get_named_gpio(np, "eta696x,chip-enable-gpio", 0);
	if(eta->gpio_ce < 0)
		pr_err("Failed to read node of eta696x,chip-enable-gpio\n");

#if 0
	ret = of_property_read_u32(np, "eta696x,chip-enable-gpio", &eta->gpio_ce);
    if(ret) {
		pr_err("Failed to read node of eta696x,chip-enable-gpio\n");
	}
#endif
    ret = of_property_read_u32(np,"eta696x,usb-vlim",&pdata->usb.vlim);
    if(ret) {
		pr_err("Failed to read node of eta696x,usb-vlim\n");
	}

    ret = of_property_read_u32(np,"eta696x,usb-ilim",&pdata->usb.ilim);
    if(ret) {
		pr_err("Failed to read node of eta696x,usb-ilim\n");
	}

    ret = of_property_read_u32(np,"eta696x,usb-vreg",&pdata->usb.vreg);
    if(ret) {
		pr_err("Failed to read node of eta696x,usb-vreg\n");
	}

    ret = of_property_read_u32(np,"eta696x,usb-ichg",&pdata->usb.ichg);
    if(ret) {
		pr_err("Failed to read node of eta696x,usb-ichg\n");
		pdata->usb.ichg = USB_SDP_CURRENT;
	}

    ret = of_property_read_u32(np,"eta696x,ta-vlim",&pdata->ta.vlim);
    if(ret) {
		pr_err("Failed to read node of eta696x,ta-vlim\n");
	}

    ret = of_property_read_u32(np,"eta696x,ta-ilim",&pdata->ta.ilim);
    if(ret) {
		pr_err("Failed to read node of eta696x,ta-ilim\n");
	}

    ret = of_property_read_u32(np,"eta696x,ta-vreg",&pdata->ta.vreg);
    if(ret) {
		pr_err("Failed to read node of eta696x,ta-vreg\n");
	}

    ret = of_property_read_u32(np,"eta696x,ta-ichg",&pdata->ta.ichg);
    if(ret) {
		pr_err("Failed to read node of eta696x,ta-ichg\n");
		pdata->ta.ichg = USB_DCP_CURRENT;
	}

    ret = of_property_read_u32(np,"eta696x,stat-pin-ctrl",&pdata->statctrl);
    if(ret) {
		pr_err("Failed to read node of eta696x,stat-pin-ctrl\n");
	}

    ret = of_property_read_u32(np,"eta696x,precharge-current",&pdata->iprechg);
    if(ret) {
		pr_err("Failed to read node of eta696x,precharge-current\n");
	}

    ret = of_property_read_u32(np,"eta696x,termination-current",&pdata->iterm);
    if(ret) {
		pr_err("Failed to read node of eta696x,termination-current\n");
	}

    ret = of_property_read_u32(np,"eta696x,boost-voltage",&pdata->boostv);
    if(ret) {
		pr_err("Failed to read node of eta696x,boost-voltage\n");
	}

    ret = of_property_read_u32(np,"eta696x,boost-current",&pdata->boosti);
    if(ret) {
		pr_err("Failed to read node of eta696x,boost-current\n");
	}

    ret = of_property_read_u32(np,"eta696x,vac-ovp-threshold",&pdata->vac_ovp);
    if(ret) {
		pr_err("Failed to read node of eta696x,vac-ovp-threshold\n");
	}

	if (of_find_property(np, "thermal-mitigation",
					&eta->thermal_levels)) {
		eta->thermal_mitigation = devm_kzalloc(eta->dev,
					eta->thermal_levels,
						GFP_KERNEL);

		if (eta->thermal_mitigation == NULL) {
			pr_err("thermal mitigation kzalloc() failed.\n");
		}

		eta->thermal_levels /= sizeof(int);
		ret = of_property_read_u32_array(np,
				"thermal-mitigation",
				eta->thermal_mitigation, eta->thermal_levels);
		if (ret) {
			pr_err("Couldn't read thermal limits ret = %d\n", ret);
		}
	}


    return pdata;
}


static void eta696x_init_jeita(struct eta696x *eta)
{

	eta->batt_temp = -EINVAL;

	/* set default value in case of dts read fail */
	eta->batt_hot_degc = 600;
	eta->batt_warm_degc = 450;
	eta->batt_cool_degc = 100;
	eta->batt_cold_degc = 0;

	eta->hot_temp_hysteresis = 50;
	eta->cold_temp_hysteresis = 50;

	eta->batt_cool_ma = 400;
	eta->batt_cool_mv = 4100;
	eta->batt_warm_ma = 400;
	eta->batt_warm_mv = 4100;

	eta->software_jeita_supported = true;

	/* DTS setting will overwrite above default value */

	eta696x_parse_jeita_dt(&eta->client->dev, eta);
}

static int eta696x_init_device(struct eta696x *eta)
{
	int ret;

	eta696x_disable_watchdog_timer(eta);

	eta696x_disable_batfet(eta);
	eta696x_set_vdpm_bat_track(eta);

	ret = eta696x_set_stat_ctrl(eta, eta->platform_data->statctrl);
	if (ret)
		pr_err("Failed to set stat pin control mode, ret = %d\n",ret);

	ret = eta696x_set_prechg_current(eta, eta->platform_data->iprechg);
	if (ret)
		pr_err("Failed to set prechg current, ret = %d\n",ret);

	ret = eta696x_set_term_current(eta, eta->platform_data->iterm);
	if (ret)
		pr_err("Failed to set termination current, ret = %d\n",ret);

	ret = eta696x_set_boost_voltage(eta, eta->platform_data->boostv);
	if (ret)
		pr_err("Failed to set boost voltage, ret = %d\n",ret);

	ret = eta696x_set_boost_current(eta, eta->platform_data->boosti);
	if (ret)
		pr_err("Failed to set boost current, ret = %d\n",ret);

	ret = eta696x_set_acovp_threshold(eta, eta->platform_data->vac_ovp);
	if (ret)
		pr_err("Failed to set acovp threshold, ret = %d\n",ret);
#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	ret = eta696x_set_int_mask(eta, REG0A_IINDPM_INT_MASK | 0);
#else
	ret = eta696x_set_int_mask(eta, REG0A_IINDPM_INT_MASK | REG0A_VINDPM_INT_MASK);
#endif
	if (ret)
		pr_err("Failed to set vindpm and iindpm int mask\n");

	ret = eta696x_enable_charger(eta);
	if (ret) {
		pr_err("Failed to enable charger, ret = %d\n",ret);
	} else {
		eta->charge_enabled = true;
		pr_info("Charger Enabled Successfully!\n");
	}

	return 0;
}


static int eta696x_detect_device(struct eta696x* eta)
{
    int ret;
    u8 data;

    ret = eta696x_read_byte(eta, &data, ETA696X_REG_0B);
    if(ret == 0){
        eta->part_no = (data & REG0B_PN_MASK) >> REG0B_PN_SHIFT;
        eta->revision = (data & REG0B_DEV_REV_MASK) >> REG0B_DEV_REV_SHIFT;
    }

    return ret;
}

static void eta696x_check_jeita(struct eta696x *eta)
{
	bool last_hot, last_warm, last_cool, last_cold;
	bool chg_disabled_jeita, jeita_hot_cold;
#if BMS_PSY
	//get battery temp to charger jeta work
	int ret;
	union power_supply_propval batt_prop = {0,};
	ret = eta696x_get_batt_property(eta,
					POWER_SUPPLY_PROP_TEMP, &batt_prop);

	eta->batt_temp = batt_prop.intval;
	if (eta->batt_temp <= 0) {
		ret = eta696x_get_batt_property(eta,
				POWER_SUPPLY_PROP_VOLTAGE_NOW, &batt_prop);
		if (batt_prop.intval <= 0) {
			pr_err("%s,%d NOT real bat Just test!!", __func__, __LINE__);
			eta->batt_temp = 250;
		}
		else
			return;
	}
#endif
	last_hot = eta->batt_hot;
	last_warm = eta->batt_warm;
	last_cool = eta->batt_cool;
	last_cold = eta->batt_cold;

	if (eta->batt_temp >= eta->batt_hot_degc) {/* HOT */
		if (!eta->batt_hot) {
			eta->batt_hot  = true;
			eta->batt_warm = false;
			eta->batt_cool = false;
			eta->batt_cold = false;
			eta->jeita_ma = 0;
			eta->jeita_mv = 0;
		}
	} else if (eta->batt_temp >= eta->batt_warm_degc) {/* WARM */
		if (!eta->batt_hot
			||(eta->batt_temp < eta->batt_hot_degc - eta->hot_temp_hysteresis)){
			eta->batt_hot  = false;
			eta->batt_warm = true;
			eta->batt_cool = false;
			eta->batt_cold = false;
			eta->jeita_mv = eta->batt_warm_mv;
			eta->jeita_ma = eta->batt_warm_ma;
		}
	} else if (eta->batt_temp < eta->batt_cold_degc) {/* COLD */
		if (!eta->batt_cold) {
			eta->batt_hot  = false;
			eta->batt_warm = false;
			eta->batt_cool = false;
			eta->batt_cold = true;
			eta->jeita_ma = 0;
			eta->jeita_mv = 0;
		}
	} else if (eta->batt_temp < eta->batt_cool_degc) {/* COOL */
		if (!eta->batt_cold ||
			(eta->batt_temp > eta->batt_cold_degc + eta->cold_temp_hysteresis)) {
			eta->batt_hot  = false;
			eta->batt_warm = false;
			eta->batt_cool = true;
			eta->batt_cold = false;
			eta->jeita_mv = eta->batt_cool_mv;
			eta->jeita_ma = eta->batt_cool_ma;
		}
	} else {/* NORMAL */
		eta->batt_hot  = false;
		eta->batt_warm = false;
		eta->batt_cool = false;
		eta->batt_cold = false;
	}

	eta->jeita_active = eta->batt_cool || eta->batt_hot ||
			   eta->batt_cold || eta->batt_warm;

	if ((last_cold != eta->batt_cold) || (last_warm != eta->batt_warm) ||
		(last_cool != eta->batt_cool) || (last_hot != eta->batt_hot)) {
		eta696x_update_charging_profile(eta);
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010) && !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
			power_supply_changed(eta->parallel_psy);
#endif
#if USB_PSY
			power_supply_changed(eta->usb_psy);
#endif
	} else if (eta->batt_hot || eta->batt_cold) { /*continuely update event */
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010) && !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
			power_supply_changed(eta->parallel_psy);
#endif
#if USB_PSY
			power_supply_changed(eta->usb_psy);
#endif
	}

	jeita_hot_cold = eta->jeita_active && (eta->batt_hot || eta->batt_cold);
	chg_disabled_jeita = !!(eta->charging_disabled_status & JEITA);
	if (jeita_hot_cold ^ chg_disabled_jeita)
		eta696x_charging_disable(eta, JEITA, jeita_hot_cold);

}
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010) && !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
static void eta696x_check_batt_pres(struct eta696x *eta)
{
	int ret = 0;
	bool chg_disabled_pres;

	ret = eta696x_get_prop_batt_present(eta);
	if (!ret) {
		chg_disabled_pres = !!(eta->charging_disabled_status & BATT_PRES);
		if (chg_disabled_pres ^ !eta->batt_present) {
			ret = eta696x_charging_disable(eta, BATT_PRES, !eta->batt_present);
			if (ret) {
				pr_err("failed to %s charging, ret = %d\n",
						eta->batt_present ? "disable" : "enable",
						ret);
			}
			power_supply_changed(eta->parallel_psy);
#if USB_PSY
			power_supply_changed(eta->usb_psy);
#endif
		}
	}

}

static void eta696x_check_batt_full(struct eta696x *eta)
{
	int ret = 0;
	bool chg_disabled_fc;

	ret = eta696x_get_prop_batt_full(eta);
	if (!ret) {
		chg_disabled_fc = !!(eta->charging_disabled_status & BATT_FC);
		if (chg_disabled_fc ^ eta->batt_full) {
			ret = eta696x_charging_disable(eta, BATT_FC, eta->batt_full);
			if (ret) {
				pr_err("failed to %s charging, ret = %d\n",
						eta->batt_full ? "disable" : "enable",
						ret);
			}
			power_supply_changed(eta->parallel_psy);
#if USB_PSY
			power_supply_changed(eta->usb_psy);
#endif
		}
	}
}

static int calculate_jeita_poll_interval(struct eta696x* eta)
{
	int interval;

	if (eta->batt_hot || eta->batt_cold)
		interval = 5;
	else if (eta->batt_warm || eta->batt_cool)
		interval = 10;
	else
		interval = 15;
	return interval;
}

#define	FG_LOG_INTERVAL		120
#if 0
static void eta696x_dump_fg_reg(struct eta696x *eta)
{
	union power_supply_propval val = {0,};
	static int dump_cnt;

	if (++dump_cnt >= (FG_LOG_INTERVAL / calculate_jeita_poll_interval(eta))) {
		dump_cnt = 0;
		val.intval = 0;
		power_supply_set_property(eta->bms_psy,
				POWER_SUPPLY_PROP_UPDATE_NOW, &val);
	}
}
#else
static void eta696x_dump_fg_reg(struct eta696x *eta)
{

}
#endif

static enum alarmtimer_restart eta696x_jeita_alarm_cb(struct alarm *alarm,
							ktime_t now)
{
	struct eta696x *eta = container_of(alarm,
				struct eta696x, jeita_alarm);
	unsigned long ns;

	eta696x_stay_awake(&eta->eta696x_ws, WAKEUP_SRC_JEITA);
	schedule_delayed_work(&eta->charge_jeita_work, HZ/2);

	ns = calculate_jeita_poll_interval(eta) * 1000000000LL;
	alarm_forward_now(alarm, ns_to_ktime(ns));
	return ALARMTIMER_RESTART;
}

static void eta696x_dump_status(struct eta696x* eta);
static void eta696x_charge_jeita_workfunc(struct work_struct *work)
{
	struct eta696x *eta = container_of(work,
	struct eta696x, charge_jeita_work.work);

	eta696x_reset_watchdog_timer(eta);
	gpio_set_value(eta->gpio_ce, 1);
	eta696x_check_batt_pres(eta);
	eta696x_check_batt_full(eta);
	eta696x_dump_fg_reg(eta);

	eta696x_update_charging_profile(eta);
	eta696x_check_jeita(eta);
	eta696x_dump_status(eta);
	eta696x_relax(&eta->eta696x_ws, WAKEUP_SRC_JEITA);
}


static void eta696x_discharge_jeita_workfunc(struct work_struct *work)
{
	struct eta696x *eta = container_of(work,
				struct eta696x, discharge_jeita_work.work);

	gpio_set_value(eta->gpio_ce, 0);
	eta696x_check_batt_pres(eta);
	eta696x_check_batt_full(eta);
	eta696x_dump_fg_reg(eta);

	eta696x_check_jeita(eta);
	schedule_delayed_work(&eta->discharge_jeita_work,
				calculate_jeita_poll_interval(eta) * HZ);
}
#endif

static const unsigned char* charge_stat_str[] = {
	"Not Charging",
	"Precharging",
	"Fast Charging",
	"Charge Done",
};

static void eta696x_dump_status(struct eta696x* eta)
{
	u8 status;
	u8 addr;
	int ret;
	u8 val;
#if BMS_PSY
	union power_supply_propval batt_prop = {0,};

	ret = eta696x_get_batt_property(eta,
			POWER_SUPPLY_PROP_CURRENT_NOW, &batt_prop);

	if (!ret)
	 		pr_err("FG current:%d\n", batt_prop.intval);
#endif
	for (addr = 0x0; addr <= 0x0B; addr++) {
	#ifndef CONFIG_ARCH_PROJECT_SIM2FW010
		if (addr == 0x09) {
			pr_err("eta Reg[09] = 0x%02X\n", eta->fault_status);
			continue;
		}
	#endif
		ret = eta696x_read_byte(eta, &val, addr);
#if 0
		if (!ret)
			pr_err("eta Reg[%02X] = 0x%02X\n", addr, val);
		else
			pr_err("eta Reg red err\n");
	}

	ret = eta696x_read_byte(eta, &status, ETA696X_REG_0A);
	if (ret) {
		pr_err("failed to read reg0a\n");
		return;
#else
		if (!ret) {
			pr_err("eta Reg[%02X] = 0x%02X\n", addr, val);
			if (ETA696X_REG_08 == addr) {
			mutex_lock(&eta->data_lock);
			eta->power_good = !!(val & REG08_PG_STAT_MASK);
			eta->charge_state = (val & REG08_CHRG_STAT_MASK) >> REG08_CHRG_STAT_SHIFT;
			mutex_unlock(&eta->data_lock);
			}
			if (ETA696X_REG_0A == addr)
				status = val;
		}
		else {
			pr_err("eta Reg[%02X] red err\n", addr);
			return;
		}
#endif
	}

	mutex_lock(&eta->data_lock);
	eta->vbus_good = !!(status & REG0A_VBUS_GD_MASK);
	eta->vindpm_triggered = !!(status & REG0A_VINDPM_STAT_MASK);
	eta->iindpm_triggered = !!(status & REG0A_IINDPM_STAT_MASK);
	eta->topoff_active = !!(status & REG0A_TOPOFF_ACTIVE_MASK);
	eta->acov_triggered = !!(status & REG0A_ACOV_STAT_MASK);
	mutex_unlock(&eta->data_lock);


	if (!eta->power_good)
		pr_info("Power Poor\n");
	if (!eta->vbus_good)
		pr_err("Vbus voltage not good!\n");
	if (eta->vindpm_triggered){
		pr_err("VINDPM triggered\n");
	#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
		if(POWER_SUPPLY_TYPE_USB_DCP == CHARG_STAT || POWER_SUPPLY_TYPE_USB_HVDCP == CHARG_STAT){
			eta696x_icl_manual_trigger(eta);
		}
	#endif
	}
	if (eta->iindpm_triggered)
		pr_err("IINDPM triggered\n");
	if (eta->acov_triggered)
		pr_err("ACOV triggered\n");

	if (eta->fault_status & REG09_FAULT_WDT_MASK)
		pr_err("Watchdog timer expired!\n");
	if (eta->fault_status & REG09_FAULT_BOOST_MASK)
		pr_err("Boost fault occurred!\n");

	status = (eta->fault_status & REG09_FAULT_CHRG_MASK) >> REG09_FAULT_CHRG_SHIFT;
	if (status == REG09_FAULT_CHRG_INPUT)
		pr_err("input fault!\n");
	else if (status == REG09_FAULT_CHRG_THERMAL)
		pr_err("charge thermal shutdown fault!\n");
	else if (status == REG09_FAULT_CHRG_TIMER)
		pr_err("charge timer expired fault!\n");

	if (eta->fault_status & REG09_FAULT_BAT_MASK)
		pr_err("battery ovp fault!\n");

	if (!eta->software_jeita_supported) {
		status = (eta->fault_status & REG09_FAULT_NTC_MASK) >> REG09_FAULT_NTC_SHIFT;

		if (status == REG09_FAULT_NTC_WARM)
			pr_err("JEITA ACTIVE: WARM\n");
		else if (status == REG09_FAULT_NTC_COOL)
			pr_err("JEITA ACTIVE: COOL\n");
		else if (status == REG09_FAULT_NTC_COLD)
			pr_err("JEITA ACTIVE: COLD\n");
		else if (status == REG09_FAULT_NTC_HOT)
			pr_err("JEITA ACTIVE: HOT!\n");
	} else if (eta->jeita_active) {
		if (eta->batt_hot)
			pr_err("JEITA ACTIVE: HOT\n");
		else if (eta->batt_warm)
			pr_err("JEITA ACTIVE: WARM\n");
		else if (eta->batt_cool)
			pr_err("JEITA ACTIVE: COOL\n");
		else if (eta->batt_cold)
			pr_err("JEITA ACTIVE: COLD\n");
	}

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	if(eta->icl_manual_adjust_ma) {
		pr_err("icl_manual_adjusted=%d\n", eta->icl_manual_adjust_ma);
	}
#endif

	pr_debug("%s\n",charge_stat_str[eta->charge_state]);
}

#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010)
#if !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
static void eta696x_update_status(struct eta696x *eta)
{
	u8 status;
	int ret;

	/* Read twice to get present status */
	ret = eta696x_read_byte(eta, &status, ETA696X_REG_09);
	if (ret)
		return;
	pr_debug("First read of REG[09] = 0x%02x\n", status);
	ret = eta696x_read_byte(eta, &status, ETA696X_REG_09);
	if (ret)
		return;

	pr_debug("Second read of REG[09] = 0x%02x\n", status);
	mutex_lock(&eta->data_lock);
	eta->fault_status = status;
	mutex_unlock(&eta->data_lock);

}
#endif

static irqreturn_t eta696x_charger_interrupt(int irq, void *dev_id)
{
	struct eta696x *eta = dev_id;

	u8 status;
	int ret;

	mutex_lock(&eta->irq_complete);
	eta->irq_waiting = true;
	if (!eta->resume_completed) {
		dev_dbg(eta->dev, "IRQ triggered before device-resume\n");
		if (!eta->irq_disabled) {
			disable_irq_nosync(irq);
			eta->irq_disabled = true;
		}
		mutex_unlock(&eta->irq_complete);
		return IRQ_HANDLED;
	}
	eta->irq_waiting = false;
#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	ret = eta696x_read_byte(eta, &status, ETA696X_REG_0A);
	if (ret) {
		pr_err("read fail %d\n", ret);
		mutex_unlock(&eta->irq_complete);
		return IRQ_HANDLED;
	}
	pr_err("REG0A=%x\n", status);
	eta->vindpm_triggered = !!(status & REG0A_VINDPM_STAT_MASK);
	if(eta->vindpm_triggered){
		pr_err("VINDPM triggered\n");
		if(POWER_SUPPLY_TYPE_USB_DCP == CHARG_STAT || POWER_SUPPLY_TYPE_USB_HVDCP == CHARG_STAT){
			eta696x_icl_manual_trigger(eta);
		}
	}
#else
	ret = eta696x_read_byte(eta, &status, ETA696X_REG_08);
	if (ret) {
		mutex_unlock(&eta->irq_complete);
		return IRQ_HANDLED;
	}

	mutex_lock(&eta->data_lock);
	eta->power_good = !!(status & REG08_PG_STAT_MASK);
	mutex_unlock(&eta->data_lock);

	if(!eta->power_good) {
	    if(eta->usb_present) {
			eta->usb_present = false;
#if 0
			power_supply_set_present(eta->usb_psy, eta->usb_present);
#endif
		}

		if (eta->software_jeita_supported) {
			//alarm_try_to_cancel(&eta->jeita_alarm);
			alarm_cancel(&eta->jeita_alarm);
		}

		eta696x_disable_watchdog_timer(eta);

		schedule_delayed_work(&eta->discharge_jeita_work,
					calculate_jeita_poll_interval(eta) * HZ);

		pr_info("usb removed, set usb present = %d\n", eta->usb_present);
	} else if (eta->power_good && !eta->usb_present) {
		eta->usb_present = true;
		msleep(10);/*for cdp detect*/
#if 0
		power_supply_set_present(eta->usb_psy, eta->usb_present);
#endif
		cancel_delayed_work(&eta->discharge_jeita_work);

		if (eta->software_jeita_supported) {
			alarm_start_relative(&eta->jeita_alarm,
					ns_to_ktime(1 * 1000000000LL));
		}

		eta696x_set_watchdog_timer(eta, 80);

		pr_info("usb plugged in, set usb present = %d\n", eta->usb_present);
	}

	eta696x_update_status(eta);
#endif

	mutex_unlock(&eta->irq_complete);

#if  !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	power_supply_changed(eta->parallel_psy);
#endif
	return IRQ_HANDLED;
}
#endif

static void determine_initial_status(struct eta696x *eta)
{
	int ret;
	u8 status = 0;
	ret = eta696x_get_hiz_mode(eta, &status);
	if (!ret)
		eta->in_hiz = !!status;
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010)
	eta696x_charger_interrupt(eta->client->irq, eta);
#endif
}


static ssize_t eta696x_show_registers(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct eta696x *eta = dev_get_drvdata(dev);
	u8 addr;
	u8 val;
	u8 tmpbuf[200];
	int len;
	int idx = 0;
	int ret ;

	idx = snprintf(buf, PAGE_SIZE, "%s:\n", "eta696x Reg");
	for (addr = 0x0; addr <= 0x0B; addr++) {
		ret = eta696x_read_byte(eta, &val, addr);
		if (ret == 0) {
			len = snprintf(tmpbuf, PAGE_SIZE - idx,"Reg[0x%.2x] = 0x%.2x\n", addr, val);
			memcpy(&buf[idx], tmpbuf, len);
			idx += len;
		}
	}

	return idx;
}

static ssize_t eta696x_store_registers(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct eta696x *eta = dev_get_drvdata(dev);
	int ret;
	unsigned int reg;
	unsigned int val;

	ret = sscanf(buf, "%x %x", &reg, &val);
	if (ret == 2 && reg < 0x0B) {
		eta696x_write_byte(eta, (unsigned char)reg, (unsigned char)val);
	}

	return count;
}

static ssize_t eta696x_battery_test_status_show(struct device *dev,
			struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%d\n", BatteryTestStatus_enable);
}
static ssize_t eta696x_battery_test_status_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	int retval = 0;
	unsigned int input;

	if (sscanf(buf, "%u", &input) != 1)
		retval = -EINVAL;
	else
	        BatteryTestStatus_enable = input;

	pr_debug("BatteryTestStatus_enable = %d\n", BatteryTestStatus_enable);

	return retval;
}

static ssize_t eta696x_show_hiz(struct device *dev,
			struct device_attribute *attr, char *buf)
{
	struct eta696x *eta = dev_get_drvdata(dev);
	return sprintf(buf, "%d\n", eta->in_hiz);
}

static ssize_t eta696x_store_hiz(struct device *dev,
			struct device_attribute *attr, const char *buf, size_t count)
{
	struct eta696x *eta = dev_get_drvdata(dev);
	int ret;
	unsigned int val;

	ret = sscanf(buf, "%d", &val);
	if (ret == 1) {
		if (val)
			ret = eta696x_enter_hiz_mode(eta);
		else
			ret = eta696x_exit_hiz_mode(eta);
	}
	if (!ret)
		eta->in_hiz = !!val;

	return ret;
}

static ssize_t eta696x_show_dis_safety(struct device *dev,
			struct device_attribute *attr, char *buf)
{
	struct eta696x *eta = dev_get_drvdata(dev);
	return sprintf(buf, "%d\n", eta->dis_safety);
}

static ssize_t eta696x_store_dis_safety(struct device *dev,
			struct device_attribute *attr, const char *buf, size_t count)
{
	struct eta696x *eta = dev_get_drvdata(dev);
	int ret;
	unsigned int val;

	ret = sscanf(buf, "%d", &val);
	if (ret == 1) {
		if (val)
			ret = eta696x_disable_safety_timer(eta);
		else
			ret = eta696x_enable_safety_timer(eta);
	}
	if (!ret)
		eta->dis_safety = !!val;

	return count;
}

static DEVICE_ATTR(registers, S_IRUGO | S_IWUSR, eta696x_show_registers, eta696x_store_registers);
static DEVICE_ATTR(BatteryTestStatus, S_IRUGO | S_IWUSR, eta696x_battery_test_status_show, eta696x_battery_test_status_store);
static DEVICE_ATTR(hiz, S_IRUGO | S_IWUSR, eta696x_show_hiz, eta696x_store_hiz);
static DEVICE_ATTR(dissafety, S_IRUGO | S_IWUSR, eta696x_show_dis_safety, eta696x_store_dis_safety);

static struct attribute *eta696x_attributes[] = {
	&dev_attr_registers.attr,
	&dev_attr_BatteryTestStatus.attr,
	&dev_attr_hiz.attr,
	&dev_attr_dissafety.attr,
	NULL,
};

static const struct attribute_group eta696x_attr_group = {
	.attrs = eta696x_attributes,
};


static int show_registers(struct seq_file *m, void *data)
{
	struct eta696x *eta = m->private;
	u8 addr;
	int ret;
	u8 val;

	for (addr = 0x0; addr <= 0x0B; addr++) {
		ret = eta696x_read_byte(eta, &val, addr);
		if (!ret)
			seq_printf(m, "Reg[%02X] = 0x%02X\n", addr, val);
	}
	return 0;
}


static int reg_debugfs_open(struct inode *inode, struct file *file)
{
	struct eta696x *eta = inode->i_private;

	return single_open(file, show_registers, eta);
}


static const struct file_operations reg_debugfs_ops = {
	.owner		= THIS_MODULE,
	.open		= reg_debugfs_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
};

static void create_debugfs_entry(struct eta696x *eta)
{
	eta->debug_root = debugfs_create_dir("eta696x", NULL);
	if (!eta->debug_root)
		pr_err("Failed to create debug dir\n");

	if (eta->debug_root) {

		debugfs_create_file("registers", S_IFREG | S_IRUGO,
						eta->debug_root, eta, &reg_debugfs_ops);

		debugfs_create_x32("charging_disable_status", S_IFREG | S_IRUGO,
						eta->debug_root, &(eta->charging_disabled_status));

		debugfs_create_x32("fault_status", S_IFREG | S_IRUGO,
						eta->debug_root, &(eta->fault_status));

		debugfs_create_x32("vbus_type", S_IFREG | S_IRUGO,
						eta->debug_root, &(eta->vbus_type));

		debugfs_create_x32("charge_state", S_IFREG | S_IRUGO,
						eta->debug_root, &(eta->charge_state));

		debugfs_create_x32("skip_reads",
					  S_IFREG | S_IWUSR | S_IRUGO,
					  eta->debug_root,
					  &(eta->skip_reads));
		debugfs_create_x32("skip_writes",
					  S_IFREG | S_IWUSR | S_IRUGO,
					  eta->debug_root,
					  &(eta->skip_writes));
	}
}
bool temp = 0;
int parallel_charge_enable(bool enable)
{
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	static bool last_enable=false;
#endif

	pr_err("%s,enable:%d start !\n", __func__, enable);
	this_eta->usb_present = enable;
	temp ^= enable;
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	if(temp) {
		eta696x_thermal_cooling_reset(this_eta);
	}

	if (CHARG_STAT == POWER_SUPPLY_TYPE_WIRELESS && IS_EPP)
		temp = 1;
#endif
	if (enable) {
		//eta696x_check_batt_pres(this_eta);
		//eta696x_check_batt_full(this_eta);
		//eta696x_dump_fg_reg(this_eta);
		if (temp)
		eta696x_update_charging_profile(this_eta);
		else temp = 1;
		eta696x_check_jeita(this_eta);

	#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
		if(last_enable != enable) {
			if(POWER_SUPPLY_TYPE_USB_DCP == CHARG_STAT || POWER_SUPPLY_TYPE_USB_HVDCP == CHARG_STAT)
				eta696x_icl_manual_adjust_start(this_eta);
		}
	#endif

		gpio_set_value(this_eta->gpio_ce, 1);
		eta696x_enable_batfet(this_eta);

		eta696x_dump_status(this_eta);
	}
	else {
		gpio_set_value(this_eta->gpio_ce, 0);
		eta696x_disable_batfet(this_eta);
		temp = 0;

	#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
		if(last_enable != enable) {
			if(POWER_SUPPLY_TYPE_USB_DCP == CHARG_STAT || POWER_SUPPLY_TYPE_USB_HVDCP == CHARG_STAT) {
				eta696x_icl_manual_adjust_stop(this_eta);
				if(smb1351_icl_manual_adjust_fp)
					smb1351_icl_manual_adjust_fp(2,0,0);
			}
		}
	#endif
	}

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	last_enable=enable;
#endif

	return 0;
}
EXPORT_SYMBOL(parallel_charge_enable);

static int eta696x_charger_probe(struct i2c_client *client,
					const struct i2c_device_id *id)
{
#if USB_PSY
	struct power_supply *usb_psy;
#endif

#if BMS_PSY
	struct power_supply *bms_psy;
#endif
	struct eta696x *eta;
	int ret;

#if USB_PSY
	usb_psy = power_supply_get_by_name("usb");
	if (!usb_psy) {
		dev_dbg(&client->dev, "USB supply not found, defer probe\n");
		return -EPROBE_DEFER;
	}
#endif

#if BMS_PSY
	bms_psy = power_supply_get_by_name("bq27542-0");
	if (!bms_psy) {
		dev_dbg(&client->dev, "bq27542-0 supply not found, defer probe\n");
		return -EPROBE_DEFER;
	}
#endif

	eta = devm_kzalloc(&client->dev, sizeof(struct eta696x), GFP_KERNEL);
	if (!eta) {
		pr_err("Out of memory\n");
		return -ENOMEM;
	}

	eta->dev = &client->dev;

#if USB_PSY
	eta->usb_psy = usb_psy;
#endif

#if BMS_PSY
	eta->bms_psy = bms_psy;
#endif

	eta->client = client;
	this_eta = eta;
	i2c_set_clientdata(client, eta);

	mutex_init(&eta->i2c_rw_lock);
	mutex_init(&eta->data_lock);
	mutex_init(&eta->profile_change_lock);
	mutex_init(&eta->charging_disable_lock);
	mutex_init(&eta->irq_complete);

	eta->resume_completed = true;
	eta->irq_waiting = false;

	ret = eta696x_detect_device(eta);
	if(ret) {
		pr_err("No eta696x device found!\n");
		return -ENODEV;
	}

	eta696x_init_jeita(eta);

	if (client->dev.of_node)
		eta->platform_data = eta696x_parse_dt(&client->dev, eta);
	else
		eta->platform_data = client->dev.platform_data;

	if (!eta->platform_data) {
		pr_err("No platform data provided.\n");
		return -EINVAL;
	}

	if (gpio_is_valid(eta->gpio_ce)) {
		ret = gpio_request(eta->gpio_ce, "eta696x_ce");
		if (ret) {
			pr_err("Failed to request chip enable gpio %d, err: %d\n", eta->gpio_ce, ret);
			return ret;
		}
		gpio_direction_output(eta->gpio_ce, 0);
		gpio_set_value(eta->gpio_ce, 0);
	}

	ret = eta696x_init_device(eta);
	if (ret) {
		pr_err("Failed to init device\n");
		return ret;
	}
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010)
#if !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	ret = eta696x_psy_register(eta);
	if (ret)
		return ret;
	ret = eta696x_regulator_init(eta);
	if (ret) {
		pr_err("Couldn't initialize eta696x regulator ret=%d\n", ret);
		goto err_1;
	}

	INIT_DELAYED_WORK(&eta->charge_jeita_work, eta696x_charge_jeita_workfunc);
	INIT_DELAYED_WORK(&eta->discharge_jeita_work, eta696x_discharge_jeita_workfunc);

	alarm_init(&eta->jeita_alarm, ALARM_BOOTTIME, eta696x_jeita_alarm_cb);
#endif
	if (client->irq) {
		ret = devm_request_threaded_irq(&client->dev, client->irq, NULL,
				eta696x_charger_interrupt,
				IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
				"eta696x_charger_irq", eta);
		if (ret < 0) {
			pr_err("request irq for irq=%d failed, ret =%d\n", client->irq, ret);
		#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
			return ret;
		#else
			goto err_1;
		#endif
		}
		enable_irq_wake(client->irq);
	}
#endif
	eta696x_wakeup_src_init(eta);

	device_init_wakeup(eta->dev, 1);
#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	eta696x_icl_manual_adjust_init(eta);
#endif
	create_debugfs_entry(eta);

	ret = sysfs_create_group(&eta->dev->kobj, &eta696x_attr_group);
	if (ret) {
		dev_err(eta->dev, "failed to register sysfs. err: %d\n", ret);
	}

	determine_initial_status(eta);

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	eta696x_thermal_cooling_init(eta);
#endif

	ETA696X_STAT = 1;
	pr_info("eta696x probe successfully, Part Num:%d, Revision:%d\n!",
				eta->part_no, eta->revision);

	return 0;
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010) && !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
err_1:
	eta696x_psy_unregister(eta);
#endif
	return ret;
}
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010) && !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
static inline bool is_device_suspended(struct eta696x *eta)
{
	return !eta->resume_completed;
}
#endif
static int eta696x_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct eta696x *eta = i2c_get_clientdata(client);

	mutex_lock(&eta->irq_complete);
	eta->resume_completed = false;
	mutex_unlock(&eta->irq_complete);

	return 0;
}

static int eta696x_suspend_noirq(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct eta696x *eta = i2c_get_clientdata(client);

	if (eta->irq_waiting) {
		pr_err_ratelimited("Aborting suspend, an interrupt was detected while suspending\n");
		return -EBUSY;
	}
	return 0;
}

static int eta696x_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct eta696x *eta = i2c_get_clientdata(client);

	mutex_lock(&eta->irq_complete);
	eta->resume_completed = true;
	if (eta->irq_waiting) {
		eta->irq_disabled = false;
		enable_irq(client->irq);
		mutex_unlock(&eta->irq_complete);
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010)
		eta696x_charger_interrupt(client->irq, eta);
#endif
	} else {
		mutex_unlock(&eta->irq_complete);
	}
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010) && !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	power_supply_changed(eta->parallel_psy);
#endif
	return 0;
}
static int eta696x_charger_remove(struct i2c_client *client)
{
	struct eta696x *eta = i2c_get_clientdata(client);

//	alarm_try_to_cancel(&eta->jeita_alarm);
	alarm_cancel(&eta->jeita_alarm);

	cancel_delayed_work_sync(&eta->charge_jeita_work);
	cancel_delayed_work_sync(&eta->discharge_jeita_work);
#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	eta696x_icl_manual_adjust_deinit(eta);
#endif
#if !defined(CONFIG_ARCH_PRIJECT_SIM1FU010) && !defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	regulator_unregister(eta->otg_vreg.rdev);

	eta696x_psy_unregister(eta);
#endif
	mutex_destroy(&eta->charging_disable_lock);
	mutex_destroy(&eta->profile_change_lock);
	mutex_destroy(&eta->data_lock);
	mutex_destroy(&eta->i2c_rw_lock);
	mutex_destroy(&eta->irq_complete);

	debugfs_remove_recursive(eta->debug_root);
	sysfs_remove_group(&eta->dev->kobj, &eta696x_attr_group);

	eta696x_wakeup_src_deinit(eta);

	return 0;
}


static void eta696x_charger_shutdown(struct i2c_client *client)
{
pr_err("panloong %s,%d\n", __func__, __LINE__);
}

static struct of_device_id eta696x_charger_match_table[] = {
	{.compatible = "eta6963-charger",},
	{.compatible = "eta6965-charger",},
	{},
};
MODULE_DEVICE_TABLE(of,eta696x_charger_match_table);

static const struct i2c_device_id eta696x_charger_id[] = {
	{ "eta6963-charger", ETA6963 },
	{ "eta6965-charger", ETA6965 },
	{},
};
MODULE_DEVICE_TABLE(i2c, eta696x_charger_id);

static const struct dev_pm_ops eta696x_pm_ops = {
	.resume		= eta696x_resume,
	.suspend_noirq = eta696x_suspend_noirq,
	.suspend	= eta696x_suspend,
};
static struct i2c_driver eta696x_charger_driver = {
	.driver 	= {
		.name 	= "eta696x-charger",
		.owner 	= THIS_MODULE,
		.of_match_table = eta696x_charger_match_table,
		.pm		= &eta696x_pm_ops,
	},
	.id_table	= eta696x_charger_id,

	.probe		= eta696x_charger_probe,
	.remove		= eta696x_charger_remove,
	.shutdown	= eta696x_charger_shutdown,

};

module_i2c_driver(eta696x_charger_driver);

MODULE_DESCRIPTION("TI ETA696x Charger Driver");
MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Texas Instruments");

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
static int eta696x_thermal_cooling_get_chg_ma(int state, int *chg_ma)
{
	int cooling_chg_ma[]={500,450};

	if(state<1 || state>ARRAY_SIZE(cooling_chg_ma)) {
		pr_err("error state=%d\n",state);
		return -1;
	}
	if(!chg_ma)
		return -1;

	*chg_ma=cooling_chg_ma[state-1];
	pr_err("%d\n", *chg_ma);
	
	return 0;
}

static int eta696x_thermal_cooling_init(struct eta696x *eta)
{
	pr_err("\n");
	eta->thermal_cooling_state=0;

	return 0;
}

static int eta696x_thermal_cooling_reset(struct eta696x *eta)
{
	pr_debug("\n");
	eta->thermal_cooling_state=0;

	return 0;
}

int eta696x_thermal_cooling_update(int state)
{
	struct eta696x *eta = this_eta;

	if(!eta)
		return -1;

	if(eta->thermal_cooling_state == state)
		return 0;

	pr_err("%d\n", state);
	eta->thermal_cooling_state=state;
	if(eta->thermal_cooling_state)
		eta696x_thermal_cooling_get_chg_ma(eta->thermal_cooling_state, &eta->thermal_cooling_chg_ma);
	return eta696x_update_charging_profile(eta);
}
EXPORT_SYMBOL_GPL(eta696x_thermal_cooling_update);
#endif
