// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016-2021 The Linux Foundation. All rights reserved.
 */

#define pr_fmt(fmt) "%s: " fmt, __func__
#include <linux/i2c.h>
#include <linux/debugfs.h>
#include <linux/errno.h>
#include <linux/extcon-provider.h>
#include <linux/module.h>
#include <linux/interrupt.h>
#include <linux/gpio.h>
#include <linux/slab.h>
#include <linux/power_supply.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/regulator/machine.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/of_irq.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include <linux/pinctrl/consumer.h>
#if defined(CONFIG_ARCH_PRIJECT_SIM1FU010) || defined(CONFIG_ARCH_PROJECT_SIM2FW010)
#include "../eta696x.h"
#endif

//#define DEBUG 1
/* Mask/Bit helpers */
#define _SMB1351_MASK(BITS, POS) \
	((unsigned char)(((1 << (BITS)) - 1) << (POS)))
#define SMB1351_MASK(LEFT_BIT_POS, RIGHT_BIT_POS) \
		_SMB1351_MASK((LEFT_BIT_POS) - (RIGHT_BIT_POS) + 1, \
				(RIGHT_BIT_POS))

/* Configuration registers */
#define CHG_CURRENT_CTRL_REG			0x0
#define FAST_CHG_CURRENT_MASK			SMB1351_MASK(7, 4)
#define AC_INPUT_CURRENT_LIMIT_MASK		SMB1351_MASK(3, 0)

#define CHG_OTH_CURRENT_CTRL_REG		0x1
#define PRECHG_CURRENT_MASK			SMB1351_MASK(7, 5)
#define ITERM_MASK				SMB1351_MASK(4, 2)
#define USB_2_3_MODE_SEL_BIT			BIT(1)
#define USB_2_3_MODE_SEL_BY_I2C			0
#define USB_2_3_MODE_SEL_BY_PIN			0x2
#define USB_5_1_CMD_POLARITY_BIT		BIT(0)
#define USB_CMD_POLARITY_500_1_100_0		0
#define USB_CMD_POLARITY_500_0_100_1		0x1

#define VARIOUS_FUNC_REG			0x2
#define SUSPEND_MODE_CTRL_BIT			BIT(7)
#define SUSPEND_MODE_CTRL_BY_PIN		0
#define SUSPEND_MODE_CTRL_BY_I2C		0x80
#define BATT_TO_SYS_POWER_CTRL_BIT		BIT(6)
#define MAX_SYS_VOLTAGE				BIT(5)
#define AICL_EN_BIT				BIT(4)
#define AICL_DET_TH_BIT				BIT(3)
#define APSD_EN_BIT				BIT(2)
#define BATT_OV_BIT				BIT(1)
#define VCHG_FUNC_BIT				BIT(0)

#define VFLOAT_REG				0x3
#define PRECHG_TO_FAST_VOLTAGE_CFG_MASK		SMB1351_MASK(7, 6)
#define VFLOAT_MASK				SMB1351_MASK(5, 0)

#define CHG_CTRL_REG				0x4
#define AUTO_RECHG_BIT				BIT(7)
#define AUTO_RECHG_ENABLE			0
#define AUTO_RECHG_DISABLE			0x80
#define ITERM_EN_BIT				BIT(6)
#define ITERM_ENABLE				0
#define ITERM_DISABLE				0x40
#define MAPPED_AC_INPUT_CURRENT_LIMIT_MASK	SMB1351_MASK(5, 4)
#define AUTO_RECHG_TH_BIT			BIT(3)
#define AUTO_RECHG_TH_50MV			0
#define AUTO_RECHG_TH_100MV			0x8
#define AFCV_MASK				SMB1351_MASK(2, 0)

#define CHG_STAT_TIMERS_CTRL_REG		0x5
#define STAT_OUTPUT_POLARITY_BIT		BIT(7)
#define STAT_OUTPUT_MODE_BIT			BIT(6)
#define STAT_OUTPUT_CTRL_BIT			BIT(5)
#define OTH_CHG_IL_BIT				BIT(4)
#define COMPLETE_CHG_TIMEOUT_MASK		SMB1351_MASK(3, 2)
#define PRECHG_TIMEOUT_MASK			SMB1351_MASK(1, 0)

#define CHG_PIN_EN_CTRL_REG			0x6
#define LED_BLINK_FUNC_BIT			BIT(7)
#define EN_PIN_CTRL_MASK			SMB1351_MASK(6, 5)
#define EN_BY_I2C_0_DISABLE			0
#define EN_BY_I2C_0_ENABLE			0x20
#define USBCS_CTRL_BIT				BIT(4)
#define USBCS_CTRL_BY_I2C			0
#define USBCS_CTRL_BY_PIN			0x10
#define USBCS_INPUT_STATE_BIT			BIT(3)
#define CHG_ERR_BIT				BIT(2)
#define APSD_DONE_BIT				BIT(1)
#define USB_FAIL_BIT				BIT(0)

#define THERM_A_CTRL_REG			0x7
#define MIN_SYS_VOLTAGE_MASK			SMB1351_MASK(7, 6)
#define LOAD_BATT_10MA_FVC_BIT			BIT(5)
#define THERM_MONITOR_BIT			BIT(4)
#define THERM_MONITOR_EN			0
#define SOFT_COLD_TEMP_LIMIT_MASK		SMB1351_MASK(3, 2)
#define SOFT_HOT_TEMP_LIMIT_MASK		SMB1351_MASK(1, 0)

#define WDOG_SAFETY_TIMER_CTRL_REG		0x8
#define AICL_FAIL_OPTION_BIT			BIT(7)
#define AICL_FAIL_TO_SUSPEND			0
#define AICL_FAIL_TO_150_MA			0x80
#define WDOG_TIMEOUT_MASK			SMB1351_MASK(6, 5)
#define WDOG_IRQ_SAFETY_TIMER_MASK		SMB1351_MASK(4, 3)
#define WDOG_IRQ_SAFETY_TIMER_EN_BIT		BIT(2)
#define WDOG_OPTION_BIT				BIT(1)
#define WDOG_TIMER_EN_BIT			BIT(0)

#define OTG_USBIN_AICL_CTRL_REG			0x9
#define OTG_ID_PIN_CTRL_MASK			SMB1351_MASK(7, 6)
#define OTG_PIN_POLARITY_BIT			BIT(5)
#define DCIN_IC_GLITCH_FILTER_HV_ADAPTER_MASK	SMB1351_MASK(4, 3)
#define DCIN_IC_GLITCH_FILTER_LV_ADAPTER_BIT	BIT(2)
#define USBIN_AICL_CFG1_BIT			BIT(1)
#define USBIN_AICL_CFG0_BIT			BIT(0)

#define OTG_TLIM_CTRL_REG			0xA
#define SWITCH_FREQ_MASK			SMB1351_MASK(7, 6)
#define THERM_LOOP_TEMP_SEL_MASK		SMB1351_MASK(5, 4)
#define OTG_OC_LIMIT_MASK			SMB1351_MASK(3, 2)
#define OTG_BATT_UVLO_TH_MASK			SMB1351_MASK(1, 0)

#define HARD_SOFT_LIMIT_CELL_TEMP_REG		0xB
#define HARD_LIMIT_COLD_TEMP_ALARM_TRIP_MASK	SMB1351_MASK(7, 6)
#define HARD_LIMIT_HOT_TEMP_ALARM_TRIP_MASK	SMB1351_MASK(5, 4)
#define SOFT_LIMIT_COLD_TEMP_ALARM_TRIP_MASK	SMB1351_MASK(3, 2)
#define SOFT_LIMIT_HOT_TEMP_ALARM_TRIP_MASK	SMB1351_MASK(1, 0)

#define FAULT_INT_REG				0xC
#define HOT_COLD_HARD_LIMIT_BIT			BIT(7)
#define HOT_COLD_SOFT_LIMIT_BIT			BIT(6)
#define BATT_UVLO_IN_OTG_BIT			BIT(5)
#define OTG_OC_BIT				BIT(4)
#define INPUT_OVLO_BIT				BIT(3)
#define INPUT_UVLO_BIT				BIT(2)
#define AICL_DONE_FAIL_BIT			BIT(1)
#define INTERNAL_OVER_TEMP_BIT			BIT(0)

#define STATUS_INT_REG				0xD
#define CHG_OR_PRECHG_TIMEOUT_BIT		BIT(7)
#define RID_CHANGE_BIT				BIT(6)
#define BATT_OVP_BIT				BIT(5)
#define FAST_TERM_TAPER_RECHG_INHIBIT_BIT	BIT(4)
#define WDOG_TIMER_BIT				BIT(3)
#define POK_BIT					BIT(2)
#define BATT_MISSING_BIT			BIT(1)
#define BATT_LOW_BIT				BIT(0)

#define VARIOUS_FUNC_2_REG			0xE
#define CHG_HOLD_OFF_TIMER_AFTER_PLUGIN_BIT	BIT(7)
#define CHG_INHIBIT_BIT				BIT(6)
#define FAST_CHG_CC_IN_BATT_SOFT_LIMIT_MODE_BIT	BIT(5)
#define FVCL_IN_BATT_SOFT_LIMIT_MODE_MASK	SMB1351_MASK(4, 3)
#define HARD_TEMP_LIMIT_BEHAVIOR_BIT		BIT(2)
#define PRECHG_TO_FASTCHG_BIT			BIT(1)
#define STAT_PIN_CONFIG_BIT			BIT(0)

#define FLEXCHARGER_REG				0x10
#define AFVC_IRQ_BIT				BIT(7)
#define CHARGER_CONFIG_5_12V_BIT		BIT(6)
#define CHG_CONFIG_MASK				SMB1351_MASK(6, 4)
#define LOW_BATT_VOLTAGE_DET_TH_MASK		SMB1351_MASK(3, 0)

#define VARIOUS_FUNC_3_REG			0x11
#define SAFETY_TIMER_EN_MASK			SMB1351_MASK(7, 6)
#define BLOCK_SUSPEND_DURING_VBATT_LOW_BIT	BIT(5)
#define TIMEOUT_SEL_FOR_APSD_BIT		BIT(4)
#define SDP_SUSPEND_BIT				BIT(3)
#define QC_2P1_AUTO_INCREMENT_MODE_BIT		BIT(2)
#define QC_2P1_AUTH_ALGO_BIT			BIT(1)
#define DCD_EN_BIT				BIT(0)

#define HVDCP_BATT_MISSING_CTRL_REG		0x12
#define HVDCP_ADAPTER_SEL_MASK			SMB1351_MASK(7, 6)
#define HVDCP_EN_BIT				BIT(5)
#define HVDCP_AUTO_INCREMENT_LIMIT_BIT		BIT(4)
#define BATT_MISSING_ON_INPUT_PLUGIN_BIT	BIT(3)
#define BATT_MISSING_2P6S_POLLER_BIT		BIT(2)
#define BATT_MISSING_ALGO_BIT			BIT(1)
#define BATT_MISSING_THERM_PIN_SOURCE_BIT	BIT(0)

#define PON_OPTIONS_REG				0x13
#define SYSOK_INOK_POLARITY_BIT			BIT(7)
#define SYSOK_OPTIONS_MASK			SMB1351_MASK(6, 4)
#define INPUT_MISSING_POLLER_CONFIG_BIT		BIT(3)
#define VBATT_LOW_DISABLED_OR_RESET_STATE_BIT	BIT(2)
#define QC_2P1_AUTH_ALGO_IRQ_EN_BIT		BIT(0)

#define OTG_MODE_POWER_OPTIONS_REG		0x14
#define ADAPTER_CONFIG_MASK			SMB1351_MASK(7, 6)
#define CONTINUOUS_MODE_BIT			BIT(7)
#define MAP_HVDCP_BIT				BIT(5)
#define SDP_LOW_BATT_FORCE_USB5_OVER_USB1_BIT	BIT(4)
#define OTG_HICCUP_MODE_BIT			BIT(2)
#define INPUT_CURRENT_LIMIT_MASK		SMB1351_MASK(1, 0)

#define CHARGER_I2C_CTRL_REG			0x15
#define FULLON_MODE_EN_BIT			BIT(7)
#define I2C_HS_MODE_EN_BIT			BIT(6)
#define SYSON_LDO_OUTPUT_SEL_BIT		BIT(5)
#define VBATT_TRACKING_VOLTAGE_DIFF_BIT		BIT(4)
#define DISABLE_AFVC_WHEN_ENTER_TAPER_BIT	BIT(3)
#define VCHG_IINV_BIT				BIT(2)
#define AFVC_OVERRIDE_BIT			BIT(1)
#define SYSOK_PIN_CONFIG_BIT			BIT(0)

#define VERSION_REG				0x2E
#define VERSION_MASK				BIT(1)

/* Command registers */
#define CMD_I2C_REG				0x30
#define CMD_RELOAD_BIT				BIT(7)
#define CMD_BQ_CFG_ACCESS_BIT			BIT(6)

#define CMD_INPUT_LIMIT_REG			0x31
#define CMD_OVERRIDE_BIT			BIT(7)
#define CMD_SUSPEND_MODE_BIT			BIT(6)
#define CMD_INPUT_CURRENT_MODE_BIT		BIT(3)
#define CMD_INPUT_CURRENT_MODE_APSD		0
#define CMD_INPUT_CURRENT_MODE_CMD		0x08
#define CMD_USB_2_3_SEL_BIT			BIT(2)
#define CMD_USB_2_MODE				0
#define CMD_USB_3_MODE				0x4
#define CMD_USB_1_5_AC_CTRL_MASK		SMB1351_MASK(1, 0)
#define CMD_USB_100_MODE			0
#define CMD_USB_500_MODE			0x2
#define CMD_USB_AC_MODE				0x1

#define CMD_CHG_REG				0x32
#define CMD_DISABLE_THERM_MONITOR_BIT		BIT(4)
#define CMD_TURN_OFF_STAT_PIN_BIT		BIT(3)
#define CMD_PRE_TO_FAST_EN_BIT			BIT(2)
#define CMD_CHG_EN_BIT				BIT(1)
#define CMD_CHG_DISABLE				0
#define CMD_CHG_ENABLE				0x2
#define CMD_OTG_EN_BIT				BIT(0)

#define CMD_DEAD_BATT_REG			0x33
#define CMD_STOP_DEAD_BATT_TIMER_MASK		SMB1351_MASK(7, 0)

#define CMD_HVDCP_REG				0x34
#define CMD_APSD_RE_RUN_BIT			BIT(7)
#define CMD_FORCE_HVDCP_2P0_BIT			BIT(5)
#define CMD_HVDCP_MODE_MASK			SMB1351_MASK(5, 0)
#define CMD_FORCE_HVDCP_3P0_BIT			BIT(4)
#define CMD_DECREMENT200_BIT			BIT(2)
#define CMD_INCREMENT200_BIT			BIT(0)

/* Status registers */
#define STATUS_0_REG				0x36
#define STATUS_AICL_BIT				BIT(7)
#define STATUS_INPUT_CURRENT_LIMIT_MASK		SMB1351_MASK(6, 5)
#define STATUS_DCIN_INPUT_CURRENT_LIMIT_MASK	SMB1351_MASK(4, 0)

#define STATUS_1_REG				0x37
#define STATUS_INPUT_RANGE_MASK			SMB1351_MASK(7, 4)
#define STATUS_INPUT_USB_BIT			BIT(0)

#define STATUS_2_REG				0x38
#define STATUS_FAST_CHG_BIT			BIT(7)
#define STATUS_HARD_LIMIT_BIT			BIT(6)
#define STATUS_FLOAT_VOLTAGE_MASK		SMB1351_MASK(5, 0)

#define STATUS_3_REG				0x39
#define STATUS_CHG_BIT				BIT(7)
#define STATUS_PRECHG_CURRENT_MASK		SMB1351_MASK(6, 4)
#define STATUS_FAST_CHG_CURRENT_MASK		SMB1351_MASK(3, 0)

#define STATUS_4_REG				0x3A
#define STATUS_OTG_BIT				BIT(7)
#define STATUS_AFVC_BIT				BIT(6)
#define STATUS_DONE_BIT				BIT(5)
#define STATUS_BATT_LESS_THAN_2V_BIT		BIT(4)
#define STATUS_HOLD_OFF_BIT			BIT(3)
#define STATUS_CHG_MASK				SMB1351_MASK(2, 1)
#define STATUS_NO_CHARGING			0
#define STATUS_FAST_CHARGING			0x4
#define STATUS_PRE_CHARGING			0x2
#define STATUS_TAPER_CHARGING			0x6
#define STATUS_CHG_EN_STATUS_BIT		BIT(0)

#define STATUS_5_REG				0x3B
#define STATUS_SOURCE_DETECTED_MASK		SMB1351_MASK(7, 0)
#define STATUS_PORT_CDP				0x80
#define STATUS_PORT_DCP				0x40
#define STATUS_PORT_OTHER			0x20
#define STATUS_PORT_SDP				0x10
#define STATUS_PORT_ACA_A			0x8
#define STATUS_PORT_ACA_B			0x4
#define STATUS_PORT_ACA_C			0x2
#define STATUS_PORT_ACA_DOCK			0x1

#define STATUS_6_REG				0x3C
#define STATUS_DCD_TIMEOUT_BIT			BIT(7)
#define STATUS_DCD_GOOD_DG_BIT			BIT(6)
#define STATUS_OCD_GOOD_DG_BIT			BIT(5)
#define STATUS_RID_ABD_DG_BIT			BIT(4)
#define STATUS_RID_FLOAT_STATE_MACHINE_BIT	BIT(3)
#define STATUS_RID_A_STATE_MACHINE_BIT		BIT(2)
#define STATUS_RID_B_STATE_MACHINE_BIT		BIT(1)
#define STATUS_RID_C_STATE_MACHINE_BIT		BIT(0)

#define STATUS_7_REG				0x3D
#define STATUS_HVDCP_MASK			SMB1351_MASK(4, 0)

#define STATUS_8_REG				0x3E
#define STATUS_USNIN_HV_INPUT_SEL_BIT		BIT(5)
#define STATUS_USBIN_LV_UNDER_INPUT_SEL_BIT	BIT(4)
#define STATUS_USBIN_LV_INPUT_SEL_BIT		BIT(3)

/* Revision register */
#define CHG_REVISION_REG			0x3F
#define GUI_REVISION_MASK			SMB1351_MASK(7, 4)
#define DEVICE_REVISION_MASK			SMB1351_MASK(3, 0)

/* IRQ status registers */
#define IRQ_A_REG				0x40
#define IRQ_HOT_HARD_BIT			BIT(6)
#define IRQ_COLD_HARD_BIT			BIT(4)
#define IRQ_HOT_SOFT_BIT			BIT(2)
#define IRQ_COLD_SOFT_BIT			BIT(0)

#define IRQ_B_REG				0x41
#define IRQ_BATT_TERMINAL_REMOVED_BIT		BIT(6)
#define IRQ_BATT_MISSING_BIT			BIT(4)
#define IRQ_LOW_BATT_VOLTAGE_BIT		BIT(2)
#define IRQ_INTERNAL_TEMP_LIMIT_BIT		BIT(0)

#define IRQ_C_REG				0x42
#define IRQ_PRE_TO_FAST_VOLTAGE_BIT		BIT(6)
#define IRQ_RECHG_BIT				BIT(4)
#define IRQ_TAPER_BIT				BIT(2)
#define IRQ_TERM_BIT				BIT(0)

#define IRQ_D_REG				0x43
#define IRQ_BATT_OV_BIT				BIT(6)
#define IRQ_CHG_ERROR_BIT			BIT(4)
#define IRQ_CHG_TIMEOUT_BIT			BIT(2)
#define IRQ_PRECHG_TIMEOUT_BIT			BIT(0)

#define IRQ_E_REG				0x44
#define IRQ_USBIN_OV_BIT			BIT(6)
#define IRQ_USBIN_UV_BIT			BIT(4)
#define IRQ_AFVC_BIT				BIT(2)
#define IRQ_POWER_OK_BIT			BIT(0)

#define IRQ_F_REG				0x45
#define IRQ_OTG_OVER_CURRENT_BIT		BIT(6)
#define IRQ_OTG_FAIL_BIT			BIT(4)
#define IRQ_RID_BIT				BIT(2)
#define IRQ_OTG_OC_RETRY_BIT			BIT(0)

#define IRQ_G_REG				0x46
#define IRQ_SOURCE_DET_BIT			BIT(6)
#define IRQ_AICL_DONE_BIT			BIT(4)
#define IRQ_AICL_FAIL_BIT			BIT(2)
#define IRQ_CHG_INHIBIT_BIT			BIT(0)

#define IRQ_H_REG				0x47
#define IRQ_IC_LIMIT_STATUS_BIT			BIT(5)
#define IRQ_HVDCP_3_STATUS_BIT			BIT(4)
#define IRQ_HVDCP_AUTH_DONE_BIT			BIT(2)
#define IRQ_WDOG_TIMEOUT_BIT			BIT(0)

/* constants */
#define USB2_MIN_CURRENT_MA			100
#define USB2_MAX_CURRENT_MA			500
#define USB3_MIN_CURRENT_MA			150
#define USB3_MAX_CURRENT_MA			900
#define DCP_MAX_CURRENT_MA			1500
#define SMB1351_IRQ_REG_COUNT			8
#define SMB1351_CHG_PRE_MIN_MA			100
#define SMB1351_CHG_FAST_MIN_MA			1000
#define SMB1351_CHG_FAST_MAX_MA			4500
#define SMB1351_CHG_PRE_SHIFT			5
#define SMB1351_CHG_FAST_SHIFT			4
#define DEFAULT_BATT_CAPACITY			50
#define DEFAULT_BATT_TEMP			250
#define SUSPEND_CURRENT_MA			2
#define CDP_MAX_CURRENT_MA			1500

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
#define BPP_ICL			1000
#define EPP_5W_ICL			510
#define EPP_ICL			1000
#define EPP_15W_ICL			1400
#define BPP_MAX_CURRENT_MA			1000
#define EPP_MAX_CURRENT_MA			1600
#define EPP_5W_MAX_CURRENT_MA			1000
#define EPP_15W_MAX_CURRENT_MA			2600
#endif

#define CHG_ITERM_200MA				0x0
#define CHG_ITERM_300MA				0x04
#define CHG_ITERM_400MA				0x08
#define CHG_ITERM_500MA				0x0C
#define CHG_ITERM_600MA				0x10
#define CHG_ITERM_700MA				0x14

#define OTG_ID_PIN_CTRL_SHIFT			6

#if defined(CONFIG_ARCH_PRIJECT_SIM1FU010) || defined(CONFIG_ARCH_PROJECT_SIM2FW010)
extern int CHARG_STAT;
bool SMB1351_STAT = 0;
EXPORT_SYMBOL(SMB1351_STAT);
#endif

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
extern int IS_EPP;
extern int IS_EPP_15W;
extern bool SOC_95;
#endif

enum otg_control {
	RID_DISABLED_OTG_I2C = 0,
	RID_DISABLED_OTG_PIN,
	RID_ENABLED_OTG_I2C,
	RID_ENABLED_OTG_AUTO,
};

enum reason {
	USER	= BIT(0),
	THERMAL = BIT(1),
	CURRENT = BIT(2),
	SOC	= BIT(3),
	JEITA	= BIT(4),
	BATT_PRES = BIT(5),
	BATT_FC		= BIT(6),
};

enum wakeup_src {
	WAKEUP_SRC_MONITOR = 0,
	WAKEUP_SRC_JEITA,
	WAKEUP_SRC_MAX,
};
#define WAKEUP_SRC_MASK (~(~0 << WAKEUP_SRC_MAX))
static char *pm_batt_supplied_to[] = {
	"bms",
};

enum chip_version {
	SMB_UNKNOWN = 0,
	SMB1350,
	SMB1351,
	SMB_MAX_TYPE,
};
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
enum dev_revison {
	SUM_UNKNOWN = 0,
	SMB1351_1,
	SMB1351_2,
	SMB1351_2_1,
};

enum smb1351_wip_mode {
	WIP_NONE = 0,
	WIP_5W,
	WIP_10W,
	WIP_15W,
};
#endif
static const char *smb1351_version_str[SMB_MAX_TYPE] = {
	[SMB_UNKNOWN] = "Unknown",
	[SMB1350] = "SMB1350",
	[SMB1351] = "SMB1351",
};

static const unsigned int smb1351_extcon_cable[] = {
	EXTCON_USB,
	EXTCON_USB_HOST,
	EXTCON_NONE,
};

struct smb1351_wakeup_source {
	struct wakeup_source *source;
	unsigned long enabled_bitmap;
	spinlock_t ws_lock;
};

struct smb1351_charger {
	struct i2c_client	*client;
	struct device		*dev;

	bool			recharge_disabled;
	int			recharge_mv;
	bool			iterm_disabled;
	int			iterm_ma;
	int			vfloat_mv;
	int			chg_present;
	int			fake_battery_soc;
	bool			chg_autonomous_mode;
	bool			disable_apsd;
	bool			battery_missing;
	const char		*bms_psy_name;
	bool			resume_completed;
	bool			irq_waiting;
	struct delayed_work	chg_remove_work;
	struct delayed_work	hvdcp_det_work;

	/* status tracking */
	bool			batt_full;
	bool			batt_hot;
	bool			batt_cold;
	bool			batt_warm;
	bool			batt_cool;

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	bool			batt_therm_35;
	bool			batt_therm_43;
	bool			quiet_therm_35;
	bool			quiet_therm_40;
	bool			quiet_therm_45;
	enum smb1351_wip_mode	wip_mode;
	struct delayed_work wip_charge_work;
#endif

	int			battchg_disabled_status;
	int			usb_suspended_status;
	int			target_fastchg_current_max_ma;
	int			fastchg_current_max_ma;
	int			workaround_flags;

	bool			bms_controlled_charging;
	bool			apsd_rerun;
	bool			usbin_ov;
	bool			chg_remove_work_scheduled;
	bool			force_hvdcp_2p0;
	bool			force_hvdcp_3p0;
	enum chip_version	version;
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	enum dev_revison	revision;
#endif
	/* psy */
	struct power_supply_desc	usb_psy_d;
	struct power_supply	*usb_psy;
	int			usb_psy_ma;
	struct power_supply	*bms_psy;
	struct power_supply_desc	batt_psy_d;
	struct power_supply	*batt_psy;
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	struct power_supply *wip_psy;
#endif

	struct mutex		irq_complete;

	struct dentry		*debug_root;
	u32			peek_poke_address;

	/* pinctrl parameters */
	const char		*pinctrl_state_name;
	struct pinctrl		*smb_pinctrl;

	/* standalone */
	bool			charger_present;
	struct extcon_dev       *extcon;
	struct extcon_dev       *edev;
	struct regulator	*dpdm_reg;
	enum power_supply_type	charger_type;
	bool			otg_enable;
	int			usb_id_gpio;
	int			usb_id_irq;
	struct smb1351_wakeup_source smb1351_ws;

	int			batt_temp;
	int			batt_cool_ma;
	int			batt_warm_ma;
	int			batt_cool_mv;
	int			batt_warm_mv;

	int			batt_hot_degc;
	int			batt_warm_degc;
	int			batt_cool_degc;
	int			batt_cold_degc;
	int			hot_temp_hysteresis;
	int			cold_temp_hysteresis;
	bool			smb_software_jeita_supported;
	bool			jeita_active;
	int			jeita_ma;
	int			jeita_mv;
	struct			delayed_work discharge_jeita_work; /*normal no charge mode*/
	struct			delayed_work charge_jeita_work; /*charge mode jeita work*/
	struct			alarm jeita_alarm;
	bool			charger_flag;
	bool			batt_present;
	bool			main_charge_set_flag;
	int			batt_capacity;
#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	int icl_manual_adjust_ma;
	int icl_manual_adjust_handled_ma;
	struct mutex data_lock;
	int  usb_chg_ma;
	bool  thermal_cooling_enable;
	int  thermal_cooling_state;
	int  thermal_cooling_chg_ma;
#endif
};

struct smb_irq_info {
	const char		*name;
	int (*smb_irq)(struct smb1351_charger *chip, u8 rt_stat);
	int			high;
	int			low;
};

struct irq_handler_info {
	u8			stat_reg;
	u8			val;
	u8			prev_val;
	struct smb_irq_info	irq_info[4];
};

struct smb1351_charger *this_chip;
extern int parallel_charge_enable(bool enable);

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
static int smb1351_thermal_cooling_init(struct smb1351_charger *chip);
static int smb1351_thermal_cooling_reset(struct smb1351_charger *chip);
static int smb1351_thermal_cooling_check(struct smb1351_charger *chip);
#endif

/* USB input charge current */
static int usb_chg_current[] = {
	500, 685, 1000, 1100, 1200, 1300, 1500, 1600,
	1700, 1800, 2000, 2200, 2500, 3000,
};

static int fast_chg_current[] = {
	1000, 1200, 1400, 1600, 1800, 2000, 2200,
	2400, 2600, 2800, 3000, 3400, 3600, 3800,
	4000, 4640,
};

static int pre_chg_current[] = {
	200, 300, 400, 500, 600, 700,
};

static int smb1351_read_reg(struct smb1351_charger *chip, int reg, u8 *val)
{
	s32 ret;

	pm_stay_awake(chip->dev);
	ret = i2c_smbus_read_byte_data(chip->client, reg);
	if (ret < 0) {
		pr_err("i2c read fail: can't read from %02x: %d\n", reg, ret);
		pm_relax(chip->dev);
		return ret;
	}

	*val = ret;

	pm_relax(chip->dev);
	pr_debug("Reading 0x%02x=0x%02x\n", reg, *val);
	return 0;
}

static int smb1351_write_reg(struct smb1351_charger *chip, int reg, u8 val)
{
	s32 ret;

	pm_stay_awake(chip->dev);
	ret = i2c_smbus_write_byte_data(chip->client, reg, val);
	if (ret < 0) {
		pr_err("i2c write fail: can't write %02x to %02x: %d\n",
			val, reg, ret);
		pm_relax(chip->dev);
		return ret;
	}
	pm_relax(chip->dev);
	pr_debug("Writing 0x%02x=0x%02x\n", reg, val);
	return 0;
}

static int smb1351_masked_write(struct smb1351_charger *chip, int reg,
							u8 mask, u8 val)
{
	s32 rc;
	u8 temp;

	rc = smb1351_read_reg(chip, reg, &temp);
	if (rc) {
		pr_err("read failed: reg=%03X, rc=%d\n", reg, rc);
		return rc;
	}
	temp &= ~mask;
	temp |= val & mask;
	rc = smb1351_write_reg(chip, reg, temp);
	if (rc) {
		pr_err("write failed: reg=%03X, rc=%d\n", reg, rc);
		return rc;
	}
	return 0;
}

static int smb1351_enable_volatile_writes(struct smb1351_charger *chip)
{
	int rc;

	rc = smb1351_masked_write(chip, CMD_I2C_REG, CMD_BQ_CFG_ACCESS_BIT,
							CMD_BQ_CFG_ACCESS_BIT);
	if (rc)
		pr_err("Couldn't write CMD_BQ_CFG_ACCESS_BIT rc=%d\n", rc);

	return rc;
}

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
static int smb1351_aicl_en(struct smb1351_charger *chip, bool enable)
{
	int rc;

	rc = smb1351_masked_write(chip, VARIOUS_FUNC_REG, AICL_EN_BIT,
							enable ? AICL_EN_BIT : 0);
	if (rc)
		pr_err("Couldn't write VARIOUS_FUNC_REG to set AICL, rc=%d\n", rc);

	return rc;
}
#endif

static int smb1351_request_dpdm(struct smb1351_charger *chip, bool enable)
{
	int rc = 0;

	/* fetch the DPDM regulator */
	if (!chip->dpdm_reg && of_get_property(chip->dev->of_node,
				"dpdm-supply", NULL)) {
		chip->dpdm_reg = devm_regulator_get(chip->dev, "dpdm");
		if (IS_ERR(chip->dpdm_reg)) {
			rc = PTR_ERR(chip->dpdm_reg);
			pr_err("Couldn't get dpdm regulator rc=%d\n",
					rc);
			chip->dpdm_reg = NULL;
			return rc;
		}
	}

	if (enable) {
		if (chip->dpdm_reg && !regulator_is_enabled(chip->dpdm_reg)) {
			pr_err("enabling DPDM regulator\n");
			rc = regulator_enable(chip->dpdm_reg);
			if (rc < 0)
				pr_err("Couldn't enable dpdm regulator rc=%d\n",
					rc);
		}
	} else {
		if (chip->dpdm_reg && regulator_is_enabled(chip->dpdm_reg)) {
			pr_err("disabling DPDM regulator\n");
			rc = regulator_disable(chip->dpdm_reg);
			if (rc < 0)
				pr_err("Couldn't disable dpdm regulator rc=%d\n",
					rc);
		}
	}

	return rc;
}

static int smb1351_usb_suspend(struct smb1351_charger *chip, int reason,
					bool suspend)
{
	int rc = 0;
	int suspended;

	suspended = chip->usb_suspended_status;

	pr_debug("reason = %d requested_suspend = %d suspended_status = %d\n",
						reason, suspend, suspended);

	if (!suspend)
		suspended &= ~reason;
	else
		suspended |= reason;

	pr_debug("new suspended_status = %d\n", suspended);

	rc = smb1351_masked_write(chip, CMD_INPUT_LIMIT_REG,
				CMD_SUSPEND_MODE_BIT,
				suspended ? CMD_SUSPEND_MODE_BIT : 0);
	if (rc)
		pr_err("Couldn't suspend rc = %d\n", rc);
	else
		chip->usb_suspended_status = suspended;

	return rc;
}

static int smb1351_battchg_disable(struct smb1351_charger *chip,
					int reason, int disable)
{
	int rc = 0;
	int disabled;

	if (chip->chg_autonomous_mode) {
		pr_debug("Charger in autonomous mode\n");
		return 0;
	}

	disabled = chip->battchg_disabled_status;

	pr_debug("reason = %d requested_disable = %d disabled_status = %d\n",
						reason, disable, disabled);
	if (disable == true)
		disabled |= reason;
	else
		disabled &= ~reason;

	pr_debug("new disabled_status = %d\n", disabled);

	rc = smb1351_masked_write(chip, CMD_CHG_REG, CMD_CHG_EN_BIT,
					disabled ? 0 : CMD_CHG_ENABLE);
	if (rc)
		pr_err("Couldn't %s charging rc=%d\n",
					disable ? "disable" : "enable", rc);
	else
		chip->battchg_disabled_status = disabled;

	return rc;
}

static int smb1351_fastchg_current_set(struct smb1351_charger *chip,
					unsigned int fastchg_current)
{
	int i, rc;
	bool is_pre_chg = false;


	if ((fastchg_current < SMB1351_CHG_PRE_MIN_MA) ||
		(fastchg_current > SMB1351_CHG_FAST_MAX_MA)) {
		pr_err("bad pre_fastchg current mA=%d asked to set\n",
					fastchg_current);
		return -EINVAL;
	}

	/*
	 * fast chg current could not support less than 1000mA
	 * use pre chg to instead for the parallel charging
	 */
	if (fastchg_current < SMB1351_CHG_FAST_MIN_MA) {
		is_pre_chg = true;
		pr_debug("is_pre_chg true, current is %d\n", fastchg_current);
	}

	if (is_pre_chg) {
		/* set prechg current */
		for (i = ARRAY_SIZE(pre_chg_current) - 1; i >= 0; i--) {
			if (pre_chg_current[i] <= fastchg_current)
				break;
		}
		if (i < 0)
			i = 0;
		chip->fastchg_current_max_ma = pre_chg_current[i];
		pr_debug("prechg setting %02x\n", i);

		i = i << SMB1351_CHG_PRE_SHIFT;

		rc = smb1351_masked_write(chip, CHG_OTH_CURRENT_CTRL_REG,
				PRECHG_CURRENT_MASK, i);
		if (rc)
			pr_err("Couldn't write CHG_OTH_CURRENT_CTRL_REG rc=%d\n",
									rc);

		return smb1351_masked_write(chip, VARIOUS_FUNC_2_REG,
				PRECHG_TO_FASTCHG_BIT, PRECHG_TO_FASTCHG_BIT);
	} else {
		if (chip->version == SMB_UNKNOWN)
			return -EINVAL;

		/* SMB1350 supports FCC upto 2600 mA */
		if (chip->version == SMB1350 && fastchg_current > 2600)
			fastchg_current = 2600;

		/* set fastchg current */
		for (i = ARRAY_SIZE(fast_chg_current) - 1; i >= 0; i--) {
			if (fast_chg_current[i] <= fastchg_current)
				break;
		}
		if (i < 0)
			i = 0;
		chip->fastchg_current_max_ma = fast_chg_current[i];

		i = i << SMB1351_CHG_FAST_SHIFT;
		pr_debug("fastchg limit=%d setting %02x\n",
					chip->fastchg_current_max_ma, i);

		/* make sure pre chg mode is disabled */
		rc = smb1351_masked_write(chip, VARIOUS_FUNC_2_REG,
					PRECHG_TO_FASTCHG_BIT, 0);
		if (rc)
			pr_err("Couldn't write VARIOUS_FUNC_2_REG rc=%d\n", rc);

		return smb1351_masked_write(chip, CHG_CURRENT_CTRL_REG,
					FAST_CHG_CURRENT_MASK, i);
	}
}

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
static int smb1351_chg_current_select(struct smb1351_charger *chip)
{
	int chg_ma=chip->usb_chg_ma;

	if(chip->jeita_active)
		if(chip->jeita_ma<chg_ma)
			chg_ma=chip->jeita_ma;

	if(chip->thermal_cooling_state)
		if(chip->thermal_cooling_chg_ma<chg_ma)
			chg_ma=chip->thermal_cooling_chg_ma;

	pr_err("%d\n", chg_ma);

	return chg_ma;
}

static int smb1351_chg_current_set(struct smb1351_charger *chip)
{
	int chg_ma;

	chg_ma=smb1351_chg_current_select(chip);
	return smb1351_fastchg_current_set(chip, chg_ma);
}
#endif

#define MIN_FLOAT_MV		3500
#define MAX_FLOAT_MV		4500
#define VFLOAT_STEP_MV		20

static int smb1351_float_voltage_set(struct smb1351_charger *chip,
								int vfloat_mv)
{
	u8 temp;

	if ((vfloat_mv < MIN_FLOAT_MV) || (vfloat_mv > MAX_FLOAT_MV)) {
		pr_err("bad float voltage mv =%d asked to set\n", vfloat_mv);
		return -EINVAL;
	}

	temp = (vfloat_mv - MIN_FLOAT_MV) / VFLOAT_STEP_MV;

	return smb1351_masked_write(chip, VFLOAT_REG, VFLOAT_MASK, temp);
}

static int smb1351_iterm_set(struct smb1351_charger *chip, int iterm_ma)
{
	int rc;
	u8 reg;

	if (iterm_ma <= 200)
		reg = CHG_ITERM_200MA;
	else if (iterm_ma <= 300)
		reg = CHG_ITERM_300MA;
	else if (iterm_ma <= 400)
		reg = CHG_ITERM_400MA;
	else if (iterm_ma <= 500)
		reg = CHG_ITERM_500MA;
	else if (iterm_ma <= 600)
		reg = CHG_ITERM_600MA;
	else
		reg = CHG_ITERM_700MA;

	rc = smb1351_masked_write(chip, CHG_OTH_CURRENT_CTRL_REG,
				ITERM_MASK, reg);
	if (rc) {
		pr_err("Couldn't set iterm rc = %d\n", rc);
		return rc;
	}
	/* enable the iterm */
	rc = smb1351_masked_write(chip, CHG_CTRL_REG,
				ITERM_EN_BIT, ITERM_ENABLE);
	if (rc) {
		pr_err("Couldn't enable iterm rc = %d\n", rc);
		return rc;
	}
	return 0;
}

static int smb_chip_get_version(struct smb1351_charger *chip)
{
	u8 ver;
	int rc = 0;

	if (chip->version == SMB_UNKNOWN) {
		rc = smb1351_read_reg(chip, VERSION_REG, &ver);
		if (rc) {
			pr_err("Couldn't read version rc=%d\n", rc);
			return rc;
		}

		/* If bit 1 is set, it is SMB1350 */
		if (ver & VERSION_MASK)
			chip->version = SMB1350;
		else
			chip->version = SMB1351;
	}

	return rc;
}

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
static int smb_chip_get_dev_revision(struct smb1351_charger *chip)
{
	u8 ver;
	int ret = 0;

	ret = smb1351_read_reg(chip, CHG_REVISION_REG, &ver);
	if(ret) {
		pr_err("Couldn't read revision  ret=%d\n", ret);
		return ret;
	}
	if ((ver & DEVICE_REVISION_MASK) == 0x0) {
		chip->revision = SMB1351_1;
	} else if ((ver & DEVICE_REVISION_MASK) == 0x1) {
		chip->revision = SMB1351_2;
	} else if ((ver & DEVICE_REVISION_MASK) == 0x3) {
		chip->revision = SMB1351_2_1;
	}

	return ret;
}
#endif
static int rerun_apsd(struct smb1351_charger *chip)
{
	int rc;

	pr_debug("Reruning APSD\nDisabling APSD\n");

	rc = smb1351_masked_write(chip, CMD_HVDCP_REG, CMD_APSD_RE_RUN_BIT,
						CMD_APSD_RE_RUN_BIT);
	if (rc)
		pr_err("Couldn't re-run APSD algo\n");

	return 0;
}

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
int smb1351_rerun_apsd(void)
{
	int rc;

	if (this_chip->charger_type == POWER_SUPPLY_TYPE_WIRELESS) {
		pr_err("smb1351_rerun_apsd\n");
		rc = smb1351_masked_write(this_chip, CMD_HVDCP_REG, CMD_APSD_RE_RUN_BIT,
							CMD_APSD_RE_RUN_BIT);
		if (rc)
			pr_err("Couldn't re-run APSD algo\n");
	}
	return 0;
}
EXPORT_SYMBOL_GPL(smb1351_rerun_apsd);

void smb1351_update_present_status(int present)
{
	this_chip->chg_present = present;
	pr_info("this_chip->chg_present=%d\n", this_chip->chg_present);
}
EXPORT_SYMBOL_GPL(smb1351_update_present_status);
#endif

static int smb1351_usb_notify(struct smb1351_charger *chip, bool attach)
{
	union extcon_property_value val;
	int ret = 0;

	if (IS_ERR_OR_NULL(chip->extcon)) {
		dev_err(chip->dev, "extcon is err or null, ret = %d\n",
				PTR_ERR(chip->extcon));
		return PTR_ERR(chip->extcon);
	}

	val.intval = attach;
	extcon_set_property(chip->extcon, EXTCON_USB,
			EXTCON_PROP_USB_SS, val);

	if (!IS_ERR_OR_NULL(chip->edev)) {
		ret = extcon_get_property(chip->edev, EXTCON_USB,
				EXTCON_PROP_USB_TYPEC_POLARITY, &val);
		if (ret < 0)
			dev_err(chip->dev, "get TYPEC_POLARITY failed, ret = %d\n", ret);
	}

	extcon_set_property(chip->extcon, EXTCON_USB,
			EXTCON_PROP_USB_TYPEC_POLARITY, val);

	extcon_set_state_sync(chip->extcon, EXTCON_USB, attach);

	dev_err(chip->dev, "notify usb_device %s, TYPEC_POLARITY(%d)\n",
			attach ? "attach" : "detect", val.intval);

	return 0;
}

static int smb1351_usb_host_notify(struct smb1351_charger *chip, bool attach)
{
	union extcon_property_value val;
	int ret = 0;

	if (IS_ERR_OR_NULL(chip->extcon)) {
		dev_err(chip->dev, "extcon is err or null, ret = %d\n",
				PTR_ERR(chip->extcon));
		return PTR_ERR(chip->extcon);
	}

	val.intval = attach;
	extcon_set_property(chip->extcon, EXTCON_USB_HOST,
			EXTCON_PROP_USB_SS, val);

	if (!IS_ERR_OR_NULL(chip->edev)) {
		ret = extcon_get_property(chip->edev, EXTCON_USB_HOST,
				EXTCON_PROP_USB_TYPEC_POLARITY, &val);
		if (ret < 0)
			dev_err(chip->dev, "get TYPEC_POLARITY Failed, ret = %d\n", ret);
	}

	extcon_set_property(chip->extcon, EXTCON_USB_HOST,
			EXTCON_PROP_USB_TYPEC_POLARITY, val);

	extcon_set_state_sync(chip->extcon, EXTCON_USB_HOST, attach);

	dev_err(chip->dev, "notify usb_host %s, TYPEC_POLARITY(%d)\n",
			attach ? "attach" : "detect", val.intval);

	return 0;
}

/*2021-11-12  397 fix start*/
int smb1351_vbus_set(u8 status)
{
	int rc = 0;
	pr_err("panloong smb1351 status=%d\n", status);
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	rc = smb1351_masked_write(this_chip, OTG_TLIM_CTRL_REG, OTG_OC_LIMIT_MASK, 0);
	if (rc < 0)
		pr_err("Failed to set OTG limit\n");
	else
		pr_err("SMB1351 OTG set limit\n");
#endif
	rc = smb1351_masked_write(this_chip, CMD_CHG_REG, CMD_OTG_EN_BIT,
				status ? CMD_OTG_EN_BIT : 0);
	if (rc < 0)
		pr_err("Failed to %s OTG\n", status ? "disable" : "enable");
	else
		pr_err("SMB1351 Vbus is %s\n",  status ? "ON" : "OFF");

	smb1351_usb_host_notify(this_chip, status ? true : false);

	return rc;
}
EXPORT_SYMBOL(smb1351_vbus_set);
/*2021-11-12  397 fix end*/

static int smb1351_parse_jeita_dt(struct device *dev, struct smb1351_charger *chip)
{
    struct device_node *np = dev->of_node;
	int ret;

	ret = of_property_read_u32(np,"qcom,jeita-hot-degc",
						&chip->batt_hot_degc);
    if(ret) {
		pr_err("Failed to read qcom,jeita-hot-degc\n");
		return ret;
	}

	ret = of_property_read_u32(np,"qcom,jeita-warm-degc",
						&chip->batt_warm_degc);
    if(ret) {
		pr_err("Failed to read qcom,jeita-warm-degc\n");
		return ret;
	}

	ret = of_property_read_u32(np,"qcom,jeita-cool-degc",
						&chip->batt_cool_degc);
    if(ret) {
		pr_err("Failed to read qcom,jeita-cool-degc\n");
		return ret;
	}
	ret = of_property_read_u32(np,"qcom,jeita-cold-degc",
						&chip->batt_cold_degc);
    if(ret) {
		pr_err("Failed to read qcom,jeita-cold-degc\n");
		return ret;
	}

	ret = of_property_read_u32(np,"qcom,jeita-hot-hysteresis",
						&chip->hot_temp_hysteresis);
    if(ret) {
		pr_err("Failed to read qcom,jeita-hot-hysteresis\n");
		return ret;
	}

	ret = of_property_read_u32(np,"qcom,jeita-cold-hysteresis",
						&chip->cold_temp_hysteresis);
    if(ret) {
		pr_err("Failed to read qcom,jeita-cold-hysteresis\n");
		return ret;
	}

	ret = of_property_read_u32(np,"qcom,jeita-cool-ma",
						&chip->batt_cool_ma);
    if(ret) {
		pr_err("Failed to read qcom,jeita-cool-ma\n");
		return ret;
	}

	ret = of_property_read_u32(np,"qcom,jeita-cool-mv",
						&chip->batt_cool_mv);
    if(ret) {
		pr_err("Failed to read qcom,jeita-cool-mv\n");
		return ret;
	}

	ret = of_property_read_u32(np,"qcom,jeita-warm-ma",
						&chip->batt_warm_ma);
    if(ret) {
		pr_err("Failed to read qcom,jeita-warm-ma\n");
		return ret;
	}

	ret = of_property_read_u32(np,"qcom,jeita-warm-mv",
						&chip->batt_warm_mv);
    if(ret) {
		pr_err("Failed to read qcom,jeita-warm-mv\n");
		return ret;
	}

	chip->smb_software_jeita_supported =
		of_property_read_bool(np,"qcom,software-jeita-supported");

	return 0;
}

static void smb1351_init_jeita(struct smb1351_charger *chip)
{

	chip->batt_temp = -EINVAL;

	/* set default value in case of dts read fail */
	chip->batt_hot_degc = 500;
	chip->batt_warm_degc = 450;
	chip->batt_cool_degc = 150;
	chip->batt_cold_degc = 0;

	chip->hot_temp_hysteresis = 50;
	chip->cold_temp_hysteresis = 50;

	chip->batt_cool_ma = 1000;
	chip->batt_cool_mv = 4100;
	chip->batt_warm_ma = 1000;
	chip->batt_warm_mv = 4100;

	/* DTS setting will overwrite above default value */
	smb1351_parse_jeita_dt(&chip->client->dev, chip);
}

static int smb1351_set_usb_chg_current(struct smb1351_charger *chip,int current_ma);
static int smb1351_get_prop_batt_voltage_now(struct smb1351_charger *chip);
static void smb1351_check_jeita(struct smb1351_charger *chip)
{
	union power_supply_propval ret = {0, };
	bool last_hot, last_warm, last_cool, last_cold;
	bool chg_disabled_jeita, jeita_hot_cold;
	//get battery temp to charger jeta work
	int rc;

	power_supply_get_property(chip->bms_psy,
					POWER_SUPPLY_PROP_TEMP, &ret);
	chip->batt_temp = ret.intval;
	if ((chip->batt_temp <= 0) && (smb1351_get_prop_batt_voltage_now(chip) <= 0)) {//-EINVAL
		pr_err("%s,%d NOT real bat Just test!!", __func__, __LINE__);
		chip->batt_temp = 250;
	}
	//chip->batt_temp = 460;
pr_err("%s bat temp:%d", __func__,chip->batt_temp);
	last_hot = chip->batt_hot;
	last_warm = chip->batt_warm;
	last_cool = chip->batt_cool;
	last_cold = chip->batt_cold;

	if (chip->batt_temp >= chip->batt_hot_degc) {/* HOT 50 */
		if (!chip->batt_hot) {
			chip->batt_hot  = true;
			chip->batt_warm = false;
			chip->batt_cool = false;
			chip->batt_cold = false;
			chip->jeita_ma = 0;
			chip->jeita_mv = 0;
		}
	} else if (chip->batt_temp >= chip->batt_warm_degc) {/* WARM 45 */
		if (!chip->batt_hot ||
			(chip->batt_temp < chip->batt_hot_degc - chip->hot_temp_hysteresis)){
			chip->batt_hot  = false;
			chip->batt_warm = true;
			chip->batt_cool = false;
			chip->batt_cold = false;
			chip->jeita_mv = chip->batt_warm_mv;
			chip->jeita_ma = chip->batt_warm_ma;
		}
	} else if (chip->batt_temp < chip->batt_cold_degc) {/* COLD 0 */
		if (!chip->batt_cold) {
			chip->batt_hot  = false;
			chip->batt_warm = false;
			chip->batt_cool = false;
			chip->batt_cold = true;
			chip->jeita_ma = 0;
			chip->jeita_mv = 0;
		}
	} else if (chip->batt_temp < chip->batt_cool_degc) {/* COOL 15 */
		if (!chip->batt_cold ||
			(chip->batt_temp > chip->batt_cold_degc + chip->cold_temp_hysteresis)) {
			chip->batt_hot  = false;
			chip->batt_warm = false;
			chip->batt_cool = true;
			chip->batt_cold = false;
			chip->jeita_mv = chip->batt_cool_mv;
			chip->jeita_ma = chip->batt_cool_ma;
		}
	} else {/* NORMAL */
		chip->batt_hot  = false;
		chip->batt_warm = false;
		chip->batt_cool = false;
		chip->batt_cold = false;
		chip->jeita_ma = chip->usb_psy_ma;
	}

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	if (chip->batt_temp > 350)
		chip->batt_therm_35 = true;
	else if (chip->batt_therm_35 && chip->batt_temp < 320)
		chip->batt_therm_35 = false;
	pr_err("batt_therm_35 is %d\n", chip->batt_therm_35);

	if (chip->batt_temp > 430)
		chip->batt_therm_43 = true;
	else if (chip->batt_therm_43 && chip->batt_temp < 400)
		chip->batt_therm_43 = false;
	pr_err("batt_therm_43 is %d\n", chip->batt_therm_43);
#endif

	chip->jeita_active = chip->batt_cool || chip->batt_hot ||
			   chip->batt_cold || chip->batt_warm;

	if (((last_cold != chip->batt_cold) || (last_warm != chip->batt_warm) ||
		(last_cool != chip->batt_cool) || (last_hot != chip->batt_hot)) &&
		(chip->charger_type != POWER_SUPPLY_TYPE_USB)) {
		smb1351_set_usb_chg_current(chip, chip->jeita_ma);
			power_supply_changed(chip->batt_psy);
	} else if (chip->batt_hot || chip->batt_cold) { /*continuely update event */
			power_supply_changed(chip->batt_psy);
	} else if (chip->charger_flag) {
		chip->charger_flag = false;
		smb1351_set_usb_chg_current(chip, chip->usb_psy_ma);
			power_supply_changed(chip->batt_psy);
	}

	jeita_hot_cold = chip->jeita_active && (chip->batt_hot || chip->batt_cold);
	chg_disabled_jeita = !!(chip->battchg_disabled_status & JEITA);
	if (jeita_hot_cold ^ chg_disabled_jeita) {
		rc = smb1351_battchg_disable(chip, JEITA, jeita_hot_cold);
		if (rc) {
		pr_err("Unable to %s battery charging. rc=%d\n",
			chip->battchg_disabled_status ? "disable" : "enable", rc);
		}
		parallel_charge_enable(0);
	}
}

/*int smb1351_reset_watchdog_timer(struct smb1351_charger *chip)
{
	int rc;
	rc = smb1351_masked_write(chip, WDOG_SAFETY_TIMER_CTRL_REG,
				WDOG_TIMER_EN_BIT, 1);
	if (rc)
		pr_err("Couldn't disable watchdog rc = %d\n", rc);

	return rc;
}*/

static void smb1351_wakeup_src_init(struct smb1351_charger* chip)
{
	spin_lock_init(&chip->smb1351_ws.ws_lock);
	chip->smb1351_ws.source = wakeup_source_register(NULL, "smb1351");
}

static void smb1351_wakeup_src_deinit(struct smb1351_charger* chip)
{
	wakeup_source_unregister(chip->smb1351_ws.source);
}

static void smb1351_stay_awake(struct smb1351_wakeup_source *source,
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

static int calculate_jeita_poll_interval(struct smb1351_charger* chip)
{
	int interval;

	if (chip->batt_hot || chip->batt_cold)
		interval = 5;
	else if (chip->batt_warm || chip->batt_cool)
		interval = 10;
	else
		interval = 15;
	return interval;
}

static enum alarmtimer_restart smb1351_jeita_alarm_cb(struct alarm *alarm,
							ktime_t now)
{
	struct smb1351_charger *chip = container_of(alarm,
			struct smb1351_charger, jeita_alarm);
	unsigned long ns;

	pr_debug("\n");
	smb1351_stay_awake(&chip->smb1351_ws, WAKEUP_SRC_JEITA);
	schedule_delayed_work(&chip->charge_jeita_work, HZ/2);

	ns = calculate_jeita_poll_interval(chip) * 1000000000LL;
//	alarm_forward_now(alarm, ns_to_ktime(ns));
	alarm_start_relative(alarm, ns_to_ktime(ns));
	return ALARMTIMER_RESTART;
}

static int smb1351_get_prop_batt_present(struct smb1351_charger *chip);
static void smb1351_check_batt_pres(struct smb1351_charger *chip)
{
	int ret = 0;
	bool chg_disabled_pres;

	ret = smb1351_get_prop_batt_present(chip);
	if (!ret) {
		chg_disabled_pres = !!(chip->battchg_disabled_status & BATT_PRES);
		if (chg_disabled_pres ^ !chip->batt_present) {
			ret = smb1351_battchg_disable(chip, BATT_PRES, !chip->batt_present);
			if (ret) {
				pr_err("failed to %s charging, ret = %d\n",
						chip->batt_present ? "disable" : "enable",
						ret);
			}
			power_supply_changed(chip->batt_psy);
			power_supply_changed(chip->usb_psy);
		}
	}
	if(chip->batt_capacity == 100) {
		chip->batt_full = true;
		power_supply_changed(chip->batt_psy);
		power_supply_changed(chip->usb_psy);
	}
}

static int smb1351_get_prop_batt_status(struct smb1351_charger *chip);
static void smb1351_check_batt_full(struct smb1351_charger *chip)
{
	int ret = 0;
	bool chg_disabled_fc;

	ret = smb1351_get_prop_batt_status(chip);
	if (!ret) {
		chg_disabled_fc = !!(chip->battchg_disabled_status & BATT_FC);
		if (chg_disabled_fc ^ chip->batt_full) {
			ret = smb1351_battchg_disable(chip, BATT_FC, chip->batt_full);
			if (ret) {
				pr_err("failed to %s charging, ret = %d\n",
						chip->batt_full ? "disable" : "enable",
						ret);
			}
			power_supply_changed(chip->batt_psy);
			power_supply_changed(chip->usb_psy);
		}
	}
}
#if 0
static void smb1351_dump_fg_reg(struct smb1351_charger *chip)
{
	union power_supply_propval val = {0,};
	static int dump_cnt;

	if (++dump_cnt >= (FG_LOG_INTERVAL / calculate_jeita_poll_interval(eta))) {
		dump_cnt = 0;
		val.intval = 0;
		power_supply_set_property(chip->bms_psy,
				POWER_SUPPLY_PROP_UPDATE_NOW, &val);
	}
}
#else
static void smb1351_dump_fg_reg(struct smb1351_charger *chip)
{

}
#endif

static void smb1351_relax(struct smb1351_wakeup_source *source,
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

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
static int smb1351_get_quiet_therm_temp(int *temp);
static int smb1351_get_prop_batt_temp(struct smb1351_charger *chip);
static struct power_supply *get_wip_psy(struct smb1351_charger *chip);

static void smb1351_update_charge_power(struct smb1351_charger *chip)
{
	int rc;
	rc = smb1351_fastchg_current_set(chip,
			chip->usb_chg_ma);
	if (rc)
		pr_err("Couldn't set fastchg current rc=%d\n", rc);
	smb1351_aicl_en(chip, false);
	rc = smb1351_set_usb_chg_current(chip, chip->usb_psy_ma);
	if (rc < 0)
		pr_err("Failed to set USB current rc=%d\n", rc);
	smb1351_aicl_en(chip, true);
}

static int smb1351_get_quiet_therm_level(struct smb1351_charger *chip)
{
	int temp, rc;
	rc = smb1351_get_quiet_therm_temp(&temp);
	if (rc)
		return -1;

	if (temp > 35000)
		chip->quiet_therm_35 = true;
	else if (chip->quiet_therm_35 && temp < 32000)
		chip->quiet_therm_35 = false;
	pr_err("quiet_therm_35 is %d\n", chip->quiet_therm_35);

	if (temp > 40000)
		chip->quiet_therm_40 = true;
	else if (chip->quiet_therm_40 && temp < 37000)
		chip->quiet_therm_40 = false;
	pr_err("quiet_therm_40 is %d\n", chip->quiet_therm_40);

	if (temp > 45000)
		chip->quiet_therm_45 = true;
	else if (chip->quiet_therm_45 && temp < 42000)
		chip->quiet_therm_45 = false;
	pr_err("quiet_therm_45 is %d\n", chip->quiet_therm_45);

	return 0;
}

static void smb1351_wip_charge_work(struct work_struct *work)
{
	struct smb1351_charger *chip = container_of(work,struct smb1351_charger,
			wip_charge_work.work);
	union power_supply_propval pval = {0,};
	int quiet_therm_temp, bat_temp;

	smb1351_get_quiet_therm_temp(&quiet_therm_temp);
	bat_temp = smb1351_get_prop_batt_temp(chip);
	pr_err("smb1351_wip_charge_work quiet_therm_temp=%d bat_temp=%d\n", quiet_therm_temp, bat_temp);
	if (bat_temp < 400 && quiet_therm_temp < 42000
			&& get_wip_psy(chip)) {
		pval.intval = 1;
		power_supply_set_property(chip->wip_psy,
               POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &pval);
		pr_err("set wip input_current_limit = 1\n");
	} else {
		pr_err("wip input_current_limit = 0 yet\n");
		schedule_delayed_work(&chip->wip_charge_work, msecs_to_jiffies(10000));
	}
}
#endif

static int smb1351_get_prop_batt_capacity(struct smb1351_charger *chip);
static void smb1351_charge_jeita_workfunc(struct work_struct *work)
{
	struct smb1351_charger *chip = container_of(work,
			struct smb1351_charger, charge_jeita_work.work);
#if defined(CONFIG_ARCH_PRIJECT_SIM1FU010) || defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	int rc = 0;
#endif
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	union power_supply_propval pval = {0,};
	enum smb1351_wip_mode last_wip_mode;
	bool last_jeita_active = chip->jeita_active;
#endif

	//smb1351_reset_watchdog_timer(chip);
	smb1351_check_batt_pres(chip);
	smb1351_check_batt_full(chip);
	smb1351_dump_fg_reg(chip);

	smb1351_check_jeita(chip);
	//smb1351_dump_status(chip);

#ifdef CONFIG_ARCH_PRIJECT_SIM1FU010
	chip->batt_capacity = smb1351_get_prop_batt_capacity(chip);
	if (ETA696X_STAT) {
		if (((chip->charger_type == POWER_SUPPLY_TYPE_USB_HVDCP) ||
		 (chip->charger_type == POWER_SUPPLY_TYPE_USB_DCP)) && (chip->chg_present)) {
			if ((chip->batt_capacity >= 95) && (!chip->main_charge_set_flag)) {
				chip->main_charge_set_flag = true;
				rc = smb1351_battchg_disable(chip, SOC, true);
				if (rc) pr_err("Couldn't disable charging  rc = %d\n", rc);
				else	pr_err("smb1351 stop when soc >= 95");
			}
			parallel_charge_enable(1);
		}
		else	parallel_charge_enable(0);
	}
#elif defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	chip->batt_capacity = smb1351_get_prop_batt_capacity(chip);
	smb1351_get_quiet_therm_level(chip);
	last_wip_mode = chip->wip_mode;
	if (ETA696X_STAT && !(chip->battchg_disabled_status & USER)) {
		if ((((chip->charger_type == POWER_SUPPLY_TYPE_USB_HVDCP)
		    || (chip->charger_type == POWER_SUPPLY_TYPE_USB_DCP)) && (chip->chg_present))
			|| (chip->charger_type == POWER_SUPPLY_TYPE_WIRELESS && IS_EPP)) {
			if (chip->batt_capacity >= 95) {
				SOC_95 = true;
				if (!chip->main_charge_set_flag) {
					chip->main_charge_set_flag = true;
					rc = smb1351_battchg_disable(chip, SOC, true);
					if (rc) pr_err("Couldn't disable charging  rc = %d\n", rc);
					else	pr_err("smb1351 stop when soc >= 95");
					if (chip->charger_type == POWER_SUPPLY_TYPE_WIRELESS) {
						chip->wip_mode = WIP_5W;
						chip->usb_psy_ma = EPP_5W_ICL;
						chip->usb_chg_ma = EPP_5W_MAX_CURRENT_MA;
						smb1351_update_charge_power(chip);
					}
				}
				if (chip->charger_type == POWER_SUPPLY_TYPE_WIRELESS &&
						(chip->batt_therm_43 || chip->quiet_therm_45))
					parallel_charge_enable(0);
				else
					parallel_charge_enable(1);
			} else {
				SOC_95 = false;
				if (chip->charger_type == POWER_SUPPLY_TYPE_WIRELESS) {
					parallel_charge_enable(0);
					if (chip->batt_therm_43 || chip->quiet_therm_45) {
						chip->wip_mode = WIP_NONE;
						chip->usb_psy_ma = EPP_5W_ICL;
						chip->usb_chg_ma = EPP_5W_MAX_CURRENT_MA;
					} else if (chip->batt_therm_35 || chip->quiet_therm_40) {
						chip->wip_mode = WIP_5W;
						chip->usb_psy_ma = EPP_5W_ICL;
						chip->usb_chg_ma = EPP_5W_MAX_CURRENT_MA;
					} else if (!IS_EPP_15W || chip->quiet_therm_35) {
						chip->wip_mode = WIP_10W;
						chip->usb_psy_ma = EPP_ICL;
						chip->usb_chg_ma = EPP_MAX_CURRENT_MA;
					} else {
						chip->wip_mode = WIP_15W;
						chip->usb_psy_ma = EPP_15W_ICL;
						chip->usb_chg_ma = EPP_15W_MAX_CURRENT_MA;
					}
					pr_err("last wip mode is %d, now is %d jeita_active is %d\n",
							last_wip_mode, chip->wip_mode, chip->jeita_active);
					if (chip->wip_mode == WIP_NONE && get_wip_psy(chip)) {
						pval.intval = 0;
						power_supply_set_property(chip->wip_psy,
								POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &pval);
						schedule_delayed_work(&chip->wip_charge_work, msecs_to_jiffies(10000));
					} else if ((last_wip_mode != chip->wip_mode || last_jeita_active) && !chip->jeita_active)
						smb1351_update_charge_power(chip);
				} else
					parallel_charge_enable(1);
			}
		}
		else	parallel_charge_enable(0);
	}
#endif
#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	if(chip->charger_type != POWER_SUPPLY_TYPE_WIRELESS) {
		smb1351_thermal_cooling_check(chip);
	}
#endif
	smb1351_relax(&chip->smb1351_ws, WAKEUP_SRC_JEITA);

}
static int smb1351_hw_init(struct smb1351_charger *chip)
{
	int rc;
	u8 reg = 0, mask = 0;

	/* configure smb_pinctrl to enable irqs */
	if (chip->pinctrl_state_name) {
		chip->smb_pinctrl = pinctrl_get_select(chip->dev,
						chip->pinctrl_state_name);
		if (IS_ERR(chip->smb_pinctrl)) {
			pr_err("Could not get/set %s pinctrl state rc = %ld\n",
						chip->pinctrl_state_name,
						PTR_ERR(chip->smb_pinctrl));
			return PTR_ERR(chip->smb_pinctrl);
		}
	}

	/*
	 * If the charger is pre-configured for autonomous operation,
	 * do not apply additional settings
	 */
	if (chip->chg_autonomous_mode) {
		pr_debug("Charger configured for autonomous mode\n");
		return 0;
	}

	rc = smb_chip_get_version(chip);
	if (rc) {
		pr_err("Couldn't get version rc = %d\n", rc);
		return rc;
	}

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	rc = smb_chip_get_dev_revision(chip);
	if(rc) {
		pr_err("Couldn't get dev_revison rc = %d\n", rc);
		return rc;
	}
#endif
	rc = smb1351_enable_volatile_writes(chip);
	if (rc) {
		pr_err("Couldn't configure volatile writes rc=%d\n", rc);
		return rc;
	}

	/* Disable watchdog */
	rc = smb1351_masked_write(chip, WDOG_SAFETY_TIMER_CTRL_REG,
				WDOG_TIMER_EN_BIT, 0);
	if (rc) {
		pr_err("Couldn't disable watchdog rc = %d\n", rc);
		return rc;
	}

	/* enable/disable charging by suspending usb */
	rc = smb1351_usb_suspend(chip, USER, chip->usb_suspended_status);
	if (rc) {
		pr_err("Unable to %ssuspend usb. rc=%d\n",
			chip->usb_suspended_status ? "" : "un-", rc);
		return rc;
	}

	/* enable/disable battery charging */
	rc = smb1351_battchg_disable(chip, USER, chip->battchg_disabled_status);
	if (rc) {
		pr_err("Unable to %s battery charging. rc=%d\n",
			chip->battchg_disabled_status ? "disable" : "enable",
									rc);
		return rc;
	}

	/* setup battery missing source */
	reg = BATT_MISSING_THERM_PIN_SOURCE_BIT;
	mask = BATT_MISSING_THERM_PIN_SOURCE_BIT;
	rc = smb1351_masked_write(chip, HVDCP_BATT_MISSING_CTRL_REG,
								mask, reg);
	if (rc) {
		pr_err("Couldn't set HVDCP_BATT_MISSING_CTRL_REG rc=%d\n", rc);
		return rc;
	}
	/* setup defaults for CHG_PIN_EN_CTRL_REG */
	reg = EN_BY_I2C_0_DISABLE | USBCS_CTRL_BY_I2C | CHG_ERR_BIT |
		APSD_DONE_BIT | LED_BLINK_FUNC_BIT;
	mask = EN_PIN_CTRL_MASK | USBCS_CTRL_BIT | CHG_ERR_BIT |
		APSD_DONE_BIT | LED_BLINK_FUNC_BIT;
	rc = smb1351_masked_write(chip, CHG_PIN_EN_CTRL_REG, mask, reg);
	if (rc) {
		pr_err("Couldn't set CHG_PIN_EN_CTRL_REG rc=%d\n", rc);
		return rc;
	}
	/* setup USB 2.0/3.0 detection and USB 500/100 command polarity */
	reg = USB_2_3_MODE_SEL_BY_I2C | USB_CMD_POLARITY_500_1_100_0;
	mask = USB_2_3_MODE_SEL_BIT | USB_5_1_CMD_POLARITY_BIT;
	rc = smb1351_masked_write(chip, CHG_OTH_CURRENT_CTRL_REG, mask, reg);
	if (rc) {
		pr_err("Couldn't set CHG_OTH_CURRENT_CTRL_REG rc=%d\n", rc);
		return rc;
	}
	/* setup USB suspend, AICL and APSD  */
#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	reg = SUSPEND_MODE_CTRL_BY_I2C | AICL_EN_BIT | AICL_DET_TH_BIT;
#else
	reg = SUSPEND_MODE_CTRL_BY_I2C | AICL_EN_BIT;
#endif
	if (!chip->disable_apsd)
		reg |= APSD_EN_BIT;
#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	mask = SUSPEND_MODE_CTRL_BIT | AICL_EN_BIT | APSD_EN_BIT | AICL_DET_TH_BIT;
#else
	mask = SUSPEND_MODE_CTRL_BIT | AICL_EN_BIT | APSD_EN_BIT;
#endif
	rc = smb1351_masked_write(chip, VARIOUS_FUNC_REG, mask, reg);
	if (rc) {
		pr_err("Couldn't set VARIOUS_FUNC_REG rc=%d\n",	rc);
		return rc;
	}
	/* Fault and Status IRQ configuration */
	reg = INPUT_OVLO_BIT | INPUT_UVLO_BIT;
	//HOT_COLD_HARD_LIMIT_BIT | HOT_COLD_SOFT_LIMIT_BIT | AICL_DONE_FAIL_BIT
	rc = smb1351_write_reg(chip, FAULT_INT_REG, reg);
	if (rc) {
		pr_err("Couldn't set FAULT_INT_REG rc=%d\n", rc);
		return rc;
	}
	reg = BATT_MISSING_BIT | FAST_TERM_TAPER_RECHG_INHIBIT_BIT;
	//CHG_OR_PRECHG_TIMEOUT_BIT | BATT_OVP_BIT | BATT_LOW_BIT
	if (chip->otg_enable)
		reg = reg | RID_CHANGE_BIT;
	rc = smb1351_write_reg(chip, STATUS_INT_REG, reg);
	if (rc) {
		pr_err("Couldn't set STATUS_INT_REG rc=%d\n", rc);
		return rc;
	}
	/* setup THERM Monitor */
	rc = smb1351_masked_write(chip, THERM_A_CTRL_REG,
			THERM_MONITOR_BIT, THERM_MONITOR_EN);
	if (rc) {
		pr_err("Couldn't set THERM_A_CTRL_REG rc=%d\n",	rc);
		return rc;
	}
	/* set the fast charge current limit */
	rc = smb1351_fastchg_current_set(chip,
			chip->target_fastchg_current_max_ma);
	if (rc) {
		pr_err("Couldn't set fastchg current rc=%d\n", rc);
		return rc;
	}

	/* set the float voltage */
	if (chip->vfloat_mv != -EINVAL) {
		rc = smb1351_float_voltage_set(chip, chip->vfloat_mv);
		if (rc) {
			pr_err("Couldn't set float voltage rc = %d\n", rc);
			return rc;
		}
	}

	/* set iterm */
	if (chip->iterm_ma != -EINVAL) {
		if (chip->iterm_disabled) {
			pr_err("Error: Both iterm_disabled and iterm_ma set\n");
			return -EINVAL;
		}
		rc = smb1351_iterm_set(chip, chip->iterm_ma);
		if (rc) {
			pr_err("Couldn't set iterm rc = %d\n", rc);
			return rc;
		}
	} else  if (chip->iterm_disabled) {
		rc = smb1351_masked_write(chip, CHG_CTRL_REG,
					ITERM_EN_BIT, ITERM_DISABLE);
		if (rc) {
			pr_err("Couldn't set iterm rc = %d\n", rc);
			return rc;
		}
	}

	/* set recharge-threshold */
	if (chip->recharge_mv != -EINVAL) {
		if (chip->recharge_disabled) {
			pr_err("Error: Both recharge_disabled and recharge_mv set\n");
			return -EINVAL;
		}

		reg = AUTO_RECHG_ENABLE;
		if (chip->recharge_mv > 50)
			reg |= AUTO_RECHG_TH_100MV;
		else
			reg |= AUTO_RECHG_TH_50MV;

		rc = smb1351_masked_write(chip, CHG_CTRL_REG,
				AUTO_RECHG_BIT |
				AUTO_RECHG_TH_BIT, reg);
		if (rc) {
			pr_err("Couldn't set rechg-cfg rc = %d\n", rc);
			return rc;
		}
	} else if (chip->recharge_disabled) {
		rc = smb1351_masked_write(chip, CHG_CTRL_REG,
				AUTO_RECHG_BIT,
				AUTO_RECHG_DISABLE);
		if (rc) {
			pr_err("Couldn't disable auto-rechg rc = %d\n", rc);
			return rc;
		}
	}

	if (chip->otg_enable) {
		/* Configure OTG/ID pin control: RID enabled, OTG I2C control */
		rc = smb1351_masked_write(chip, OTG_USBIN_AICL_CTRL_REG,
				OTG_ID_PIN_CTRL_MASK,
				RID_ENABLED_OTG_I2C << OTG_ID_PIN_CTRL_SHIFT);
		if (rc) {
			pr_err("Couldn't configure RID enable rc = %d\n", rc);
			return rc;
		}
	}

	rc = smb1351_masked_write(chip, PON_OPTIONS_REG,
				QC_2P1_AUTH_ALGO_IRQ_EN_BIT,
				QC_2P1_AUTH_ALGO_IRQ_EN_BIT);
	if (rc) {
		pr_err("Couldn't enable QC2P1 algo auth irq rc = %d\n", rc);
		return rc;
	}

	/* enable continuous mode */
	rc = smb1351_masked_write(chip, OTG_MODE_POWER_OPTIONS_REG,
				CONTINUOUS_MODE_BIT, CONTINUOUS_MODE_BIT);
	if (rc) {
		pr_err("couldn't write to OTG_MODE_POWER_OPTIONS_REG rc= %d\n",
									rc);
		return rc;
	}

	/* set the voltage range to 5V-12V */
	rc = smb1351_masked_write(chip, FLEXCHARGER_REG,
					CHG_CONFIG_MASK,
					CHARGER_CONFIG_5_12V_BIT);
	if (rc) {
		pr_err("couldn't write to FLEXCHARGER_REG rc= %d\n", rc);
		return rc;
	}

	/* Enable HVDCP-QC2/3 */
	rc = smb1351_masked_write(chip, HVDCP_BATT_MISSING_CTRL_REG,
				HVDCP_EN_BIT, HVDCP_EN_BIT);
	if (rc) {
		pr_err("Couldn't enable hvdcp  rc = %d\n", rc);
		return rc;
	}

	rc = smb1351_read_reg(chip, IRQ_G_REG, &reg);
	if (rc) {
		pr_err("Couldn't read IRQ_G_REG rc = %d\n", rc);
		return rc;
	}

	/* To detect HVDCP, rerun APSD only if DCP is detected */
	if (reg & IRQ_SOURCE_DET_BIT) {
		rc = smb1351_read_reg(chip, STATUS_5_REG, &reg);
		if (rc) {
			pr_err("Couldn't read STATUS_5 rc = %d\n", rc);
			return rc;
		}

		if (reg & STATUS_PORT_DCP)
			rerun_apsd(chip);
	}
/*2021-11-12  397 fix start*/
	/* stat pin set */
	mask = STAT_OUTPUT_POLARITY_BIT | STAT_OUTPUT_MODE_BIT;
	rc = smb1351_masked_write(chip, CHG_STAT_TIMERS_CTRL_REG, mask, 0);
	if (rc) {
		pr_err("Couldn't set stat pin  rc = %d\n", rc);
		return rc;
	}

	rc = smb1351_masked_write(chip, VARIOUS_FUNC_2_REG, STAT_PIN_CONFIG_BIT, 0);
	if (rc) {
		pr_err("Couldn't set stat pin config rc = %d\n", rc);
		return rc;
	}
/*2021-11-12  397 fix end*/
	chip->main_charge_set_flag = false;
	return rc;
}

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
static struct power_supply *get_wip_psy(struct smb1351_charger *chip)
{
	if (chip->wip_psy)
		return chip->wip_psy;
	chip->wip_psy = power_supply_get_by_name("rx1619");
	if (!chip->wip_psy) {
		pr_err("wip psy not found\n");
	}
	return chip->wip_psy;
}
#endif

static enum power_supply_property smb1351_battery_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
/*2021-11-12  397 fix start*/
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
/*2021-11-12  397 fix end*/
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
//	POWER_SUPPLY_PROP_FULL_LEVEL_DIS_BATT_CHG,
	POWER_SUPPLY_PROP_INPUT_POWER_LIMIT,
#endif
};

static int smb1351_get_prop_batt_status(struct smb1351_charger *chip)
{
	int rc;
	u8 reg = 0;

	if (chip->batt_full)
		return POWER_SUPPLY_STATUS_FULL;

	if((chip->main_charge_set_flag) && (chip->batt_capacity < 100))
		return POWER_SUPPLY_STATUS_CHARGING;

	if(chip->chg_present && chip->apsd_rerun) {
		pr_debug("apsd rerunning\n");
		return POWER_SUPPLY_STATUS_CHARGING;
	}

	rc = smb1351_read_reg(chip, STATUS_4_REG, &reg);
	if (rc) {
		pr_err("Couldn't read STATUS_4 rc = %d\n", rc);
		return POWER_SUPPLY_STATUS_UNKNOWN;
	}

	pr_debug("STATUS_4_REG(0x3A)=%x\n", reg);

	if (reg & STATUS_HOLD_OFF_BIT)
		return POWER_SUPPLY_STATUS_NOT_CHARGING;

	if ((reg & STATUS_CHG_MASK) || (chip->charger_type == POWER_SUPPLY_TYPE_USB_HVDCP)
			|| (chip->charger_type == POWER_SUPPLY_TYPE_USB_DCP))
		return POWER_SUPPLY_STATUS_CHARGING;

	return POWER_SUPPLY_STATUS_DISCHARGING;
}

static int smb1351_get_prop_batt_present(struct smb1351_charger *chip)
{
	return !chip->battery_missing;
}
/*2021-11-12  397 fix start*/
static int smb1351_get_prop_batt_voltage_now(struct smb1351_charger *chip)
{
	union power_supply_propval ret = {0, };

	if (chip->bms_psy) {
		power_supply_get_property(chip->bms_psy,
				POWER_SUPPLY_PROP_VOLTAGE_NOW, &ret);
		return ret.intval;
	}

	return 0;
}
/*2021-11-12  397 fix end*/
static int smb1351_get_prop_batt_capacity(struct smb1351_charger *chip)
{
	union power_supply_propval ret = {0, };

	if (chip->fake_battery_soc >= 0)
		return chip->fake_battery_soc;

	if (chip->bms_psy) {
		power_supply_get_property(chip->bms_psy,
				POWER_SUPPLY_PROP_CAPACITY, &ret);
/*2021-11-12  397 fix start*/
#if defined(CONFIG_ARCH_PRIJECT_SIM1FU010) || defined(CONFIG_ARCH_PROJECT_SIM2FW010)
		if (smb1351_get_prop_batt_voltage_now(chip) != 0)
#endif
/*2021-11-12  397 fix end*/
		return ret.intval;
	}
	pr_debug("return DEFAULT_BATT_CAPACITY\n");
	return DEFAULT_BATT_CAPACITY;
}

static int smb1351_get_prop_batt_temp(struct smb1351_charger *chip)
{
	union power_supply_propval ret = {0, };

	if (chip->bms_psy) {
		power_supply_get_property(chip->bms_psy,
				POWER_SUPPLY_PROP_TEMP, &ret);
		return ret.intval;
	}

	pr_debug("return default temperature\n");
	return DEFAULT_BATT_TEMP;
}

static int smb1351_get_prop_charge_type(struct smb1351_charger *chip)
{
	int rc;
	u8 reg = 0;

	rc = smb1351_read_reg(chip, STATUS_4_REG, &reg);
	if (rc) {
		pr_err("Couldn't read STATUS_4 rc = %d\n", rc);
		return POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
	}

	if((chip->main_charge_set_flag) && (chip->batt_capacity < 100))
		return POWER_SUPPLY_CHARGE_TYPE_FAST;

	pr_debug("STATUS_4_REG(0x3A)=%x\n", reg);

	reg &= STATUS_CHG_MASK;

	if ((reg == STATUS_FAST_CHARGING) || (chip->charger_type == POWER_SUPPLY_TYPE_USB_HVDCP)
			|| (chip->charger_type == POWER_SUPPLY_TYPE_USB_DCP))
		return POWER_SUPPLY_CHARGE_TYPE_FAST;
	else if (reg == STATUS_TAPER_CHARGING)
		return POWER_SUPPLY_CHARGE_TYPE_ADAPTIVE;
	else if (reg == STATUS_PRE_CHARGING)
		return POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
	else
		return POWER_SUPPLY_CHARGE_TYPE_NONE;
}

static int smb1351_get_prop_batt_health(struct smb1351_charger *chip)
{
	union power_supply_propval ret = {0, };

	if (chip->smb_software_jeita_supported) {
		if (chip->jeita_active) {
			if (chip->batt_hot)
				ret.intval = POWER_SUPPLY_HEALTH_OVERHEAT;
			else if (chip->batt_cold)
				ret.intval = POWER_SUPPLY_HEALTH_COLD;
			else if (chip->batt_warm)
				ret.intval = POWER_SUPPLY_HEALTH_WARM;
			else if (chip->batt_cool)
				ret.intval = POWER_SUPPLY_HEALTH_COOL;
			else
				ret.intval = POWER_SUPPLY_HEALTH_GOOD;
		} else {
			ret.intval = POWER_SUPPLY_HEALTH_GOOD;
		}
	} else {/* get health status from gauge */
		power_supply_get_property(chip->bms_psy,
					POWER_SUPPLY_PROP_HEALTH, &ret);
	}

	return ret.intval;
}

static int smb1351_set_usb_chg_current(struct smb1351_charger *chip,
							int current_ma)
{
	int i, rc = 0;
	u8 reg = 0, mask = 0;

	pr_err("USB current_ma = %d\n", current_ma);

	if (chip->chg_autonomous_mode) {
		pr_debug("Charger in autonomous mode\n");
		return 0;
	}

	/* set suspend bit when urrent_ma <= 2 */
	if (current_ma <= SUSPEND_CURRENT_MA) {
		smb1351_usb_suspend(chip, CURRENT, true);
		pr_debug("USB suspend\n");
		return 0;
	}

	if (current_ma > SUSPEND_CURRENT_MA &&
			current_ma < USB2_MIN_CURRENT_MA)
		current_ma = USB2_MIN_CURRENT_MA;

	if (current_ma == USB2_MIN_CURRENT_MA) {
		/* USB 2.0 - 100mA */
		reg = CMD_USB_2_MODE | CMD_USB_100_MODE;
	} else if (current_ma == USB3_MIN_CURRENT_MA) {
		/* USB 3.0 - 150mA */
		reg = CMD_USB_3_MODE | CMD_USB_100_MODE;
	} else if (current_ma == USB2_MAX_CURRENT_MA) {
		/* USB 2.0 - 500mA */
		reg = CMD_USB_2_MODE | CMD_USB_500_MODE;
	} else if (current_ma == USB3_MAX_CURRENT_MA) {
		/* USB 3.0 - 900mA */
		reg = CMD_USB_3_MODE | CMD_USB_500_MODE;
	} else if (current_ma > USB2_MAX_CURRENT_MA) {
		/* HC mode  - if none of the above */
		reg = CMD_USB_AC_MODE;
		if (chip->jeita_active) {
			current_ma = chip->jeita_ma;
			rc = smb1351_battchg_disable(chip, JEITA, false);
			if (rc) {
				pr_err("Unable to %s battery charging. rc=%d\n",
				chip->battchg_disabled_status ? "disable" : "enable", rc);
			}
		#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
			if(chip->thermal_cooling_state)
				rc = smb1351_chg_current_set(chip);
			else
		#endif
			rc = smb1351_fastchg_current_set(chip, current_ma);
			if (rc) {
				pr_err("Couldn't set fastchg current rc=%d\n", rc);
			}
		pr_err("USB current_ma 1 = %d\n", current_ma);
		}

		for (i = ARRAY_SIZE(usb_chg_current) - 1; i >= 0; i--) {
			if (usb_chg_current[i] <= current_ma)
				break;
		}
		if (i < 0)
			i = 0;
		rc = smb1351_masked_write(chip, CHG_CURRENT_CTRL_REG,
						AC_INPUT_CURRENT_LIMIT_MASK, i);
		if (rc) {
			pr_err("Couldn't set input mA rc=%d\n", rc);
			return rc;
		}
	}
	/* control input current mode by command */
	reg |= CMD_INPUT_CURRENT_MODE_CMD;
	mask = CMD_INPUT_CURRENT_MODE_BIT | CMD_USB_2_3_SEL_BIT |
		CMD_USB_1_5_AC_CTRL_MASK;
	rc = smb1351_masked_write(chip, CMD_INPUT_LIMIT_REG, mask, reg);
	if (rc) {
		pr_err("Couldn't set charging mode rc = %d\n", rc);
		return rc;
	}

	/* unset the suspend bit here */
	smb1351_usb_suspend(chip, CURRENT, false);

	return rc;
}

static int smb1351_select_input_current_limit(struct smb1351_charger *chip)
{
	int icl_ma=chip->usb_psy_ma;

	if(chip->jeita_active)
		if(chip->jeita_ma<icl_ma)
			icl_ma=chip->jeita_ma;

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	if(chip->icl_manual_adjust_ma)
		if(chip->icl_manual_adjust_ma<icl_ma)
			icl_ma=chip->icl_manual_adjust_ma;
#endif

	pr_err("%d\n", icl_ma);
	return icl_ma;
}

static int smb1351_set_input_current_limit(struct smb1351_charger *chip)
{
	int icl_ma;

	icl_ma=smb1351_select_input_current_limit(chip);
	return smb1351_set_usb_chg_current(chip, icl_ma);
}

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
static int smb1351_get_usb_chg_current(struct smb1351_charger *chip, int *current_ma)
{
	int rc = 0;
	u8 reg = 0;

	rc=smb1351_read_reg(chip, CMD_INPUT_LIMIT_REG, &reg);
	if (rc) {
		pr_err("read failed: reg=%02X, rc=%d\n", CMD_INPUT_LIMIT_REG, rc);
		return rc;
	}
	if((reg&CMD_USB_1_5_AC_CTRL_MASK)==CMD_USB_100_MODE) {
		if((reg&CMD_USB_2_3_SEL_BIT)==CMD_USB_2_MODE)
			*current_ma=USB2_MIN_CURRENT_MA;
		else
			*current_ma=USB3_MIN_CURRENT_MA;
	} else if((reg&CMD_USB_1_5_AC_CTRL_MASK)==CMD_USB_500_MODE) {
		if((reg&CMD_USB_2_3_SEL_BIT)==CMD_USB_2_MODE)
			*current_ma=USB2_MAX_CURRENT_MA;
		else
			*current_ma=USB3_MAX_CURRENT_MA;
	} else {
		rc=smb1351_read_reg(chip, CHG_CURRENT_CTRL_REG, &reg);
		if (rc) {
			pr_err("read failed: reg=%02X, rc=%d\n", CHG_CURRENT_CTRL_REG, rc);
			return rc;
		}
		reg&=AC_INPUT_CURRENT_LIMIT_MASK;
		if(reg>=ARRAY_SIZE(usb_chg_current)){
			pr_err("reg error %d\n",reg);
			return -1;
		}
		*current_ma=usb_chg_current[reg];
	}

	return 0;
}
#endif

static char *smb1351_usb_supplicants[] = {
	"bms",
};

static enum power_supply_usb_type smb1351_usb_psy_supported_types[] = {
	POWER_SUPPLY_USB_TYPE_UNKNOWN,
	POWER_SUPPLY_USB_TYPE_SDP,
	POWER_SUPPLY_USB_TYPE_DCP,
	POWER_SUPPLY_USB_TYPE_CDP,
	POWER_SUPPLY_USB_TYPE_ACA,
};

static enum power_supply_property smb1351_usb_properties[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
};

static void smb1351_update_desc_type(struct smb1351_charger *chip)
{
	switch (chip->charger_type) {
	case POWER_SUPPLY_TYPE_USB_CDP:
	case POWER_SUPPLY_TYPE_USB_DCP:
	case POWER_SUPPLY_TYPE_USB:
	case POWER_SUPPLY_TYPE_USB_ACA:
		chip->usb_psy_d.type = chip->charger_type;
		break;
	case POWER_SUPPLY_TYPE_USB_HVDCP:
		chip->usb_psy_d.type = POWER_SUPPLY_TYPE_USB_DCP;
		break;
	default:
		chip->usb_psy_d.type = POWER_SUPPLY_TYPE_USB;
		break;
	}
}

static void smb1351_get_usb_type(struct smb1351_charger *chip,
				union power_supply_propval *val)
{
	switch (chip->charger_type) {
	case POWER_SUPPLY_TYPE_USB_CDP:
		val->intval = POWER_SUPPLY_USB_TYPE_CDP;
		break;
	case POWER_SUPPLY_TYPE_USB_DCP:
		val->intval = POWER_SUPPLY_USB_TYPE_DCP;
		break;
	case POWER_SUPPLY_TYPE_USB:
		val->intval = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	case POWER_SUPPLY_TYPE_USB_ACA:
		val->intval = POWER_SUPPLY_USB_TYPE_ACA;
		break;
	case POWER_SUPPLY_TYPE_USB_HVDCP:
		val->intval = POWER_SUPPLY_USB_TYPE_DCP;
		break;
	default:
		val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		break;
	}
}

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
static void smb_get_prop_model_name(struct smb1351_charger *chip,
				union power_supply_propval *val)
{
	switch(chip->revision) {
	case SMB1351_1:
		val->strval = "smb1351-1-0";
		break;
	case SMB1351_2:
		val->strval = "smb1351-2-0";
		break;
	case SMB1351_2_1:
		val->strval = "smb1351-2-1";
		break;
	default:
		val->strval = "UNKNOWN";
		break;
	}
}
#endif
static int smb1351_usb_get_property(struct power_supply *psy,
		enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct smb1351_charger *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = chip->usb_psy_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = chip->chg_present;
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = chip->chg_present && !chip->usb_suspended_status;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		smb1351_get_usb_type(chip, val);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int smb1351_usb_set_property(struct power_supply *psy,
				  enum power_supply_property psp,
				  const union power_supply_propval *val)
{
	struct smb1351_charger *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		chip->usb_psy_ma = val->intval / 1000;
		smb1351_enable_volatile_writes(chip);
		smb1351_set_usb_chg_current(chip, chip->usb_psy_ma);
		break;
	default:
		return -EINVAL;
	}

	power_supply_changed(psy);
	return 0;
}

static int smb1351_usb_is_writeable(struct power_supply *psy,
					enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return 1;
	default:
		break;
	}

	return 0;
}

static int smb1351_batt_property_is_writeable(struct power_supply *psy,
					enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CAPACITY:
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
//	case POWER_SUPPLY_PROP_FULL_LEVEL_DIS_BATT_CHG:
	case POWER_SUPPLY_PROP_INPUT_POWER_LIMIT:
#endif
		return 1;
	default:
		break;
	}
	return 0;
}

static int smb1351_battery_set_property(struct power_supply *psy,
					enum power_supply_property prop,
					const union power_supply_propval *val)
{
	int rc;
	struct smb1351_charger *chip = power_supply_get_drvdata(psy);

	switch (prop) {
	case POWER_SUPPLY_PROP_STATUS:
		if (!chip->bms_controlled_charging)
			return -EINVAL;
		switch (val->intval) {
		case POWER_SUPPLY_STATUS_FULL:
			rc = smb1351_battchg_disable(chip, SOC, true);
			if (rc) {
				pr_err("Couldn't disable charging  rc = %d\n",
									rc);
			} else {
				chip->batt_full = true;
				pr_debug("status = FULL, batt_full = %d\n",
							chip->batt_full);
			}
			break;
		case POWER_SUPPLY_STATUS_DISCHARGING:
			chip->batt_full = false;
			power_supply_changed(chip->batt_psy);
			pr_debug("status = DISCHARGING, batt_full = %d\n",
							chip->batt_full);
			break;
		case POWER_SUPPLY_STATUS_CHARGING:
			rc = smb1351_battchg_disable(chip, SOC, false);
			if (rc) {
				pr_err("Couldn't enable charging rc = %d\n",
									rc);
			} else {
				chip->batt_full = false;
				pr_debug("status = CHARGING, batt_full = %d\n",
							chip->batt_full);
			}
			break;
		default:
			return -EINVAL;
		}
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		smb1351_usb_suspend(chip, USER, !val->intval);
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		chip->fake_battery_soc = val->intval;
		power_supply_changed(chip->batt_psy);
		break;
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
//	case POWER_SUPPLY_PROP_FULL_LEVEL_DIS_BATT_CHG:
	case POWER_SUPPLY_PROP_INPUT_POWER_LIMIT:
		if(val->intval) {
			rc = smb1351_battchg_disable(chip, USER, !val->intval);
			if (rc) {
				pr_err("Couldn't %sable charging  rc = %d\n",
							val->intval ? "en" : "dis", rc);
			}
			if (ETA696X_STAT && !chip->battchg_disabled_status) {
				if (((chip->charger_type == POWER_SUPPLY_TYPE_USB_HVDCP)
					|| (chip->charger_type == POWER_SUPPLY_TYPE_USB_DCP)) && (chip->chg_present)) {
					msleep(1000);
					parallel_charge_enable(1);
				}
			}
		} else {
			if (ETA696X_STAT)
				parallel_charge_enable(0);
			msleep(100);
			rc = smb1351_battchg_disable(chip, USER, !val->intval);
			if (rc) {
				pr_err("Couldn't %sable charging  rc = %d\n",
							val->intval ? "en" : "dis", rc);
			}
		}
		break;
#endif
	default:
		return -EINVAL;
	}

	return 0;
}

static int smb1351_get_batt_current_now(struct smb1351_charger *chip)
{
	union power_supply_propval ret = {0, };

	if (chip->bms_psy) {
		power_supply_get_property(chip->bms_psy,
				POWER_SUPPLY_PROP_CURRENT_NOW, &ret);
		return ret.intval;
	}

	return 0;
}

static int smb1351_get_batt_charge_full(struct smb1351_charger *chip)
{
	union power_supply_propval ret = {0, };

	if (chip->bms_psy) {
		power_supply_get_property(chip->bms_psy,
				POWER_SUPPLY_PROP_CHARGE_FULL, &ret);
		return ret.intval;
	}

	return 0;
}

static int smb1351_get_batt_charge_full_design(struct smb1351_charger *chip)
{
	union power_supply_propval ret = {0, };

	if (chip->bms_psy) {
		power_supply_get_property(chip->bms_psy,
				POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN, &ret);
		return ret.intval;
	}

	return 0;
}

static int smb1351_battery_get_property(struct power_supply *psy,
				       enum power_supply_property prop,
				       union power_supply_propval *val)
{
	struct smb1351_charger *chip = power_supply_get_drvdata(psy);

	switch (prop) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = smb1351_get_prop_batt_status(chip);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = smb1351_get_prop_batt_present(chip);
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = smb1351_get_prop_batt_capacity(chip);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = !chip->usb_suspended_status;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = smb1351_get_prop_charge_type(chip);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = smb1351_get_prop_batt_health(chip);
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = smb1351_get_prop_batt_temp(chip);
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
		smb_get_prop_model_name(chip, val);
#else
		val->strval = "smb1351";
#endif
		break;
/*2021-11-12  397 fix start*/
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = smb1351_get_prop_batt_voltage_now(chip);
		break;
/*2021-11-12  397 fix end*/
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = 4900000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = smb1351_get_batt_current_now(chip);
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = smb1351_get_batt_charge_full(chip);
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = smb1351_get_batt_charge_full_design(chip);
		break;
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
//	case POWER_SUPPLY_PROP_FULL_LEVEL_DIS_BATT_CHG:
	case POWER_SUPPLY_PROP_INPUT_POWER_LIMIT:
		val->intval = chip->battchg_disabled_status ? 0 : 1;
		break;
#endif
	default:
		return -EINVAL;
	}
	return 0;
}

static void smb1351_hvdcp_det_work(struct work_struct *work)
{
	int rc;
	u8 reg;
	struct smb1351_charger *chip = container_of(work,
						struct smb1351_charger,
						hvdcp_det_work.work);

	rc = smb1351_read_reg(chip, STATUS_7_REG, &reg);
	if (rc) {
		pr_err("Couldn't read STATUS_7_REG rc == %d\n", rc);
		goto end;
	}
	pr_debug("STATUS_7_REG = 0x%02X\n", reg);

	if (reg & STATUS_HVDCP_MASK) {
		rc = smb1351_read_reg(chip, IRQ_H_REG, &reg);

		if (!rc && (reg & IRQ_HVDCP_3_STATUS_BIT))
			pr_debug("HVDCP_3 is detected\n");
	}
end:
	pm_relax(chip->dev);
}

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
#define SMB1351_ICL_MANUAL_ADJUST_MIN_MA  500
static int smb1351_icl_manual_adjust_post(struct smb1351_charger *chip)
{
	int rc;

	mutex_lock(&chip->data_lock);
	chip->icl_manual_adjust_ma=chip->icl_manual_adjust_handled_ma;
	mutex_unlock(&chip->data_lock);
	pr_err("icl_manual_adjust_ma=%d\n",chip->icl_manual_adjust_ma);
	rc=smb1351_set_input_current_limit(chip);
	if(rc){
		pr_err("rc=%d\n",rc);
		return rc;
	}

	return 0;
}

static int smb1351_icl_manual_adjust_pre(struct smb1351_charger *chip, int set_ma, int reduce_ma)
{
	int	curr_icl_ma;
	int rc;

	if(set_ma<0 || reduce_ma<0)
		return -1;

	rc=smb1351_get_usb_chg_current(chip,&curr_icl_ma);
	if(rc)
		return rc;
	if(curr_icl_ma <= set_ma){
		pr_err("curr_icl_ma:%d,set_ma:%d\n",curr_icl_ma,set_ma);
		return -1;
	}
	rc=smb1351_set_usb_chg_current(chip, set_ma);
	if(rc){
		pr_err("rc=%d\n",rc);
	}
	pr_err("curr_icl_ma=%d,set_ma=%d\n",curr_icl_ma,set_ma);

	mutex_lock(&chip->data_lock);
	chip->icl_manual_adjust_ma=set_ma;

	if(0 == chip->icl_manual_adjust_handled_ma) {
		chip->icl_manual_adjust_handled_ma=chip->usb_psy_ma;
	}
	if(curr_icl_ma > chip->icl_manual_adjust_handled_ma)
		pr_err("icl is boosted unknown\n");
	else
		chip->icl_manual_adjust_handled_ma-=reduce_ma;
	if(chip->icl_manual_adjust_handled_ma<SMB1351_ICL_MANUAL_ADJUST_MIN_MA)
		chip->icl_manual_adjust_handled_ma=SMB1351_ICL_MANUAL_ADJUST_MIN_MA;
	mutex_unlock(&chip->data_lock);
	pr_err("reduce_ma=%d,icl_manual_adjust_handled_ma=%d\n",reduce_ma,chip->icl_manual_adjust_handled_ma);

	return 0;
}

extern int (*smb1351_icl_manual_adjust_fp)(int stage, int set_ma, int reduce_ma);
static int smb1351_icl_manual_adjust_extern(int stage,  int set_ma, int reduce_ma)
{
	struct smb1351_charger *chip=this_chip;
	int rc=0;

	if(!chip || !SMB1351_STAT){
		pr_err("not ready\n");
		return -1;
	}

	if(0==stage)
		rc=smb1351_icl_manual_adjust_pre(chip, set_ma, reduce_ma);
	else if(1==stage)
		rc=smb1351_icl_manual_adjust_post(chip);
	else {
		int icl_manual_adjust_ma;
		mutex_lock(&chip->data_lock);
		icl_manual_adjust_ma=chip->icl_manual_adjust_ma;
		chip->icl_manual_adjust_ma=0;
		chip->icl_manual_adjust_handled_ma=0;
		mutex_unlock(&chip->data_lock);
		if(icl_manual_adjust_ma) {
			pr_err("smb1351_icl_manual_adjust_reset");
			rc=smb1351_set_input_current_limit(chip);
			if(rc){
				pr_err("rc=%d\n",rc);
			}
		}
	}

	return rc;
}

static int smb1351_icl_manual_adjust_init(struct smb1351_charger *chip)
{
	pr_err("\n");

	mutex_init(&chip->data_lock);

	mutex_lock(&chip->data_lock);
	chip->icl_manual_adjust_ma=0;
	chip->icl_manual_adjust_handled_ma=0;
	mutex_unlock(&chip->data_lock);

	smb1351_icl_manual_adjust_fp = smb1351_icl_manual_adjust_extern;

	return 0;
}

static int smb1351_icl_manual_adjust_deinit(struct smb1351_charger *chip)
{
	pr_err("\n");

	mutex_lock(&chip->data_lock);
	chip->icl_manual_adjust_ma=0;
	chip->icl_manual_adjust_handled_ma=0;
	mutex_unlock(&chip->data_lock);

	mutex_destroy(&chip->data_lock);

	return 0;
}

static int smb1351_icl_manual_adjust_start(struct smb1351_charger *chip)
{
	pr_debug("\n");

	mutex_lock(&chip->data_lock);
	chip->icl_manual_adjust_ma=0;
	chip->icl_manual_adjust_handled_ma=0;
	mutex_unlock(&chip->data_lock);

	return 0;
}

static int smb1351_icl_manual_adjust_stop(struct smb1351_charger *chip)
{
	pr_debug("\n");

	mutex_lock(&chip->data_lock);
	chip->icl_manual_adjust_ma=0;
	chip->icl_manual_adjust_handled_ma=0;
	mutex_unlock(&chip->data_lock);

	return 0;
}
#endif

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
extern bool CC_STAT;
#endif

#define HVDCP_NOTIFY_MS 3500
static int smb1351_apsd_complete_handler(struct smb1351_charger *chip,
						u8 status)
{
	int rc, usb_psy_ma = 0;
	u8 mask = 0;
	u8 reg = 0;
	enum power_supply_type type = POWER_SUPPLY_TYPE_UNKNOWN;
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	union power_supply_propval pval = {0, };
#endif

	/*
	 * If apsd is disabled, charger detection is done by
	 * USB phy driver.
	 */
	if (chip->disable_apsd || chip->usbin_ov) {
		pr_debug("APSD %s, status = %d\n",
			chip->disable_apsd ? "disabled" : "enabled", !!status);
		pr_debug("USBIN ov, status = %d\n", chip->usbin_ov);
		return 0;
	}

	rc = smb1351_read_reg(chip, STATUS_5_REG, &reg);
	if (rc) {
		pr_err("Couldn't read STATUS_5 rc = %d\n", rc);
		return rc;
	}

	pr_debug("STATUS_5_REG(0x3B)=%x\n", reg);

	switch (reg) {
	case STATUS_PORT_ACA_DOCK:
	case STATUS_PORT_ACA_C:
	case STATUS_PORT_ACA_B:
	case STATUS_PORT_ACA_A:
		type = POWER_SUPPLY_TYPE_USB_ACA;
		break;
	case STATUS_PORT_CDP:
		type = POWER_SUPPLY_TYPE_USB_CDP;
		break;
	case STATUS_PORT_DCP:
		type = POWER_SUPPLY_TYPE_USB_DCP;
		break;
	case STATUS_PORT_SDP:
		type = POWER_SUPPLY_TYPE_USB;
		break;
	case STATUS_PORT_OTHER:
		type = POWER_SUPPLY_TYPE_USB_DCP;
		break;
	default:
		type = POWER_SUPPLY_TYPE_USB;
		break;
	}

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	smb1351_thermal_cooling_reset(chip);
#endif

	if (status) {
		chip->chg_present = true;
		pr_debug("APSD complete. USB type detected=%d chg_present=%d\n",
						type, chip->chg_present);
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
		if (type == POWER_SUPPLY_TYPE_USB)
			smb1351_usb_suspend(chip, CURRENT, false);

		if (get_wip_psy(chip)) {
			power_supply_get_property(chip->wip_psy,
					POWER_SUPPLY_PROP_ONLINE, &pval);
			if (pval.intval && type == POWER_SUPPLY_TYPE_USB) {
				chip->charger_type = type = POWER_SUPPLY_TYPE_WIRELESS;
				chip->chg_present = false;
				if (IS_EPP)
					chip->usb_chg_ma = EPP_5W_MAX_CURRENT_MA;
				else
					chip->usb_chg_ma = BPP_MAX_CURRENT_MA;
				if (ETA696X_STAT)
					parallel_charge_enable(0);
			} else
				chip->usb_chg_ma = chip->target_fastchg_current_max_ma;
		}
#endif
		if (!chip->battery_missing && !chip->apsd_rerun) {
			if (type == POWER_SUPPLY_TYPE_USB) {
				smb1351_request_dpdm(chip, false);
				smb1351_request_dpdm(chip, true);
				chip->apsd_rerun = true;
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
				if (!CC_STAT) {
					chip->apsd_rerun = false;
					chip->chg_present = false;
				}
#endif
				rerun_apsd(chip);
				return 0;
			}
		}
		/*
		 * If defined force hvdcp 2p0 property,
		 * we force to hvdcp 2p0 in the APSD handler.
		 */
/*2021-11-12  397 fix start*/
		if ((chip->force_hvdcp_3p0) && (type == POWER_SUPPLY_TYPE_USB_DCP)) {
			pr_debug("Force set to HVDCP 3.0 mode\n");
			mask = CMD_FORCE_HVDCP_3P0_BIT | CMD_DECREMENT200_BIT | CMD_INCREMENT200_BIT;
			reg = CMD_FORCE_HVDCP_3P0_BIT | CMD_DECREMENT200_BIT | CMD_INCREMENT200_BIT;
			smb1351_masked_write(chip, CMD_HVDCP_REG, mask, reg);
			smb1351_masked_write(chip, VARIOUS_FUNC_3_REG,
						QC_2P1_AUTH_ALGO_BIT, QC_2P1_AUTH_ALGO_BIT);
			type = POWER_SUPPLY_TYPE_USB_HVDCP;
		}
		else if ((chip->force_hvdcp_2p0) && (type == POWER_SUPPLY_TYPE_USB_DCP)) {
/*2021-11-12  397 fix end*/
			pr_debug("Force set to HVDCP 2.0 mode\n");
			smb1351_masked_write(chip, VARIOUS_FUNC_3_REG,
						QC_2P1_AUTH_ALGO_BIT, 0);
			smb1351_masked_write(chip, CMD_HVDCP_REG,
						CMD_FORCE_HVDCP_2P0_BIT,
						CMD_FORCE_HVDCP_2P0_BIT);
			type = POWER_SUPPLY_TYPE_USB_HVDCP;
		} else if (type == POWER_SUPPLY_TYPE_USB_DCP) {
			pr_debug("schedule hvdcp detection worker\n");
			pm_stay_awake(chip->dev);
			schedule_delayed_work(&chip->hvdcp_det_work,
					msecs_to_jiffies(HVDCP_NOTIFY_MS));
		}

		chip->charger_type = type;
		if (type == POWER_SUPPLY_TYPE_USB || type == POWER_SUPPLY_TYPE_USB_CDP) {
			smb1351_usb_notify(chip, true);
		}
		chip->apsd_rerun = false;

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
		rc = smb1351_fastchg_current_set(chip,
				chip->usb_chg_ma);
		if (rc) {
			pr_err("Couldn't set fastchg current rc=%d\n", rc);
			return rc;
		}
#endif
		/* set the charge current as required */
		if (chip->charger_type == POWER_SUPPLY_TYPE_USB)
			usb_psy_ma = USB2_MAX_CURRENT_MA;//usb mode 500mA
		else if (chip->charger_type == POWER_SUPPLY_TYPE_USB_CDP)
			usb_psy_ma = CDP_MAX_CURRENT_MA;
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
		else if (chip->charger_type == POWER_SUPPLY_TYPE_WIRELESS) {
			if (IS_EPP)
				usb_psy_ma = EPP_5W_ICL;
			else
				usb_psy_ma = BPP_ICL;
			chip->wip_mode = WIP_5W;
		}
#endif
		else { /* DCP */
/*2021-11-12  397 fix start*/
#if defined(CONFIG_ARCH_PRIJECT_SIM1FU010)
			usb_psy_ma = chip->target_fastchg_current_max_ma;
#else
			usb_psy_ma = DCP_MAX_CURRENT_MA;
#endif
		}
/*2021-11-12  397 fix end*/
	#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
		if(POWER_SUPPLY_TYPE_USB_DCP == chip->charger_type || POWER_SUPPLY_TYPE_USB_HVDCP == chip->charger_type){
			smb1351_icl_manual_adjust_start(chip);
		}
	#endif
		chip->usb_psy_ma = usb_psy_ma;
		chip->charger_flag = true;
		smb1351_enable_volatile_writes(chip);
		rc = smb1351_set_usb_chg_current(chip, chip->usb_psy_ma);
		if (rc < 0)
			pr_err("Failed to set USB current rc=%d\n", rc);
		if (chip->smb_software_jeita_supported) {
			alarm_start_relative(&chip->jeita_alarm, ns_to_ktime(calculate_jeita_poll_interval(chip) * NSEC_PER_SEC));
			smb1351_check_jeita(chip);
		}
	} else if (!chip->apsd_rerun) {
		/* Handle Charger removal */
		chip->chg_present = 0;
	#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
		if(POWER_SUPPLY_TYPE_USB_DCP == chip->charger_type || POWER_SUPPLY_TYPE_USB_HVDCP == chip->charger_type){
			smb1351_icl_manual_adjust_stop(chip);
		}

		chip->batt_therm_35 = false;
		chip->batt_therm_43 = false;
		chip->quiet_therm_35 = false;
		chip->quiet_therm_40 = false;
		chip->quiet_therm_45 = false;
		chip->wip_mode = WIP_NONE;
	#endif
		chip->charger_type = POWER_SUPPLY_TYPE_UNKNOWN;
		smb1351_usb_notify(chip, false);
		smb1351_request_dpdm(chip, false);
#if defined(CONFIG_ARCH_PRIJECT_SIM1FU010) || defined(CONFIG_ARCH_PROJECT_SIM2FW010)
		if (ETA696X_STAT)
			parallel_charge_enable(0);
		if (chip->smb_software_jeita_supported) {
			alarm_cancel(&chip->jeita_alarm);
			cancel_delayed_work_sync(&chip->charge_jeita_work);
			chip->batt_hot  = false;//50
			chip->batt_warm = false;//45
			chip->batt_cool = false;//15
			chip->batt_cold = false;//0
		}
		if(chip->main_charge_set_flag) {
			chip->main_charge_set_flag = false;
			rc = smb1351_battchg_disable(chip, SOC, false);
			if (rc) pr_err("Couldn't disable charging  rc = %d\n", rc);
			else	pr_err("smb1351 start chg");
		}
#endif
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
		chip->batt_full = false;
#endif
	}
/*2021-12-7  397 fix start*/
	smb1351_update_desc_type(chip);
/*2021-12-7  397 fix end*/
/*2021-11-12  397 fix start*/
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	pr_err("%s,%d. USB chip->charger_type =%d apsd_rerun=%d present=%d cc_stat=%d\n",
			__func__, __LINE__, chip->charger_type, chip->apsd_rerun, chip->chg_present, CC_STAT);
#else
	pr_err("%s,%d. USB chip->charger_type =%d\n",	__func__, __LINE__, chip->charger_type);
#endif
#if defined(CONFIG_ARCH_PRIJECT_SIM1FU010)
	CHARG_STAT = chip->charger_type;
	chip->batt_capacity = smb1351_get_prop_batt_capacity(chip);
	if ((ETA696X_STAT) && ((chip->charger_type == POWER_SUPPLY_TYPE_USB_HVDCP) ||
	 (chip->charger_type == POWER_SUPPLY_TYPE_USB_DCP)) && (chip->chg_present)) {
		if ((chip->batt_capacity >= 95) && (!chip->main_charge_set_flag)) {
			chip->main_charge_set_flag = true;
			rc = smb1351_battchg_disable(chip, SOC, true);
			if (rc) pr_err("Couldn't disable charging  rc = %d\n", rc);
			else	pr_err("smb1351 stop when soc >= 95");
		}
		//msleep(10000);
		//parallel_charge_enable(1);
	}
#elif defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	if (get_wip_psy(chip) && chip->charger_type == POWER_SUPPLY_TYPE_WIRELESS)
		power_supply_changed(chip->wip_psy);
	CHARG_STAT = chip->charger_type;
	chip->batt_capacity = smb1351_get_prop_batt_capacity(chip);
	if (ETA696X_STAT && !(chip->battchg_disabled_status & USER)) {
		if ((((chip->charger_type == POWER_SUPPLY_TYPE_USB_HVDCP)
			|| (chip->charger_type == POWER_SUPPLY_TYPE_USB_DCP)) && (chip->chg_present)) ||
			(chip->charger_type == POWER_SUPPLY_TYPE_WIRELESS && IS_EPP)) {
			if (chip->batt_capacity >= 95) {
				SOC_95 = true;
				if (!chip->main_charge_set_flag) {
					chip->main_charge_set_flag = true;
					rc = smb1351_battchg_disable(chip, SOC, true);
					if (rc) pr_err("Couldn't disable charging  rc = %d\n", rc);
					else    pr_err("smb1351 stop when soc >= 95");
				}
				parallel_charge_enable(1);
			} else
				SOC_95 = false;
		}
	}
#endif
/*2021-11-12  397 fix end*/

	return 0;
}

/*
 * As source detect interrupt is not triggered on the falling edge,
 * we need to schedule a work for checking source detect status after
 * charger UV interrupt fired.
 */
#define FIRST_CHECK_DELAY	100
#define SECOND_CHECK_DELAY	1000
static void smb1351_chg_remove_work(struct work_struct *work)
{
	int rc;
	u8 reg;
	struct smb1351_charger *chip = container_of(work,
				struct smb1351_charger, chg_remove_work.work);

	rc = smb1351_read_reg(chip, IRQ_G_REG, &reg);
	if (rc) {
		pr_err("Couldn't read IRQ_G_REG rc = %d\n", rc);
		goto end;
	}

	if (!(reg & IRQ_SOURCE_DET_BIT)) {
		pr_debug("chg removed\n");
		smb1351_apsd_complete_handler(chip, 0);
	} else if (!chip->chg_remove_work_scheduled) {
		chip->chg_remove_work_scheduled = true;
		goto reschedule;
	} else {
		pr_debug("charger is present\n");
	}
end:
	chip->chg_remove_work_scheduled = false;
	pm_relax(chip->dev);
	return;

reschedule:
	pr_debug("reschedule after 1s\n");
	schedule_delayed_work(&chip->chg_remove_work,
				msecs_to_jiffies(SECOND_CHECK_DELAY));
}

static int smb1351_usbin_uv_handler(struct smb1351_charger *chip, u8 status)
{
	/*
	 *Status=0 indicates valid input is present,
	 *request usb to Hi-Z dp-dm
	 */
	smb1351_request_dpdm(chip, !status);
	if (status) {
		cancel_delayed_work_sync(&chip->hvdcp_det_work);
		pm_relax(chip->dev);
		pr_debug("schedule charger remove worker\n");
		schedule_delayed_work(&chip->chg_remove_work,
					msecs_to_jiffies(FIRST_CHECK_DELAY));
		pm_stay_awake(chip->dev);
	}

	pr_debug("chip->chg_present = %d\n", chip->chg_present);

	return 0;
}

static int smb1351_usbin_ov_handler(struct smb1351_charger *chip, u8 status)
{
	int rc;
	u8 reg = 0;

	rc = smb1351_read_reg(chip, IRQ_E_REG, &reg);
	if (rc)
		pr_err("Couldn't read IRQ_E rc = %d\n", rc);

	if (status != 0) {
		chip->usbin_ov = true;
		chip->charger_type = POWER_SUPPLY_TYPE_UNKNOWN;
		if (chip->chg_present) {
			smb1351_usb_notify(chip, false);
		}
		chip->chg_present = false;

	} else {
		chip->usbin_ov = false;
		if (reg & IRQ_USBIN_UV_BIT)
			pr_debug("Charger unplugged from OV\n");
		else
			smb1351_apsd_complete_handler(chip, 1);
	}

	pr_debug("chip->chg_present = %d\n", chip->chg_present);

	return 0;
}

static int smb1351_fast_chg_handler(struct smb1351_charger *chip, u8 status)
{
	pr_debug("enter\n");
	return 0;
}

static int smb1351_chg_term_handler(struct smb1351_charger *chip, u8 status)
{
	pr_debug("enter\n");
	if ((!chip->bms_controlled_charging) && (chip->batt_capacity == 100)) {
		chip->batt_full = !!status;
	}
	return 0;
}

static int smb1351_safety_timeout_handler(struct smb1351_charger *chip,
						u8 status)
{
	pr_debug("safety_timeout triggered\n");
	return 0;
}

static int smb1351_aicl_done_handler(struct smb1351_charger *chip, u8 status)
{
	pr_debug("aicl_done triggered\n");
	return 0;
}

static int smb1351_hot_hard_handler(struct smb1351_charger *chip, u8 status)
{
	pr_debug("status = 0x%02x\n", status);
	chip->batt_hot = !!status;
	return 0;
}
static int smb1351_cold_hard_handler(struct smb1351_charger *chip, u8 status)
{
	pr_debug("status = 0x%02x\n", status);
	chip->batt_cold = !!status;
	return 0;
}
static int smb1351_hot_soft_handler(struct smb1351_charger *chip, u8 status)
{
	pr_debug("status = 0x%02x\n", status);
	chip->batt_warm = !!status;
	return 0;
}
static int smb1351_cold_soft_handler(struct smb1351_charger *chip, u8 status)
{
	pr_debug("status = 0x%02x\n", status);
	chip->batt_cool = !!status;
	return 0;
}

static int smb1351_battery_missing_handler(struct smb1351_charger *chip,
						u8 status)
{
	if (status)
		chip->battery_missing = true;
	else
		chip->battery_missing = false;

	return 0;
}

static int smb1351_rid_handler(struct smb1351_charger *chip,
						u8 status)
{
	bool rid_status;
	u8 reg = 0;
	int rc;

	rc = smb1351_read_reg(chip, STATUS_6_REG, &reg);
	if (rc < 0)
		pr_err("Couldn't read status_6_reg, rc=%d\n", rc);
	pr_debug("rt_status = 0x%02x, status_6_reg=0x%x\n", status, reg);

	rid_status = (!!status) || !(reg & STATUS_RID_FLOAT_STATE_MACHINE_BIT);

	smb1351_usb_host_notify(chip, rid_status ? true : false);

	return 0;
}

static struct irq_handler_info handlers[] = {
	[0] = {
		.stat_reg	= IRQ_A_REG,
		.val		= 0,
		.prev_val	= 0,
		.irq_info	= {
			{	.name	 = "cold_soft",
				.smb_irq = smb1351_cold_soft_handler,
			},
			{	.name	 = "hot_soft",
				.smb_irq = smb1351_hot_soft_handler,
			},
			{	.name	 = "cold_hard",
				.smb_irq = smb1351_cold_hard_handler,
			},
			{	.name	 = "hot_hard",
				.smb_irq = smb1351_hot_hard_handler,
			},
		},
	},
	[1] = {
		.stat_reg	= IRQ_B_REG,
		.val		= 0,
		.prev_val	= 0,
		.irq_info	= {
			{	.name	 = "internal_temp_limit",
			},
			{	.name	 = "vbatt_low",
			},
			{	.name	 = "battery_missing",
				.smb_irq = smb1351_battery_missing_handler,
			},
			{	.name	 = "batt_therm_removed",
			},
		},
	},
	[2] = {
		.stat_reg	= IRQ_C_REG,
		.val		= 0,
		.prev_val	= 0,
		.irq_info	= {
			{	.name	 = "chg_term",
				.smb_irq = smb1351_chg_term_handler,
			},
			{	.name	 = "taper",
			},
			{	.name	 = "recharge",
			},
			{	.name	 = "fast_chg",
				.smb_irq = smb1351_fast_chg_handler,
			},
		},
	},
	[3] = {
		.stat_reg	= IRQ_D_REG,
		.val		= 0,
		.prev_val	= 0,
		.irq_info	= {
			{	.name	 = "prechg_timeout",
			},
			{	.name	 = "safety_timeout",
				.smb_irq = smb1351_safety_timeout_handler,
			},
			{	.name	 = "chg_error",
			},
			{	.name	 = "batt_ov",
			},
		},
	},
	[4] = {
		.stat_reg	= IRQ_E_REG,
		.val		= 0,
		.prev_val	= 0,
		.irq_info	= {
			{	.name	 = "power_ok",
			},
			{	.name	 = "afvc",
			},
			{	.name	 = "usbin_uv",
				.smb_irq = smb1351_usbin_uv_handler,
			},
			{	.name	 = "usbin_ov",
				.smb_irq = smb1351_usbin_ov_handler,
			},
		},
	},
	[5] = {
		.stat_reg	= IRQ_F_REG,
		.val		= 0,
		.prev_val	= 0,
		.irq_info	= {
			{	.name	 = "otg_oc_retry",
			},
			{	.name	 = "rid",
				.smb_irq = smb1351_rid_handler,
			},
			{	.name	 = "otg_fail",
			},
			{	.name	 = "otg_oc",
			},
		},
	},
	[6] = {
		.stat_reg	= IRQ_G_REG,
		.val		= 0,
		.prev_val	= 0,
		.irq_info	= {
			{	.name	 = "chg_inhibit",
			},
			{	.name	 = "aicl_fail",
			},
			{	.name	 = "aicl_done",
				.smb_irq = smb1351_aicl_done_handler,
			},
			{	.name	 = "apsd_complete",
				.smb_irq = smb1351_apsd_complete_handler,
			},
		},
	},
	[7] = {
		.stat_reg	= IRQ_H_REG,
		.val		= 0,
		.prev_val	= 0,
		.irq_info	= {
			{	.name	 = "wdog_timeout",
			},
			{	.name	 = "hvdcp_auth_done",
			},
		},
	},
};

#define IRQ_LATCHED_MASK	0x02
#define IRQ_STATUS_MASK		0x01
#define BITS_PER_IRQ		2
static irqreturn_t smb1351_chg_stat_handler(int irq, void *dev_id)
{
	struct smb1351_charger *chip = dev_id;
	int i, j;
	u8 triggered;
	u8 changed;
	u8 rt_stat, prev_rt_stat;
	int rc;
	int handler_count = 0;

	mutex_lock(&chip->irq_complete);

	chip->irq_waiting = true;
	if (!chip->resume_completed) {
		pr_debug("IRQ triggered before device-resume\n");
		disable_irq_nosync(irq);
		mutex_unlock(&chip->irq_complete);
		return IRQ_HANDLED;
	}
	chip->irq_waiting = false;

	for (i = 0; i < ARRAY_SIZE(handlers); i++) {
		rc = smb1351_read_reg(chip, handlers[i].stat_reg,
						&handlers[i].val);
		if (rc) {
			pr_err("Couldn't read %d rc = %d\n",
					handlers[i].stat_reg, rc);
			continue;
		}

		for (j = 0; j < ARRAY_SIZE(handlers[i].irq_info); j++) {
			triggered = handlers[i].val
			       & (IRQ_LATCHED_MASK << (j * BITS_PER_IRQ));
			rt_stat = handlers[i].val
				& (IRQ_STATUS_MASK << (j * BITS_PER_IRQ));
			prev_rt_stat = handlers[i].prev_val
				& (IRQ_STATUS_MASK << (j * BITS_PER_IRQ));
			changed = prev_rt_stat ^ rt_stat;

			if (triggered || changed)
				rt_stat ? handlers[i].irq_info[j].high++ :
						handlers[i].irq_info[j].low++;

			if ((triggered || changed)
				&& handlers[i].irq_info[j].smb_irq != NULL) {
				handler_count++;
				rc = handlers[i].irq_info[j].smb_irq(chip,
								rt_stat);
				if (rc)
					pr_err("Couldn't handle %d irq for reg 0x%02x rc = %d\n",
						j, handlers[i].stat_reg, rc);
			}
		}
		handlers[i].prev_val = handlers[i].val;
	}

	pr_debug("handler count = %d\n", handler_count);
	if (handler_count) {
		pr_debug("batt psy changed\n");
		power_supply_changed(chip->batt_psy);
	}

	mutex_unlock(&chip->irq_complete);

	return IRQ_HANDLED;
}

irqreturn_t smb1351_usb_id_irq_handler(int irq, void *data)
{
	struct smb1351_charger *chip = data;
	bool id_state;
	int rc = 0;

	id_state = gpio_get_value(chip->usb_id_gpio);
	pr_debug("id_state=%d\n", id_state);

	rc = smb1351_masked_write(chip, CMD_CHG_REG, CMD_OTG_EN_BIT,
				id_state ? 0 : CMD_OTG_EN_BIT);
	if (rc < 0)
		pr_err("Failed to %s OTG\n", id_state ? "disable" : "enable");
	else
		pr_debug("SMB1351 OTG %s\n",  id_state ? "disabled" : "enabled");

	smb1351_usb_host_notify(chip, !id_state ? true : false);

	return IRQ_HANDLED;
}

#define LAST_CNFG_REG	0x16
static int show_cnfg_regs(struct seq_file *m, void *data)
{
	struct smb1351_charger *chip = m->private;
	int rc;
	u8 reg;
	u8 addr;

	for (addr = 0; addr <= LAST_CNFG_REG; addr++) {
		rc = smb1351_read_reg(chip, addr, &reg);
		if (!rc)
			seq_printf(m, "0x%02x = 0x%02x\n", addr, reg);
	}

	return 0;
}

static int cnfg_debugfs_open(struct inode *inode, struct file *file)
{
	struct smb1351_charger *chip = inode->i_private;

	return single_open(file, show_cnfg_regs, chip);
}

static const struct file_operations cnfg_debugfs_ops = {
	.owner		= THIS_MODULE,
	.open		= cnfg_debugfs_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
};

#define FIRST_CMD_REG	0x30
#define LAST_CMD_REG	0x34
static int show_cmd_regs(struct seq_file *m, void *data)
{
	struct smb1351_charger *chip = m->private;
	int rc;
	u8 reg;
	u8 addr;

	for (addr = FIRST_CMD_REG; addr <= LAST_CMD_REG; addr++) {
		rc = smb1351_read_reg(chip, addr, &reg);
		if (!rc)
			seq_printf(m, "0x%02x = 0x%02x\n", addr, reg);
	}

	return 0;
}

static int cmd_debugfs_open(struct inode *inode, struct file *file)
{
	struct smb1351_charger *chip = inode->i_private;

	return single_open(file, show_cmd_regs, chip);
}

static const struct file_operations cmd_debugfs_ops = {
	.owner		= THIS_MODULE,
	.open		= cmd_debugfs_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
};

#define FIRST_STATUS_REG	0x36
#define LAST_STATUS_REG		0x3F
static int show_status_regs(struct seq_file *m, void *data)
{
	struct smb1351_charger *chip = m->private;
	int rc;
	u8 reg;
	u8 addr;

	for (addr = FIRST_STATUS_REG; addr <= LAST_STATUS_REG; addr++) {
		rc = smb1351_read_reg(chip, addr, &reg);
		if (!rc)
			seq_printf(m, "0x%02x = 0x%02x\n", addr, reg);
	}

	return 0;
}

static int status_debugfs_open(struct inode *inode, struct file *file)
{
	struct smb1351_charger *chip = inode->i_private;

	return single_open(file, show_status_regs, chip);
}

static const struct file_operations status_debugfs_ops = {
	.owner		= THIS_MODULE,
	.open		= status_debugfs_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
};

static int show_irq_count(struct seq_file *m, void *data)
{
	int i, j, total = 0;

	for (i = 0; i < ARRAY_SIZE(handlers); i++)
		for (j = 0; j < 4; j++) {
			seq_printf(m, "%s=%d\t(high=%d low=%d)\n",
						handlers[i].irq_info[j].name,
						handlers[i].irq_info[j].high
						+ handlers[i].irq_info[j].low,
						handlers[i].irq_info[j].high,
						handlers[i].irq_info[j].low);
			total += (handlers[i].irq_info[j].high
					+ handlers[i].irq_info[j].low);
		}

	seq_printf(m, "\n\tTotal = %d\n", total);

	return 0;
}

static int irq_count_debugfs_open(struct inode *inode, struct file *file)
{
	struct smb1351_charger *chip = inode->i_private;

	return single_open(file, show_irq_count, chip);
}

static const struct file_operations irq_count_debugfs_ops = {
	.owner		= THIS_MODULE,
	.open		= irq_count_debugfs_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
};

static int get_reg(void *data, u64 *val)
{
	struct smb1351_charger *chip = data;
	int rc;
	u8 temp;

	rc = smb1351_read_reg(chip, chip->peek_poke_address, &temp);
	if (rc) {
		pr_err("Couldn't read reg %x rc = %d\n",
			chip->peek_poke_address, rc);
		return -EAGAIN;
	}
	*val = temp;
	return 0;
}

static int set_reg(void *data, u64 val)
{
	struct smb1351_charger *chip = data;
	int rc;
	u8 temp;

	temp = (u8) val;
	rc = smb1351_write_reg(chip, chip->peek_poke_address, temp);
	if (rc) {
		pr_err("Couldn't write 0x%02x to 0x%02x rc= %d\n",
			temp, chip->peek_poke_address, rc);
		return -EAGAIN;
	}
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(poke_poke_debug_ops, get_reg, set_reg, "0x%02llx\n");

static int force_irq_set(void *data, u64 val)
{
	struct smb1351_charger *chip = data;

	smb1351_chg_stat_handler(chip->client->irq, data);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(force_irq_ops, NULL, force_irq_set, "0x%02llx\n");

/*2021-11-12  397 fix start*/
#ifdef DEBUG
/*2021-11-12  397 fix end*/
static void dump_regs(struct smb1351_charger *chip)
{
	int rc;
	u8 reg;
	u8 addr;

	for (addr = 0; addr <= LAST_CNFG_REG; addr++) {
		rc = smb1351_read_reg(chip, addr, &reg);
		if (rc)
			pr_err("Couldn't read 0x%02x rc = %d\n", addr, rc);
		else
			pr_debug("0x%02x = 0x%02x\n", addr, reg);
	}

	for (addr = FIRST_STATUS_REG; addr <= LAST_STATUS_REG; addr++) {
		rc = smb1351_read_reg(chip, addr, &reg);
		if (rc)
			pr_err("Couldn't read 0x%02x rc = %d\n", addr, rc);
		else
			pr_debug("0x%02x = 0x%02x\n", addr, reg);
	}

	for (addr = FIRST_CMD_REG; addr <= LAST_CMD_REG; addr++) {
		rc = smb1351_read_reg(chip, addr, &reg);
		if (rc)
			pr_err("Couldn't read 0x%02x rc = %d\n", addr, rc);
		else
			pr_debug("0x%02x = 0x%02x\n", addr, reg);
	}
	for (addr = 0x40; addr <= 0x47; addr++) {
		rc = smb1351_read_reg(chip, addr, &reg);
		if (rc)
			pr_err("Couldn't read 0x%02x rc = %d\n", addr, rc);
		else
			pr_debug("0x%02x = 0x%02x\n", addr, reg);
	}
}
#else
static void dump_regs(struct smb1351_charger *chip)
{
}
#endif

static int smb1351_parse_dt(struct smb1351_charger *chip)
{
	int rc;
	struct device_node *node = chip->dev->of_node;

	if (!node) {
		pr_err("device tree info. missing\n");
		return -EINVAL;
	}

	chip->usb_suspended_status = of_property_read_bool(node,
					"qcom,charging-disabled");

	chip->battchg_disabled_status = of_property_read_bool(node,
				"qcom,batt-charging-disabled");

	chip->chg_autonomous_mode = of_property_read_bool(node,
					"qcom,chg-autonomous-mode");

	chip->disable_apsd = of_property_read_bool(node, "qcom,disable-apsd");

	chip->bms_controlled_charging  = of_property_read_bool(node,
					"qcom,bms-controlled-charging");
	chip->force_hvdcp_2p0 = of_property_read_bool(node,
					"qcom,force-hvdcp-2p0");
	chip->force_hvdcp_3p0 = of_property_read_bool(node,
					"qcom,force-hvdcp-3p0");

	rc = of_property_read_string(node, "qcom,bms-psy-name",
						&chip->bms_psy_name);
	if (rc)
		chip->bms_psy_name = NULL;

	rc = of_property_read_u32(node, "qcom,fastchg-current-max-ma",
					&chip->target_fastchg_current_max_ma);
	if (rc)
		chip->target_fastchg_current_max_ma = SMB1351_CHG_FAST_MAX_MA;

	chip->iterm_disabled = of_property_read_bool(node,
					"qcom,iterm-disabled");

	rc = of_property_read_u32(node, "qcom,iterm-ma", &chip->iterm_ma);
	if (rc)
		chip->iterm_ma = -EINVAL;

	rc = of_property_read_u32(node, "qcom,float-voltage-mv",
						&chip->vfloat_mv);
	if (rc)
		chip->vfloat_mv = -EINVAL;

	rc = of_property_read_u32(node, "qcom,recharge-mv",
						&chip->recharge_mv);
	if (rc)
		chip->recharge_mv = -EINVAL;

	chip->recharge_disabled = of_property_read_bool(node,
					"qcom,recharge-disabled");

	chip->pinctrl_state_name = of_get_property(node, "pinctrl-names", NULL);
	chip->otg_enable = of_property_read_bool(node, "qcom,otg-enable");

	if (of_property_read_bool(node, "extcon")) {
		chip->edev = extcon_get_edev_by_phandle(chip->dev, 0);
		if (IS_ERR(chip->edev)) {
			pr_err("edev get failed, ret = %d\n", PTR_ERR(chip->edev));
		}
		pr_err("get edev name = %s\n", extcon_get_edev_name(chip->edev));
	}


	return 0;
}

static int smb1351_determine_initial_state(struct smb1351_charger *chip)
{
	int rc;
	u8 reg = 0;

	/*
	 * It is okay to read the interrupt status here since
	 * interrupts aren't requested. Reading interrupt status
	 * clears the interrupt so be careful to read interrupt
	 * status only in interrupt handling code
	 */

	rc = smb1351_read_reg(chip, IRQ_B_REG, &reg);
	if (rc) {
		pr_err("Couldn't read IRQ_B rc = %d\n", rc);
		goto fail_init_status;
	}

	chip->battery_missing = (reg & IRQ_BATT_MISSING_BIT) ? true : false;

	rc = smb1351_read_reg(chip, IRQ_C_REG, &reg);
	if (rc) {
		pr_err("Couldn't read IRQ_C rc = %d\n", rc);
		goto fail_init_status;
	}
	chip->batt_full = (reg & IRQ_TERM_BIT) ? true : false;

	rc = smb1351_read_reg(chip, IRQ_A_REG, &reg);
	if (rc) {
		pr_err("Couldn't read irq A rc = %d\n", rc);
		return rc;
	}

	if (reg & IRQ_HOT_HARD_BIT)
		chip->batt_hot = true;
	if (reg & IRQ_COLD_HARD_BIT)
		chip->batt_cold = true;
	if (reg & IRQ_HOT_SOFT_BIT)
		chip->batt_warm = true;
	if (reg & IRQ_COLD_SOFT_BIT)
		chip->batt_cool = true;

	/* check initial state of OTG */
	rc = smb1351_read_reg(chip, IRQ_F_REG, &reg);
	if (rc) {
		pr_err("Couldn't read IRQ_F rc = %d\n", rc);
		goto fail_init_status;
	}
	smb1351_rid_handler(chip, reg & IRQ_RID_BIT);

	rc = smb1351_read_reg(chip, IRQ_E_REG, &reg);
	if (rc) {
		pr_err("Couldn't read IRQ_E rc = %d\n", rc);
		goto fail_init_status;
	}

	if (reg & IRQ_USBIN_UV_BIT) {
		smb1351_usbin_uv_handler(chip, 1);
	} else {
		smb1351_usbin_uv_handler(chip, 0);
		smb1351_apsd_complete_handler(chip, 1);
	}

	if (chip->usb_id_gpio > 0)
		smb1351_usb_id_irq_handler(0, chip);

	return 0;

fail_init_status:
	pr_err("Couldn't determine initial status\n");
	return rc;
}

static int create_debugfs_entries(struct smb1351_charger *chip)
{
	struct dentry *ent;

	chip->debug_root = debugfs_create_dir("smb1351", NULL);
	if (!chip->debug_root) {
		pr_err("Couldn't create debug dir\n");
	} else {
		ent = debugfs_create_file("config_registers", S_IFREG | 0444,
					  chip->debug_root, chip,
					  &cnfg_debugfs_ops);
		if (!ent)
			pr_err("Couldn't create cnfg debug file\n");

		ent = debugfs_create_file("status_registers", S_IFREG | 0444,
					  chip->debug_root, chip,
					  &status_debugfs_ops);
		if (!ent)
			pr_err("Couldn't create status debug file\n");

		ent = debugfs_create_file("cmd_registers", S_IFREG | 0444,
					  chip->debug_root, chip,
					  &cmd_debugfs_ops);
		if (!ent)
			pr_err("Couldn't create cmd debug file\n");

		ent = debugfs_create_x32("address", S_IFREG | 0644,
					  chip->debug_root,
					  &(chip->peek_poke_address));
		if (!ent)
			pr_err("Couldn't create address debug file\n");

		ent = debugfs_create_file("data", S_IFREG | 0644,
					  chip->debug_root, chip,
					  &poke_poke_debug_ops);
		if (!ent)
			pr_err("Couldn't create data debug file\n");

		ent = debugfs_create_file("force_irq",
					  S_IFREG | 0644,
					  chip->debug_root, chip,
					  &force_irq_ops);
		if (!ent)
			pr_err("Couldn't create data debug file\n");

		ent = debugfs_create_file("irq_count", S_IFREG | 0444,
					  chip->debug_root, chip,
					  &irq_count_debugfs_ops);
		if (!ent)
			pr_err("Couldn't create count debug file\n");
	}
	return 0;
}

static int smb1351_init_otg(struct smb1351_charger *chip)
{
	chip->usb_id_gpio = chip->usb_id_irq = -EINVAL;

	if (of_find_property(chip->dev->of_node, "qcom,usb-id-gpio", NULL))
		chip->usb_id_gpio = of_get_named_gpio(chip->dev->of_node,
				"qcom,usb-id-gpio", 0);

	chip->usb_id_irq = of_irq_get_byname(chip->dev->of_node,
			"smb1351_usb_id_irq");

	if (chip->usb_id_irq < 0 || chip->usb_id_gpio < 0)
		pr_err("OTG irq (%d) / gpio (%d) not defined\n",
			chip->usb_id_irq, chip->usb_id_gpio);

	return 0;
}

static int smb1351_main_charger_probe(struct i2c_client *client,
				const struct i2c_device_id *id)
{
	int rc;
	struct smb1351_charger *chip;
	struct power_supply_config batt_psy_cfg = {};
	struct power_supply_config usb_psy_cfg = {};
	u8 reg = 0;
/*2021-11-12  397 fix start*/
	struct power_supply *bms_psy;
/*2021-11-12  397 fix end*/
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	struct power_supply *wip_psy;
#endif
	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
/*2021-11-12  397 fix start*/
	bms_psy = power_supply_get_by_name("bq27542-0");
	if (!bms_psy) {
		dev_err(&client->dev, "bq27542-0 supply not found, defer probe\n");
		return -EPROBE_DEFER;
	}
/*2021-11-12  397 fix end*/
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	wip_psy = power_supply_get_by_name("rx1619");
	if (!wip_psy) {
		dev_err(&client->dev, "wip psy not found, defer probe\n");
		return -EPROBE_DEFER;
	}
#endif
	chip->client = client;
	chip->dev = &client->dev;
	chip->fake_battery_soc = -EINVAL;
/*2021-11-12  397 fix start*/
	chip->bms_psy = bms_psy;
/*2021-11-12  397 fix end*/
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	chip->wip_psy = wip_psy;
#endif

	chip->extcon = devm_extcon_dev_allocate(chip->dev,
					smb1351_extcon_cable);
	if (IS_ERR(chip->extcon)) {
		pr_err("failed to allocate extcon device\n");
		rc = PTR_ERR(chip->extcon);
		return rc;
	}

	rc = devm_extcon_dev_register(chip->dev, chip->extcon);
	if (rc) {
		pr_err("failed to register extcon device\n");
		return rc;
	}

	rc = extcon_set_property_capability(chip->extcon,
			EXTCON_USB, EXTCON_PROP_USB_SS);
	rc |= extcon_set_property_capability(chip->extcon,
			EXTCON_USB, EXTCON_PROP_USB_TYPEC_POLARITY);
	rc |= extcon_set_property_capability(chip->extcon,
			EXTCON_USB_HOST, EXTCON_PROP_USB_SS);
	rc |= extcon_set_property_capability(chip->extcon,
			EXTCON_USB_HOST, EXTCON_PROP_USB_TYPEC_POLARITY);
	if (rc < 0) {
		pr_err("Failed to register extcon capability rc=%d\n", rc);
		return rc;
	}

	chip->usb_psy_d.name = "usb";
	chip->usb_psy_d.type = POWER_SUPPLY_TYPE_USB;
	chip->usb_psy_d.get_property = smb1351_usb_get_property;
	chip->usb_psy_d.set_property = smb1351_usb_set_property;
	chip->usb_psy_d.properties = smb1351_usb_properties;
	chip->usb_psy_d.usb_types  = smb1351_usb_psy_supported_types,
	chip->usb_psy_d.num_usb_types = ARRAY_SIZE(smb1351_usb_psy_supported_types);
	chip->usb_psy_d.num_properties = ARRAY_SIZE(smb1351_usb_properties);
	chip->usb_psy_d.property_is_writeable = smb1351_usb_is_writeable;

	usb_psy_cfg.drv_data = chip;
	usb_psy_cfg.supplied_to = smb1351_usb_supplicants;
	usb_psy_cfg.num_supplicants = ARRAY_SIZE(smb1351_usb_supplicants);

	chip->usb_psy = devm_power_supply_register(chip->dev,
				&chip->usb_psy_d, &usb_psy_cfg);
	if (IS_ERR(chip->usb_psy)) {
		pr_err("Unable to register usb_psy rc = %ld\n",
			PTR_ERR(chip->usb_psy));
		rc = PTR_ERR(chip->usb_psy);
		return rc;
	}

	INIT_DELAYED_WORK(&chip->chg_remove_work, smb1351_chg_remove_work);
	INIT_DELAYED_WORK(&chip->hvdcp_det_work, smb1351_hvdcp_det_work);
	INIT_DELAYED_WORK(&chip->charge_jeita_work, smb1351_charge_jeita_workfunc);
	alarm_init(&chip->jeita_alarm, ALARM_BOOTTIME, smb1351_jeita_alarm_cb);
	device_init_wakeup(chip->dev, true);
	smb1351_wakeup_src_init(chip);
#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	smb1351_icl_manual_adjust_init(chip);
#endif
	/* probe the device to check if its actually connected */
	rc = smb1351_read_reg(chip, CHG_REVISION_REG, &reg);
	if (rc) {
		pr_err("Failed to detect smb1351, device may be absent\n");
		return -ENODEV;
	}
	pr_debug("smb1351 chip revision is %d\n", reg);

	rc = smb1351_parse_dt(chip);
	if (rc) {
		pr_err("Couldn't parse DT nodes rc=%d\n", rc);
		return rc;
	}

	i2c_set_clientdata(client, chip);

	chip->batt_psy_d.name		= "battery";
	chip->batt_psy_d.type		= POWER_SUPPLY_TYPE_BATTERY;
	chip->batt_psy_d.get_property	= smb1351_battery_get_property;
	chip->batt_psy_d.set_property	= smb1351_battery_set_property;
	chip->batt_psy_d.property_is_writeable =
					smb1351_batt_property_is_writeable;
	chip->batt_psy_d.properties	= smb1351_battery_properties;
	chip->batt_psy_d.num_properties	=
				ARRAY_SIZE(smb1351_battery_properties);

	chip->resume_completed = true;
	mutex_init(&chip->irq_complete);

	batt_psy_cfg.drv_data = chip;
	batt_psy_cfg.supplied_to = pm_batt_supplied_to;
	batt_psy_cfg.num_supplicants = ARRAY_SIZE(pm_batt_supplied_to);
	chip->batt_psy = devm_power_supply_register(chip->dev,
			&chip->batt_psy_d,
			&batt_psy_cfg);
	if (IS_ERR(chip->batt_psy)) {
		pr_err("Couldn't register batt psy rc=%ld\n",
				PTR_ERR(chip->batt_psy));
		return rc;
	}
	this_chip = chip;
	dump_regs(chip);
	smb1351_init_jeita(chip);
	rc = smb1351_hw_init(chip);
	if (rc) {
		pr_err("Couldn't initialize hardware rc=%d\n", rc);
		return rc;
	}

	rc = smb1351_init_otg(chip);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't init otg rc=%d\n", rc);
		return rc;
	}

	rc = smb1351_determine_initial_state(chip);
	if (rc) {
		pr_err("Couldn't determine initial state rc=%d\n", rc);
		return rc;
	}

	/* STAT irq configuration */
	if (client->irq) {
		rc = devm_request_threaded_irq(&client->dev, client->irq, NULL,
				smb1351_chg_stat_handler,
				IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING | IRQF_ONESHOT,
				"smb1351_chg_stat_irq", chip);
		if (rc) {
			pr_err("Failed STAT irq=%d request rc = %d\n",
				client->irq, rc);
			return rc;
		}
		enable_irq_wake(client->irq);
	}

	if (chip->usb_id_irq > 0 && chip->usb_id_gpio > 0) {
		rc = devm_request_threaded_irq(chip->dev,
			chip->usb_id_irq, NULL,
			smb1351_usb_id_irq_handler,
			IRQF_ONESHOT
			| IRQF_TRIGGER_FALLING
			| IRQF_TRIGGER_RISING,
			"smb1351_usb_id_irq", chip);

		if (rc < 0) {
			pr_err("Failed to register id-irq rc=%d\n", rc);
			return rc;
		}
		enable_irq_wake(chip->usb_id_irq);
	}

	create_debugfs_entries(chip);

	dump_regs(chip);

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	INIT_DELAYED_WORK(&chip->wip_charge_work, smb1351_wip_charge_work);
	smb1351_thermal_cooling_init(chip);
#endif

/*2021-11-12  397 fix start*/
#if defined(CONFIG_ARCH_PRIJECT_SIM1FU010) || defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	SMB1351_STAT = 1;
#endif
/*2021-11-12  397 fix end*/
	pr_info("smb1351 successfully probed. charger=%d, batt=%d version=%s,jeita:%d\n",
			chip->chg_present,
			smb1351_get_prop_batt_present(chip),
			smb1351_version_str[chip->version],chip->smb_software_jeita_supported);
	return 0;
}

static int smb1351_charger_probe(struct i2c_client *client,
				const struct i2c_device_id *id)
{
	return smb1351_main_charger_probe(client, id);
}

static int smb1351_charger_remove(struct i2c_client *client)
{
	struct smb1351_charger *chip = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&chip->chg_remove_work);
	alarm_cancel(&chip->jeita_alarm);
	cancel_delayed_work_sync(&chip->charge_jeita_work);
#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
	smb1351_icl_manual_adjust_deinit(chip);
	cancel_delayed_work_sync(&chip->wip_charge_work);
#endif
	mutex_destroy(&chip->irq_complete);
	debugfs_remove_recursive(chip->debug_root);

	smb1351_wakeup_src_deinit(chip);

	return 0;
}

static int smb1351_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct smb1351_charger *chip = i2c_get_clientdata(client);

	mutex_lock(&chip->irq_complete);
	chip->resume_completed = false;
	mutex_unlock(&chip->irq_complete);

	return 0;
}

static int smb1351_suspend_noirq(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct smb1351_charger *chip = i2c_get_clientdata(client);

	if (chip->irq_waiting) {
		pr_err_ratelimited("Aborting suspend, an interrupt was detected while suspending\n");
		return -EBUSY;
	}
	return 0;
}

static int smb1351_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct smb1351_charger *chip = i2c_get_clientdata(client);

	mutex_lock(&chip->irq_complete);
	chip->resume_completed = true;
	if (chip->irq_waiting) {
		mutex_unlock(&chip->irq_complete);
		smb1351_chg_stat_handler(client->irq, chip);
		enable_irq(client->irq);
	} else {
		mutex_unlock(&chip->irq_complete);
	}
	return 0;
}

static const struct dev_pm_ops smb1351_pm_ops = {
	.suspend	= smb1351_suspend,
	.suspend_noirq	= smb1351_suspend_noirq,
	.resume		= smb1351_resume,
};

static const struct of_device_id smb1351_match_table[] = {
	{ .compatible = "qcom,smb1351-charger",},
	{ },
};

static const struct i2c_device_id smb1351_charger_id[] = {
	{"smb1351-charger", 0},
	{},
};
MODULE_DEVICE_TABLE(i2c, smb1351_charger_id);

static struct i2c_driver smb1351_charger_driver = {
	.driver		= {
		.name		= "smb1351-charger",
		.of_match_table	= smb1351_match_table,
		.pm		= &smb1351_pm_ops,
	},
	.probe		= smb1351_charger_probe,
	.remove		= smb1351_charger_remove,
	.id_table	= smb1351_charger_id,
};

module_i2c_driver(smb1351_charger_driver);

MODULE_DESCRIPTION("smb1351 Charger");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("i2c:smb1351-charger");

#if defined(CONFIG_ARCH_PROJECT_SIM2FW010)
#include <linux/thermal.h>
static int smb1351_get_therm_temp(const char*name, int *temp)
{
	int ret;
	struct thermal_zone_device *quiet_therm;

	quiet_therm=thermal_zone_get_zone_by_name(name);
	if(!quiet_therm){
		pr_err("%s not find\n", name);
		return -1;
	}
	ret=thermal_zone_get_temp(quiet_therm,temp);
	if(ret){
		pr_err("error %d\n", ret);
		return -1;
	}
	pr_err("%s:%d\n", name, *temp);

	return 0;
}

static int smb1351_get_quiet_therm_temp(int *temp)
{
	return smb1351_get_therm_temp("quiet-therm-usr", temp);
}

static int smb1351_thermal_cooling_get_state(int *state)
{
	struct {
		int temperature;
		int hysteresis;
	} trips[] = {
		{45000, 5000},
		{50000, 5000},
	};
	int i, ret;
	int curr_temp;
	int change=0;
	int last_state=*state, curr_state=*state;

	ret=smb1351_get_quiet_therm_temp(&curr_temp);
	if(ret)
		return -1;

	if(last_state>0 && last_state<=ARRAY_SIZE(trips)) {
		if(curr_temp > trips[last_state-1].temperature)
			change=1;
		else if(curr_temp < trips[last_state-1].temperature-trips[last_state-1].hysteresis)
			change=-1;
	} else {
		change=1;
		if(last_state != 0)
			pr_err("last_state %d error\n", last_state);
	}
	if(change) {
		curr_state=ARRAY_SIZE(trips);
		for(i=0; i<ARRAY_SIZE(trips); i++) {
			if(((change == 1) && (curr_temp < trips[i].temperature))
			|| ((change == -1) && (curr_temp < trips[i].temperature-trips[i].hysteresis))) {
				curr_state=i;
				break;
			}
		}
	}
	*state=curr_state;
	pr_err("state=%d,%d", last_state, curr_state);
	if(curr_state != last_state)
		return 1;

	return 0;
}

static int smb1351_thermal_cooling_get_chg_ma(struct smb1351_charger *chip, int *chg_ma)
{
	int default_cooling_chg_ma[]={900, 450};
	int dcp_cooling_chg_ma[]={400,0};
	int *cooling_chg_ma=NULL;
	int state=chip->thermal_cooling_state;

	if(state<1 || state>ARRAY_SIZE(default_cooling_chg_ma)) {
		pr_err("error state=%d\n",state);
		return -1;
	}
	if(!chg_ma)
		return -1;

	if(POWER_SUPPLY_TYPE_USB_DCP==chip->charger_type || POWER_SUPPLY_TYPE_USB_HVDCP==chip->charger_type)
		cooling_chg_ma=dcp_cooling_chg_ma;
	else
		cooling_chg_ma=default_cooling_chg_ma;

	*chg_ma=cooling_chg_ma[state-1];
	pr_err("%d\n", *chg_ma);

	return 0;
}

static int smb1351_thermal_cooling_init(struct smb1351_charger *chip)
{
	chip->thermal_cooling_state=0;
	chip->thermal_cooling_enable=true;
	pr_err("enable=%d\n", chip->thermal_cooling_enable);

	return 0;
}

static int smb1351_thermal_cooling_reset(struct smb1351_charger *chip)
{
	int rc;

	pr_debug("\n");
	chip->thermal_cooling_state=0;

	rc = smb1351_battchg_disable(chip, THERMAL, chip->thermal_cooling_state && !chip->thermal_cooling_chg_ma);
	if (rc) {
		pr_err("Unable to %s battery charging. rc=%d\n",
			chip->battchg_disabled_status ? "disable" : "enable", rc);
	}

	return 0;
}

static int smb1351_thermal_cooling_check(struct smb1351_charger *chip)
{
	int ret;
	int rc;

	if(!chip->thermal_cooling_enable)
		return 0;

	if(smb1351_thermal_cooling_get_state(&chip->thermal_cooling_state) == 1) {
		pr_err("state changed %d\n", chip->thermal_cooling_state);
		if(chip->thermal_cooling_state)
			smb1351_thermal_cooling_get_chg_ma(chip, &chip->thermal_cooling_chg_ma);

		rc = smb1351_battchg_disable(chip, THERMAL, chip->thermal_cooling_state && !chip->thermal_cooling_chg_ma);
		if (rc) {
			pr_err("Unable to %s battery charging. rc=%d\n",
				chip->battchg_disabled_status ? "disable" : "enable", rc);
		}

		ret=smb1351_chg_current_set(chip);
		if(ret)
			pr_err("fail\n");
	}

	if(POWER_SUPPLY_TYPE_USB_DCP==chip->charger_type || POWER_SUPPLY_TYPE_USB_HVDCP==chip->charger_type)
		ret=eta696x_thermal_cooling_update(chip->thermal_cooling_state);

	return ret;
}
#endif
