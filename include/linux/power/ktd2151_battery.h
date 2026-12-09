/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_KTD2151_BATTERY_H__
#define __LINUX_KTD2151_BATTERY_H__

struct ktd2151_device_info;
struct ktd2151_access_methods {
	int (*read)(struct ktd2151_device_info *di, u8 reg, bool single);
	int (*write)(struct ktd2151_device_info *di, u8 reg, int value, bool single);
	int (*read_bulk)(struct ktd2151_device_info *di, u8 reg, u8 *data, int len);
	int (*write_bulk)(struct ktd2151_device_info *di, u8 reg, u8 *data, int len);
};

struct ktd2151_reg_cache {
	int temperature;
	int time_to_empty;
	int time_to_empty_avg;
	int time_to_full;
	int charge_full;
	int cycle_count;
	int capacity;
	int energy;
	int flags;
	int power_avg;
	int health;
};

struct ktd2151_device_info {
	struct device *dev;
	int id;
	u32 opts;
	const char *name;
	struct ktd2151_dm_reg *dm_regs;
	u32 unseal_key;
	struct ktd2151_access_methods bus;
	struct ktd2151_reg_cache cache;
	int charge_design_full;
	unsigned long last_update;
	struct delayed_work work;
	struct power_supply *bat;
	struct list_head list;
	struct mutex lock;
	u8 *regs;
};

#endif
