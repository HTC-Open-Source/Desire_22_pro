/*
 * et5907-regulator.c - Regulator device driver for ET5907
 * Copyright (C) 2021  ETEK Semiconductor Ltd.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Library General Public
 * License as published by the Free Software Foundation; either
 * version 2 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Library General Public License for more details.
 */

#include <linux/err.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/slab.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regmap.h>
#include <linux/irq.h>
#include <linux/interrupt.h>
#include <linux/of_gpio.h>
#include <linux/regulator/of_regulator.h>
#include "et5907-regulator.h"

#define ET5907_IRQ_EN
static int dbg_enable = 1;
module_param_named(dbg_level, dbg_enable, int, 0644);

#define ET_DBG(args...)                                                        \
	do {                                                                   \
		if (dbg_enable) {                                              \
			pr_err(args);                                         \
		}                                                              \
	} while (0)

// static struct class* hello_class = NULL;

static const struct regmap_config et5907_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = ET5907_REG_CONTROL,
	// .cache_type	= REGCACHE_NONE,
	// .rd_table	= &et5907_no_reg_table,
	// .wr_table	= &et5907_no_reg_table,
};

static int et5907_regulator_dump_regs(struct et5907_regulator *regular)
{
	u8 regArr[0x1F];

	regmap_bulk_read(regular->regmap, 0x00, &regArr, 0x1F);
	ET_DBG("CHIPID: 0x%x\n", regArr[ET5907_REG_CHIPID]);
	ET_DBG("VERID: 0x%x\n", regArr[ET5907_REG_VERID]);
	ET_DBG("LDO_ILIMIT: 0x%x\n", regArr[ET5907_REG_LDO_ILIMIT]);
	ET_DBG("LDO_EN: 0x%x\n", regArr[ET5907_REG_LDO_EN]);
	ET_DBG("LDO1_VSET: 0x%x\n", regArr[ET5907_REG_LDO1_VSET]);
	ET_DBG("LDO2_VSET: 0x%x\n", regArr[ET5907_REG_LDO2_VSET]);
	ET_DBG("LDO3_VSET: 0x%x\n", regArr[ET5907_REG_LDO3_VSET]);
	ET_DBG("LDO4_VSET: 0x%x\n", regArr[ET5907_REG_LDO4_VSET]);
	ET_DBG("LDO5_VSET: 0x%x\n", regArr[ET5907_REG_LDO5_VSET]);
	ET_DBG("LDO6_VSET: 0x%x\n", regArr[ET5907_REG_LDO6_VSET]);
	ET_DBG("LDO7_VSET: 0x%x\n", regArr[ET5907_REG_LDO7_VSET]);
	ET_DBG("LDO12_SEQ: 0x%x\n", regArr[ET5907_REG_LDO12_SEQ]);
	ET_DBG("LDO34_SEQ: 0x%x\n", regArr[ET5907_REG_LDO34_SEQ]);
	ET_DBG("LDO56_SEQ: 0x%x\n", regArr[ET5907_REG_LDO56_SEQ]);
	ET_DBG("LDO7_SEQ: 0x%x\n", regArr[ET5907_REG_LDO7_SEQ]);
	ET_DBG("SEQ_CTR: 0x%x\n", regArr[ET5907_REG_SEQ_CTR]);
	ET_DBG("LDO_DIS: 0x%x\n", regArr[ET5907_REG_LDO_DIS]);
	ET_DBG("RESET: 0x%x\n", regArr[ET5907_REG_RESET]);
	ET_DBG("I2C_ADDR: 0x%x\n", regArr[ET5907_REG_I2C_ADDR]);
	ET_DBG("UVP_INT: 0x%x\n", regArr[ET5907_REG_UVP_INT]);
	ET_DBG("OVP_INT: 0x%x\n", regArr[ET5907_REG_OCP_INT]);
	ET_DBG("TSD_UVLO_INT: 0x%x\n", regArr[ET5907_REG_TSD_UVLO_INT]);
	ET_DBG("UVP_STAU: 0x%x\n", regArr[ET5907_REG_UVP_STAU]);
	ET_DBG("OCP_STAU: 0x%x\n", regArr[ET5907_REG_OCP_STAU]);
	ET_DBG("TSD_UVLO_STAU: 0x%x\n", regArr[ET5907_REG_TSD_UVLO_STAU]);
	ET_DBG("SUSD_STAU: 0x%x\n", regArr[ET5907_REG_SUSD_STAU]);
	ET_DBG("UVP_INTMA: 0x%x\n", regArr[ET5907_REG_UVP_INTMA]);
	ET_DBG("OCP_INTMA: 0x%x\n", regArr[ET5907_REG_OCP_INTMA]);
	ET_DBG("TSD_UVLO_INTMA: 0x%x\n", regArr[ET5907_REG_TSD_UVLO_INTMA]);

	return 0;
}

ssize_t et5907_reg_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct et5907_regulator *regular = dev_get_drvdata(dev);
	et5907_regulator_dump_regs(regular);
	return 0;
}

/*写设备属性val*/
ssize_t et5907_reg_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct et5907_regulator *regular =
		(struct et5907_regulator *)dev_get_drvdata(dev);
	int val = 0;
	int addr;
	int ret;

	ret = sscanf(buf, "%x:%x", &addr, &val);
	// val = simple_strtol(buf, NULL, 10);
	ET_DBG("REG%x: 0x%x\n", addr, val);
	if (ret != 2) {
		return -EINVAL;
	}
	ret = regmap_write(regular->regmap, addr, val);

	if (ret < 0)
		return ret;

	return count;
}

ssize_t et5907_regulator_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct et5907_regulator *regular = dev_get_drvdata(dev);
	int val = 0;
	int ret = 0;
	ret = regmap_read(regular->regmap, ET5907_REG_LDO_EN, &val);

	if (ret < 0)
		return ret;

	return 0;
}

/*写设备命令*/
ssize_t et5907_regulator_store(struct device *dev,
			       struct device_attribute *attr, const char *buf,
			       size_t count)
{
	struct et5907_regulator *regular =
		(struct et5907_regulator *)dev_get_drvdata(dev);
	int ret;
	char cmd;
	u32 input[2], addr, data;

	ret = sscanf(buf, "%c:", &cmd);
	switch (cmd) {
	case 'w':
		ret = sscanf(buf, "%c:%x:%x", &cmd, &input[0], &input[1]);
		if (ret != 3) {
			pr_err("erro! cmd format: echo w [addr] [value]\n");
			goto out;
		};
		addr = input[0] & 0xff;
		data = input[1] & 0xff;
		pr_info("cmd : %c %x %x\n\n", cmd, input[0], input[1]);
		regmap_write(regular->regmap, addr, data);
		regmap_read(regular->regmap, addr, &data);
		pr_info("new: %x %x\n", addr, data);
		break;
	case 'r':
		ret = sscanf(buf, "%c:%x", &cmd, &input[0]);
		if (ret != 2) {
			pr_err("erro! cmd format: echo r [addr]\n");
			goto out;
		};
		pr_info("cmd : %c %x\n\n", cmd, input[0]);
		addr = input[0] & 0xff;
		regmap_read(regular->regmap, addr, &data);
		pr_info("%x %x\n", input[0], data);
		break;
	default:
		pr_err("Unknown command\n");
		break;
	}

out:
	return count;
}

static struct device_attribute et5907_regulator_attrs[] = {
	__ATTR(et5907_regulator_info, 0664, et5907_reg_show, et5907_reg_store),
	__ATTR(et5907_regulator_set, 0664, et5907_regulator_show,
	       et5907_regulator_store),
};

static void et5907_init_sysfs(struct et5907_regulator *regular)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(et5907_regulator_attrs); i++) {
		ret = sysfs_create_file(&regular->dev->kobj,
					&et5907_regulator_attrs[i].attr);
		if (ret)
			dev_err(regular->dev,
				"create et5907 regulator node(%s) error\n",
				et5907_regulator_attrs[i].attr.name);
	}
}

static int et5907_regulator_enable(struct regulator_dev *rdev)
{
	struct et5907_regulator *info = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	int val;

	printk("et5907_regulator_enable  id= %d\n", id);
	printk("karlanz et5907_regulator_enable enter\n");
	if (info == NULL) {
		pr_err("regulator info null pointer\n");
		return -EINVAL;
	}

	//regmap_update_bits(rdev->regmap, ET5907_REG_LDO_EN,
	//			 rdev->desc->vsel_mask, 1);
	return regmap_update_bits(rdev->regmap, ET5907_REG_LDO_EN,
				 rdev->desc->vsel_mask, rdev->desc->vsel_mask);
	//regmap_write(rdev->regmap, ET5907_REG_LDO_EN, 0x24);
	regmap_read(rdev->regmap, ET5907_REG_LDO_EN, &val);
	ET_DBG("et5907_regulator_enable-->ET5907_REG_LDO_EN(0x03)  = %d", val);
	return 0;
}

static int et5907_regulator_disable(struct regulator_dev *rdev)
{
	struct et5907_regulator *info = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);

	ET_DBG("et5907_regulator_disable  id= %d\n", id);
	if (info == NULL) {
		pr_err("regulator info null pointer\n");
		return -EINVAL;
	}

	return regmap_update_bits(rdev->regmap, ET5907_REG_LDO_EN,
				 rdev->desc->vsel_mask, 0);
}

static int et5907_regulator_is_enabled(struct regulator_dev *rdev)
{
	struct et5907_regulator *info = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	int val;
	ET_DBG("et5907_regulator_is_enabled id= %d", id);
	if (info == NULL) {
		pr_err("regulator info null pointer\n");
		return -EINVAL;
	}

	regmap_read(rdev->regmap, ET5907_REG_LDO_EN, &val);
	ET_DBG("ET5907_REG_LDO_EN(0x03)  = %d", val);
	ET_DBG("ET5907 val= %d, vsel_mask=%d",val,rdev->desc->vsel_mask);
	if(val & (rdev->desc->vsel_mask)){

	 	return 1;
	}
	//return 1;
	return 0;
}

__attribute__((unused)) static int
et5907_get_voltage_regulator(struct regulator_dev *rdev)
{
	int ret;
	unsigned int val;
	struct et5907_regulator *info = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);

	ET_DBG("et5907_regulator_enable= %d", id);
	if (info == NULL) {
		pr_err("regulator info null pointer\n");
		return -EINVAL;
	}
	ret = regmap_read(rdev->regmap, ET5907_LDO_REG_INDEX(id), &val);
	if (ret != 0)
		return ret;

	return val;
}

__attribute__((unused)) static int
et5907_set_voltage_regulator(struct regulator_dev *rdev, unsigned int sel)
{
	struct et5907_regulator *info = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	ET_DBG("et5907_set_voltage_regulator id= %d", id);
	
	if (info == NULL) {
		pr_err("regulator info null pointer\n");
		return -EINVAL;
	}

	return regmap_write(rdev->regmap, ET5907_LDO_REG_INDEX(id), sel);
}

static int et5907_set_voltage(struct regulator_dev *rdev, int min_uV,
			      int max_uV, unsigned *selector)
{
	struct et5907_regulator *info = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);

	u8 val = 0;
	
	int ret;
	ET_DBG("et5907_reg_set_voltage id= %d min_uV=%d max_uV=%d mask=%d", id, min_uV,
	       max_uV,  rdev->desc->vsel_mask);
	if (info == NULL) {
		pr_err("regulator info null pointer\n");
		return -EINVAL;
	}
	if (min_uV != max_uV) {
		pr_err("Wrong input value\n");
		return -EINVAL;
	}

	if (id == ET5907_ID_REGULATOR1 || id == ET5907_ID_REGULATOR2) {
		if (min_uV > 1800000 || min_uV < 600000) {
			pr_err("min_uV or max_uV out of range\n");
			return -EINVAL;
		}
		val = (min_uV - 600000) / 6000;

	} else {
		if (min_uV > 3750000 || min_uV < 1200000) {
			pr_err("min_uV or max_uV out of range\n");
			return -EINVAL;
		}
		val = (min_uV - 1200000) / 10000;
	}
	ret = regmap_write(rdev->regmap, ET5907_LDO_REG_INDEX(id), val);
	if (ret < 0) {
		dev_err(info->dev, "Failed to et5907_set_voltage: %d\n", ret);
		return ret;
	}
	if (min_uV > 0) {
		return  regmap_update_bits(rdev->regmap, ET5907_REG_LDO_EN,
				 rdev->desc->vsel_mask, 1);
	}else {
		return  regmap_update_bits(rdev->regmap, ET5907_REG_LDO_EN,
				 rdev->desc->vsel_mask, 0);
	}
	
}


static int et5907_voltage_list(struct regulator_dev *rdev, unsigned index)
{
	int id = rdev_get_id(rdev);

	ET_DBG("et5907_voltage_list id= %d index=%d", id, index);

	if (id == ET5907_ID_REGULATOR1 || id == ET5907_ID_REGULATOR2) {
		return 200;

	} else {
		return 255;
	}
}

static int et5907_voltage_get(struct regulator_dev *rdev)
{
	struct et5907_regulator *info = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	int err;
	int val = 0;
	err = regmap_read(rdev->regmap, ET5907_LDO_REG_INDEX(id), &val);
	if (err < 0) {
		dev_err(info->dev, "Failed to et5907_voltage_get: %d\n", err);
		return -EINVAL;
	}
	if (id == ET5907_ID_REGULATOR1 || id == ET5907_ID_REGULATOR2) {
		return val * 6000 + 600000;

	} else {
		return val * 10000 + 1200000;
	}
}
// .get_voltage_sel = et5907_get_voltage_regulator,
// .set_voltage_sel = et5907_set_voltage_regulator,
static const struct regulator_ops et5907_regulator_ops = {
	.enable = et5907_regulator_enable,
	.disable = et5907_regulator_disable,
	.is_enabled = et5907_regulator_is_enabled,
	.set_voltage = et5907_set_voltage,
	.list_voltage = et5907_voltage_list,
	.get_voltage = et5907_voltage_get,	
};

int getIdByReg(int reg, int reg_val)
{
	if (reg == ET5907_REG_LDO_EN || reg == ET5907_REG_UVP_INT ||
	    reg == ET5907_REG_OCP_INT) {
		if ((reg_val & ET5907_BIT_0) == ET5907_BIT_0) {
			return ET5907_ID_REGULATOR1;
		}
		if ((reg_val & ET5907_BIT_1) == ET5907_BIT_1) {
			return ET5907_ID_REGULATOR2;
		}
		if ((reg_val & ET5907_BIT_2) == ET5907_BIT_2) {
			return ET5907_ID_REGULATOR3;
		}
		if ((reg_val & ET5907_BIT_3) == ET5907_BIT_3) {
			return ET5907_ID_REGULATOR4;
		}
		if ((reg_val & ET5907_BIT_4) == ET5907_BIT_4) {
			return ET5907_ID_REGULATOR5;
		}
		if ((reg_val & ET5907_BIT_5) == ET5907_BIT_5) {
			return ET5907_ID_REGULATOR6;
		}
		if ((reg_val & ET5907_BIT_6) == ET5907_BIT_6) {
			return ET5907_ID_REGULATOR7;
		}
	}
	return -1;
}

#ifdef ET5907_IRQ_EN
/**
 * et5907_irq_handler
 * 
 *
 **/
static irqreturn_t et5907_irq_handler(int irq, void *data)
{
	struct et5907_regulator *chip = data;
	int reg_val, err, ret = IRQ_NONE;
	int id = 0;
	ET_DBG("et5907_irq_handler");
	err = regmap_read(chip->regmap, ET5907_REG_UVP_INT, &reg_val);
	if (err < 0)
		goto error_i2c;

	if (reg_val) {
		ET_DBG("ET5907_REG_UVP_INT=0x%x", reg_val);
		id = getIdByReg(ET5907_REG_UVP_INT, reg_val);
		if (id < 0)
			goto error_id;
		regulator_notifier_call_chain(chip->rdev[id],
					      REGULATOR_EVENT_UNDER_VOLTAGE,
					      &reg_val);

		ret = IRQ_HANDLED;
		return ret;
	}

	err = regmap_read(chip->regmap, ET5907_REG_OCP_INT, &reg_val);

	if (err < 0)
		goto error_i2c;
	if (reg_val) {
		ET_DBG("ET5907_REG_OCP_INT=0x%x", reg_val);
		id = getIdByReg(ET5907_REG_OCP_INT, reg_val);
		if (id < 0)
			goto error_id;
		regulator_notifier_call_chain(
			chip->rdev[id], REGULATOR_EVENT_OVER_CURRENT, &reg_val);

		ret = IRQ_HANDLED;
		return ret;
	}

	err = regmap_read(chip->regmap, ET5907_REG_TSD_UVLO_INT, &reg_val);
	if (err < 0)
		goto error_i2c;

	if (reg_val) {
		ET_DBG("ET5907_REG_TSD_UVLO_INT=0x%x", reg_val);
		if (((reg_val & ET5907_TSD_TSD) == ET5907_TSD_TSD) ||
		    ((reg_val & ET5907_TSD_TSD_WRN) == ET5907_TSD_TSD_WRN)) {
			regulator_notifier_call_chain(chip->rdev[id],
						      REGULATOR_EVENT_OVER_TEMP,
						      &reg_val);

		} else if ((reg_val & ET5907_TSD_UVLO_VSYS) ==
			   ET5907_TSD_UVLO_VSYS) {
			regulator_notifier_call_chain(
				chip->rdev[id], REGULATOR_EVENT_VOLTAGE_CHANGE,
				&reg_val);

		} else {
			regulator_notifier_call_chain(
				chip->rdev[id], REGULATOR_EVENT_FAIL, &reg_val);
		}
		ret = IRQ_HANDLED;
	}

	return ret;
error_id:
	dev_err(chip->dev, "ID error : %d\n", err);
	return IRQ_NONE;
error_i2c:
	dev_err(chip->dev, "I2C error : %d\n", err);
	return IRQ_NONE;
}
#endif

#define REGULATOR_DESC
#ifdef REGULATOR_DESC
static struct regulator_desc et5907_regulator_desc[ET5907_MAX_REGULATORS] = {
	{
		.name = "et_ldo1",
		.id = ET5907_ID_REGULATOR1,
		.ops = &et5907_regulator_ops,
		// .n_voltages = 1,
	    //.uV_step = 6000;
	    //.min_uV = 600000;
	    //.n_voltages = (1100000 - 600000)/6000 + 1;		
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.vsel_mask = BIT(0),
	},
	{
		.name = "et_ldo2",
		.id = ET5907_ID_REGULATOR2,
		.ops = &et5907_regulator_ops,
		// .n_voltages = 1,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.vsel_mask = BIT(1),
	},
	{
		.name = "et_ldo3",
		.id = ET5907_ID_REGULATOR3,
		.ops = &et5907_regulator_ops,
		// .n_voltages = 1,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.vsel_mask = BIT(2),
	},
	{
		.name = "et_ldo4",
		.id = ET5907_ID_REGULATOR4,
		.ops = &et5907_regulator_ops,
		// .n_voltages = 1,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.vsel_mask = BIT(3),
	},
	{
		.name = "et_ldo5",
		.id = ET5907_ID_REGULATOR5,
		.ops = &et5907_regulator_ops,
		// .n_voltages = 1,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.vsel_mask = BIT(4),
	},
	{
		.name = "et_ldo6",
		.id = ET5907_ID_REGULATOR6,
		.ops = &et5907_regulator_ops,
		// .n_voltages = 1,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.vsel_mask = BIT(5),
	},
	{
		.name = "et_ldo7",
		.id = ET5907_ID_REGULATOR7,
		.ops = &et5907_regulator_ops,
		// .n_voltages = 1,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.vsel_mask = BIT(6),
	}
};

static int et5907_regulator_init(struct et5907_regulator *chip,
				 struct i2c_client *i2c)
{
	// struct regulator_init_data *init_data = dev_get_platdata(&i2c->dev);
	struct regulator_config config = {};
	// struct regulator_desc *desc ;
	int i, ret;

	// unsigned int data;
	/* Set up regulators */

	/* Register the regulators */
	for (i = 0; i < ET5907_MAX_REGULATORS; i++) {
		config.init_data = chip->pdata->init_data[i];
		config.dev = chip->dev;
		config.driver_data = chip;
		config.regmap = chip->regmap;
		config.of_node = chip->pdata->reg_node[i];

		chip->rdev[i] = devm_regulator_register(
			chip->dev, &et5907_regulator_desc[i], &config);
		if (IS_ERR(chip->rdev[i])) {
			ret = PTR_ERR(chip->rdev[i]);
			//	dev_err(chip->rdev[i], "error");
			dev_err(chip->dev,
				"Failed to register ET5907 regulator[ %s: %d]\n",
				et5907_regulator_desc[i].name, ret);
			return ret;
		}
	}

	return 0;
}
#endif

#define ET5907_REGULATOR_MATCH_EN

#ifdef ET5907_REGULATOR_MATCH_EN
/**
 * regulator_match
 * 
 * 
 * 
 */

__attribute__((unused)) static struct of_regulator_match
	et5907_regulator_matches[ET5907_MAX_REGULATORS] = {
		[ET5907_ID_REGULATOR1] = { .name = "et_ldo1" },
		[ET5907_ID_REGULATOR2] = { .name = "et_ldo2" },
		[ET5907_ID_REGULATOR3] = { .name = "et_ldo3" },
		[ET5907_ID_REGULATOR4] = { .name = "et_ldo4" },
		[ET5907_ID_REGULATOR5] = { .name = "et_ldo5" },
		[ET5907_ID_REGULATOR6] = { .name = "et_ldo6" },
		[ET5907_ID_REGULATOR7] = { .name = "et_ldo7" },

	};

/**
 * parse dt tree data to et5907 regulator
 * 
 * 
 * 
 */

static struct et5907_pdata *et5907_regulator_parse_dt(struct device *dev)
{
	struct et5907_pdata *pdata;
	struct device_node *node;
	int i, ret, n;

	node = of_get_child_by_name(dev->of_node, "regulators");
	// struct of_regulator_match *match;

	if (!node) {
		dev_err(dev, "regulator node not found\n");
		return ERR_PTR(-ENODEV);
	}

	ret = of_regulator_match(dev, node, et5907_regulator_matches,
				 ARRAY_SIZE(et5907_regulator_matches));
	of_node_put(node);
	if (ret < 0) {
		dev_err(dev, "Error parsing regulator init data: %d\n", ret);
		return ERR_PTR(-EINVAL);
	}
	pdata = devm_kzalloc(dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return ERR_PTR(-ENOMEM);

	n = 0;

	for (i = 0; i < ARRAY_SIZE(et5907_regulator_matches); i++) {
		if (!et5907_regulator_matches[i].init_data)
			continue;

		pdata->init_data[n] = et5907_regulator_matches[i].init_data;
		pdata->reg_node[n] = et5907_regulator_matches[i].of_node;
		n++;
	}

	return pdata;
}
#endif

/*
 * I2C driver interface functions
 */
static int et5907_i2c_probe(struct i2c_client *i2c,
			    const struct i2c_device_id *id)
{
	int error, ret;
	unsigned int data;
	struct et5907_regulator *chip;
	// struct device_node *of_node[ET5907_MAX_REGULATORS] = {};
	// struct et5907_platform_data pdata_of, *pdata;
    
	chip = devm_kzalloc(&i2c->dev, sizeof(struct et5907_regulator),
			    GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	dev_err(chip->dev, "karlanz-->et5907_i2c_probe-->enter\n");
	chip->dev = &i2c->dev;
	chip->regmap = devm_regmap_init_i2c(i2c, &et5907_regmap_config);
	if (IS_ERR(chip->regmap)) {
		error = PTR_ERR(chip->regmap);
		dev_err(chip->dev, "Failed to allocate register map: %d\n",
			error);
		return error;
	}

	i2c_set_clientdata(i2c, chip);

	chip->pdata = i2c->dev.platform_data;

	ret = regmap_read(chip->regmap, ET5907_REG_CHIPID, &data);
	dev_err(chip->dev, "karlanz-->read DEVICE_ID: %d\n", data);
	if (ret < 0) {
		dev_err(chip->dev, "Failed to read DEVICE_ID reg: %d\n", ret);
		return ret;
	}

	switch (data) {
	case ET5907_DEVICE_ID:
		chip->chip_id = ET5907;
		break;
	default:
		dev_err(chip->dev, "Unsupported device id = 0x%x.\n", data);
		return -ENODEV;
	}

	if (!chip->pdata)
		chip->pdata = et5907_regulator_parse_dt(chip->dev);

	if (IS_ERR(chip->pdata)) {
		dev_err(chip->dev, "No regulators defined for the platform\n");
		return PTR_ERR(chip->pdata);
	}

	// if (IS_ERR(chip->pdata)) {
	// 	dev_err(chip->dev, "No regulators defined for the platform\n");
	// 	return PTR_ERR(chip->pdata);
	// }
#ifdef ET5907_IRQ_EN
	chip->chip_irq = i2c->irq;

	if (chip->chip_irq != 0) {
		ret = regmap_write(chip->regmap, ET5907_REG_UVP_INTMA, 0x00);
		if (ret < 0) {
			dev_err(chip->dev,
				"Failed to mask ET5907_REG_UVP_INTMA reg: %d\n",
				ret);
			return ret;
		}

		ret = regmap_write(chip->regmap, ET5907_REG_OCP_INTMA, 0x00);
		if (ret < 0) {
			dev_err(chip->dev,
				"Failed to mask ET5907_REG_OCP_INTMA reg: %d\n",
				ret);
			return ret;
		}

		ret = regmap_write(chip->regmap, ET5907_REG_TSD_UVLO_INTMA,
				   0x00);
		if (ret < 0) {
			dev_err(chip->dev,
				"Failed to mask ET5907_REG_TSD_UVLO_INTMA reg: %d\n",
				ret);
			return ret;
		}

		ret = devm_request_threaded_irq(chip->dev, chip->chip_irq, NULL,
						et5907_irq_handler,
						IRQF_TRIGGER_LOW | IRQF_ONESHOT,
						"et5907", chip);
		if (ret != 0) {
			dev_err(chip->dev, "Failed to request IRQ: %d\n",
				chip->chip_irq);
			return ret;
		}
	} else {
		dev_warn(chip->dev, "No IRQ configured\n");
	}
#endif

	et5907_init_sysfs(chip);

#ifdef REGULATOR_DESC

	ret = et5907_regulator_init(chip, i2c);
#endif
	if (ret < 0) {
		dev_err(chip->dev, "Failed to initialize regulator: %d\n", ret);
		goto error;
	}

	dev_info(chip->dev, "initialize regulator success");
    dev_err(chip->dev, "karlanz-->et5907_i2c_probe-->exit\n");
error:
	return ret;
}

static const struct i2c_device_id et5907_i2c_id[] = {
	{ "et5907", ET5907 },
	{},
};
MODULE_DEVICE_TABLE(i2c, et5907_i2c_id);

#ifdef CONFIG_OF
static const struct of_device_id et5907_dt_ids[] = {
	{ .compatible = "etek,et5907", .data = &et5907_i2c_id[0] },
	{},
};
MODULE_DEVICE_TABLE(of, et5907_dt_ids);
#endif

static struct i2c_driver et5907_regulator_driver = {
	.driver = {
		.name = "et5907",
		.of_match_table = of_match_ptr(et5907_dt_ids),
	},
	.probe = et5907_i2c_probe,
	.id_table = et5907_i2c_id,
};

module_i2c_driver(et5907_regulator_driver);

MODULE_AUTHOR("Sommer Jiang <jiangs@etek.com.cn>");
MODULE_DESCRIPTION("Regulator device driver for ETEK ET5907");
MODULE_LICENSE("GPL");
