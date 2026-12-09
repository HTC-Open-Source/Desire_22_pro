/*
 * et5907-regulator.h - Regulator definitions for ET5907
 * Copyright (C) 2021  ETEK Semiconductor Ltd.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#ifndef __ET5907_REGISTERS_H__
#define __ET5907_REGISTERS_H__

/* System Control and Event Registers */


#include <linux/regulator/machine.h>


#define ET5907_REG_CONTROL		0x1E


/* ET5907 REGULATOR IDs */
// #define ET5907_ID_REGULATOR1	0
// #define ET5907_ID_REGULATOR2	1
// #define ET5907_ID_REGULATOR3	2
// #define ET5907_ID_REGULATOR4	3
// #define ET5907_ID_REGULATOR5	4
// #define ET5907_ID_REGULATOR6	5
// #define ET5907_ID_REGULATOR7	6

// #define ET5907_MAX_REGULATORS	7

/* Regulators */
enum {
	ET5907_ID_REGULATOR1,
	ET5907_ID_REGULATOR2,
	ET5907_ID_REGULATOR3,
	ET5907_ID_REGULATOR4,
	ET5907_ID_REGULATOR5,
	ET5907_ID_REGULATOR6,
	ET5907_ID_REGULATOR7,
	ET5907_MAX_REGULATORS,
};
enum et5907_chip_id {
	ET5907,
};

struct et5907_pdata {
	/*
	 * Number of regulator
	 */
	struct device_node *reg_node[ET5907_MAX_REGULATORS];
	struct regulator_init_data *init_data[ET5907_MAX_REGULATORS];
};

/**
 * et5907_regulator_data - regulator data
 * @id: regulator id
 * @name: regulator name
 * @init_data: regulator init data
 * @of_node: device tree node (optional)
 */
struct et5907_regulator_data {
	int id;
	const char *name;
	struct regulator_init_data *init_data;
	struct device_node *of_node;
};

/**
 * et5907_platform_data - platform data for et5907
 * @num_regulators: number of regulators used
 * @regulators: pointer to regulators used
 */
struct et5907_platform_data {
	int num_regulators;
	struct et5907_regulator_data *regulators;
};


struct et5907_regulator {
	struct device *dev;
	struct regmap *regmap;
	struct et5907_pdata *pdata;
	struct regulator_dev *rdev[ET5907_MAX_REGULATORS];
	int num_regulator;
	int chip_irq;
	int chip_id;
};



#define	ET5907_REG_CHIPID			0x00
/* */
#define	ET5907_REG_VERID			0x01
/* 2 LDO_ILIMIT Register ----LDO Current Limit Selection. Default = 0x7F */
#define	ET5907_REG_LDO_ILIMIT			0x02

/* LDOs Chip enable control register. Default = 0x00 */
#define	ET5907_REG_LDO_EN			0x03
/* Regulator LDO VOLTAGE SET Registers VOUT =0.600V + [d*6mV] */
#define	ET5907_REG_LDO1_VSET			0x04
#define	ET5907_REG_LDO2_VSET			0x05
/* Regulator LDO VOLTAGE SET Registers VOUT ==1.200V + [d*10mV] */
#define	ET5907_REG_LDO3_VSET			0x06
#define	ET5907_REG_LDO4_VSET			0x07
#define	ET5907_REG_LDO5_VSET			0x08
#define	ET5907_REG_LDO6_VSET			0x09
#define	ET5907_REG_LDO7_VSET			0x0A
/* Power sequence setting register. Default = 0x00 */
#define	ET5907_REG_LDO12_SEQ			0x0B
#define	ET5907_REG_LDO34_SEQ			0x0C
#define	ET5907_REG_LDO56_SEQ			0x0D
#define	ET5907_REG_LDO7_SEQ			0x0E
/* Power sequence setting and status register.  */
#define	ET5907_REG_SEQ_CTR			0x0F
/* Discharge Resistor Selection. Default = 0x7 */
#define	ET5907_REG_LDO_DIS			0x10
/* */
#define	ET5907_REG_RESET			0x11
/* */
#define	ET5907_REG_I2C_ADDR			0x12
/* */
#define	ET5907_REG_UVP_INT			0x15
/* */
#define	ET5907_REG_OCP_INT			0x16
/* bit definitions of  TSD AND UVLO INTERRUPT REGISTER */
#define	ET5907_REG_TSD_UVLO_INT			0x17
#define ET5907_TSD_UVLO_LDO12		(1 << 0)
#define ET5907_TSD_UVLO_LDO34		(1 << 1)
#define ET5907_TSD_UVLO_LDO5		(1 << 2)
#define ET5907_TSD_UVLO_LDO6		(1 << 3)
#define ET5907_TSD_UVLO_LDO7		(1 << 4)
#define ET5907_TSD_UVLO_VSYS		(1 << 5)
#define ET5907_TSD_TSD_WRN		(1 << 6)
#define ET5907_TSD_TSD		(1 << 7)

/* */
#define	ET5907_REG_UVP_STAU			0x18
/* */
#define	ET5907_REG_OCP_STAU		    0x19
/* */
#define	ET5907_REG_TSD_UVLO_STAU			0x1A
/* */
#define	ET5907_REG_SUSD_STAU			0x1B
/* */
#define	ET5907_REG_UVP_INTMA			0x1C
/* */
#define	ET5907_REG_OCP_INTMA		0x1D
/* */
#define	ET5907_REG_TSD_UVLO_INTMA		0x1E
/* bit definitions of  TSD AND UVLO MASK INTERRUPT REGISTER */
#define ET5907_MASK_UVLO_LDO12		(1 << 0)
#define ET5907_MASK_UVLO_LDO34		(1 << 1)
#define ET5907_MASK_UVLO_LDO5		(1 << 2)
#define ET5907_MASK_UVLO_LDO6		(1 << 3)
#define ET5907_MASK_UVLO_LDO7		(1 << 4)
#define ET5907_MASK_UVLO_VSYS		(1 << 5)
#define ET5907_MASK_TSD_WRN		(1 << 6)
#define ET5907_MASK_TSD		(1 << 7)




#define ET5907_LDO_REG_INDEX(n)		(ET5907_REG_LDO1_VSET + (n))

/* DEVICE IDs */
#define ET5907_DEVICE_ID	0x01

#define ET5907_BIT_0		(1 << 0)
#define ET5907_BIT_1		(1 << 1)
#define ET5907_BIT_2		(1 << 2)
#define ET5907_BIT_3		(1 << 3)
#define ET5907_BIT_4		(1 << 4)
#define ET5907_BIT_5		(1 << 5)
#define ET5907_BIT_6		(1 << 6)
#define ET5907_BIT_7		(1 << 7)

#endif	/* __ET5907_REGISTERS_H__ */
