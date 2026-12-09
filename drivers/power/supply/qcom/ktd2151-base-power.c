/*
 * KTD2151 battery monitor I2C driver
 *
 * Copyright (C) 2015 Texas Instruments Incorporated - http://www.ti.com/
 *	Andrew F. Davis <afd@ti.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed "as is" WITHOUT ANY WARRANTY of any
 * kind, whether express or implied; without even the implied warranty
 * of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <asm/unaligned.h>

#include <linux/power/ktd2151_battery.h>

static DEFINE_IDR(battery_id);
static DEFINE_MUTEX(battery_mutex);

static int ktd2151_battery_i2c_read(struct ktd2151_device_info *di, u8 reg,
				    bool single)
{
	struct i2c_client *client = to_i2c_client(di->dev);
	struct i2c_msg msg[2];
	u8 data[2];
	int ret;

	if (!client->adapter)
		return -ENODEV;

	msg[0].addr = client->addr;
	msg[0].flags = 0;
	msg[0].buf = &reg;
	msg[0].len = sizeof(reg);
	msg[1].addr = client->addr;
	msg[1].flags = I2C_M_RD;
	msg[1].buf = data;
	if (single)
		msg[1].len = 1;
	else
		msg[1].len = 2;

	ret = i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));
	if (ret < 0)
		return ret;

	if (!single)
		ret = get_unaligned_le16(data);
	else
		ret = data[0];

	return ret;
}

static int ktd2151_battery_i2c_write(struct ktd2151_device_info *di, u8 reg,
				     int value, bool single)
{
	struct i2c_client *client = to_i2c_client(di->dev);
	struct i2c_msg msg;
	u8 data[4];
	int ret;

	if (!client->adapter)
		return -ENODEV;

	data[0] = reg;
	if (single) {
		data[1] = (u8) value;
		msg.len = 2;
	} else {
		put_unaligned_le16(value, &data[1]);
		msg.len = 3;
	}

	msg.buf = data;
	msg.addr = client->addr;
	msg.flags = 0;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret < 0)
		return ret;
	if (ret != 1)
		return -EINVAL;
	return 0;
}

static int ktd2151_battery_i2c_bulk_read(struct ktd2151_device_info *di, u8 reg,
					 u8 *data, int len)
{
	struct i2c_client *client = to_i2c_client(di->dev);
	int ret;

	if (!client->adapter)
		return -ENODEV;

	ret = i2c_smbus_read_i2c_block_data(client, reg, len, data);
	if (ret < 0)
		return ret;
	if (ret != len)
		return -EINVAL;
	return 0;
}

static int ktd2151_battery_i2c_bulk_write(struct ktd2151_device_info *di,
					  u8 reg, u8 *data, int len)
{
	struct i2c_client *client = to_i2c_client(di->dev);
	struct i2c_msg msg;
	u8 buf[33];
	int ret;

	if (!client->adapter)
		return -ENODEV;

	buf[0] = reg;
	memcpy(&buf[1], data, len);

	msg.buf = buf;
	msg.addr = client->addr;
	msg.flags = 0;
	msg.len = len + 1;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret < 0)
		return ret;
	if (ret != 1)
		return -EINVAL;
	return 0;
}

static int ktd2151_battery_setup (struct ktd2151_device_info *di)
{
//	int ret;
	u8 reg;
	u8 data;
	int len = 1;

pr_err("%s:%d\n", __func__, __LINE__);
//set vops 5.5v
        reg = 0x00;
  	data = 0x0F;
        ktd2151_battery_i2c_bulk_write(di,reg,&data,len);

//set vneg 5.5v
        reg = 0x01;
  	data = 0x0F;
        ktd2151_battery_i2c_bulk_write(di,reg,&data,len);

//contorl open vops&vneg
        reg = 0x03;
  	data = 0x03;
        ktd2151_battery_i2c_bulk_write(di,reg,&data,len);
	return 0;
}

static int ktd2151_battery_i2c_probe(struct i2c_client *client,
				     const struct i2c_device_id *id)
{
	struct ktd2151_device_info *di;
	int ret;
	char *name;
	int num;

	/* Get new ID for the new battery device */
	mutex_lock(&battery_mutex);
	num = idr_alloc(&battery_id, client, 0, 0, GFP_KERNEL);
	mutex_unlock(&battery_mutex);
	if (num < 0)
		return num;

	name = devm_kasprintf(&client->dev, GFP_KERNEL, "%s-%d", id->name, num);
	if (!name)
		goto err_mem;

	di = devm_kzalloc(&client->dev, sizeof(*di), GFP_KERNEL);
	if (!di)
		goto err_mem;

	di->id = num;
	di->dev = &client->dev;
	//di->chip = id->driver_data;
	di->name = name;

	di->bus.read = ktd2151_battery_i2c_read;
	di->bus.write = ktd2151_battery_i2c_write;
	di->bus.read_bulk = ktd2151_battery_i2c_bulk_read;
	di->bus.write_bulk = ktd2151_battery_i2c_bulk_write;

	ret = ktd2151_battery_setup(di);
	if (ret)
		goto err_failed;


	i2c_set_clientdata(client, di);

	return 0;

err_mem:
	ret = -ENOMEM;

err_failed:
	mutex_lock(&battery_mutex);
	idr_remove(&battery_id, num);
	mutex_unlock(&battery_mutex);

	return ret;
}

static int ktd2151_battery_i2c_remove(struct i2c_client *client)
{
	struct ktd2151_device_info *di = i2c_get_clientdata(client);

	mutex_lock(&battery_mutex);
	idr_remove(&battery_id, di->id);
	mutex_unlock(&battery_mutex);

	return 0;
}

static const struct i2c_device_id ktd2151_i2c_id_table[] = {
	{ "ktd2151", 0 },
	{},
};
MODULE_DEVICE_TABLE(i2c, ktd2151_i2c_id_table);

#ifdef CONFIG_OF
static const struct of_device_id ktd2151_battery_i2c_of_match_table[] = {
	{ .compatible = "ktd,ktd2151" },
	{},
};
MODULE_DEVICE_TABLE(of, ktd2151_battery_i2c_of_match_table);
#endif

static struct i2c_driver ktd2151_battery_i2c_driver = {
	.driver = {
		.name = "ktd2151-battery",
		.of_match_table = of_match_ptr(ktd2151_battery_i2c_of_match_table),
	},
	.probe = ktd2151_battery_i2c_probe,
	.remove = ktd2151_battery_i2c_remove,
	.id_table = ktd2151_i2c_id_table,
};
module_i2c_driver(ktd2151_battery_i2c_driver);

MODULE_AUTHOR("Andrew F. Davis <afd@ti.com>");
MODULE_DESCRIPTION("KTD2151 battery monitor i2c driver");
MODULE_LICENSE("GPL");
