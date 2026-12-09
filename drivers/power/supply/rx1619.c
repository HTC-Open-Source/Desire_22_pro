/**
 * @file   rx1619.c
 * @author  <colin>
 * @date   2019-04-09
 *
 * @brief
 *
 *
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/sched.h>
#include <linux/i2c.h>
#include <linux/sysfs.h>
#include <linux/power_supply.h>
#include <asm/unaligned.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/interrupt.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/ioctl.h>
#include <asm/uaccess.h>

#include "rx1619.h"

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
#include <linux/input.h>

#define KEY_WIRELESS 0x255
#endif

#define rx1619_DRIVER_NAME      "rx1619"

#define EPP_MODE             1
#define BPP_MODE             0

u8 fod_param[8]={
0x44, 0x1E,
0x44, 0x37,
0x3A, 0x46,
0x37, 0x5A
};

/* used registers define */
#define REG_RX_SENT_CMD      0x0000
#define REG_RX_SENT_DATA1    0x0001
#define REG_RX_SENT_DATA2    0x0002
#define REG_RX_SENT_DATA3    0x0003
#define REG_RX_SENT_DATA4    0x0004
#define REG_RX_SENT_DATA5    0x0005
#define REG_RX_SENT_DATA6    0x0006
#define REG_RX_REV_CMD       0x0020
#define REG_RX_REV_DATA1     0x0021
#define REG_RX_REV_DATA2     0x0022
#define REG_RX_REV_DATA3     0x0023
#define REG_RX_REV_DATA4     0x0024

#define REG_CEP_VALUE        0x0008
#define REG_RX_VOUT          0x0009
#define REG_RX_VRECT         0x000a
#define REG_RX_IOUT          0x000b

#define REG_AP_RX_COMM       0x000C

#define AP_REV_DATA_OK       0xaa
#define AP_SENT_DATA_OK      0x55

#define MIN_VOUT            4000
#define MAX_VOUT            21000


static struct rx1619_chg *g_chip;
static u8 g_fw_boot_id = 0;
static u8 g_fw_rx_id;
static u8 g_fw_tx_id;
static u8 g_hw_id_h,g_hw_id_l;
static u8 rx_bin_project_id_h;
static u8 rx_bin_project_id_l;

static u8 g_USB_TYPE = 1;
static u32 g_fw_data_lenth;
//static u8 boot_fw_version;
static u8 rx_fw_version;
//static u8 tx_fw_version;
static int g_Delta;
static bool g_rx1619_restart_flag = false;

#define BOOT_AREA   0
#define RX_AREA     1
#define TX_AREA     2

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
bool OTG_STAT = false;
bool DEV_STAT = false;
bool CC_STAT = false;
bool WIP_PRESENT = false;
EXPORT_SYMBOL_GPL(OTG_STAT);
EXPORT_SYMBOL_GPL(DEV_STAT);
EXPORT_SYMBOL_GPL(CC_STAT);
EXPORT_SYMBOL_GPL(WIP_PRESENT);
#endif

int IS_EPP;
int IS_EPP_15W;
EXPORT_SYMBOL_GPL(IS_EPP);
EXPORT_SYMBOL_GPL(IS_EPP_15W);

struct rx1619_chg {
	char *name;
	struct i2c_client *client;
	struct device *dev;
	struct regmap       *regmap;
	unsigned int tx_on_gpio;
//	unsigned int flagn_gpio;
	unsigned int enable_gpio;
	unsigned int irq_gpio;
	unsigned int power_good_gpio;
	unsigned int power_good_irq;
	int online;
	struct pinctrl *rx_pinctrl;
	struct pinctrl_state *rx_gpio_active;
	struct pinctrl_state *rx_gpio_suspend;
	struct delayed_work    wireless_int_work;
	struct delayed_work    wireless_det_work;
	struct delayed_work    tx_recheck_work;
	struct delayed_work    chg_monitor_work;
	struct mutex    wireless_chg_lock;
	struct mutex    wireless_chg_int_lock;

	struct power_supply    *wip_psy;
	struct power_supply_desc    wip_psy_d;
	struct power_supply *batt_psy;
	struct power_supply    *dc_psy;
	struct power_supply    *wireless_psy;
	struct power_supply *usb_psy;

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	struct input_dev *input_wireless;
#endif

	u8 fod_mode;
	int epp;
	//int auth;
	bool txon;
	bool is_suspend;
	bool present;
	bool fw_update;

	u8 *rx_fw_bin;
	int rx_fw_len;
	bool need_update_firmware;
};


static int rx1619_read(struct rx1619_chg *chip, u8 *val, u16 addr)
{
	unsigned int temp;
	int rc;

	rc = regmap_read(chip->regmap, addr, &temp);
	if (rc >= 0) {
		*val = (u8)temp;
		//dev_err(chip->dev, "[rx1619] [%s] [0x%04x] = [0x%x] \n", __func__, addr, *val);
	}

	return rc;
}


static int rx1619_write(struct rx1619_chg *chip, u8 val, u16 addr)
{
	int rc = 0;

	rc = regmap_write(chip->regmap, addr, val);
	if (rc >= 0)
	{
		//dev_err(chip->dev, "[rx1619] [%s] [0x%04x] = [0x%x] \n", __func__, addr, *val);
	}

	return rc;
}


static int rx1619_read_buffer(struct rx1619_chg *chip, u8 *buf, u16 addr, u32 size)
{
    return regmap_bulk_read(chip->regmap, addr, buf, size);
}


static int rx1619_write_buffer(struct rx1619_chg *chip, u8 *val, u16 addr, u32 size)
{
    return regmap_bulk_write(chip->regmap, addr, val, size);
}

/*****************************/

/*
reverse charging function
*/
unsigned int rx1619_start_tx_function(struct rx1619_chg *chip)
{
	u16 ret = 0;

	ret = rx1619_write(chip, 0x20, 0x000d); //0x10 rx, 0x20 tx
	dev_info(chip->dev, "[%s] ret = %d\n", __func__, ret);

	return ret;
}

unsigned int rx1619_is_tx_mode(struct rx1619_chg *chip)
{
	u8 data = 0;

	rx1619_read(chip, &data, 0x000d);
	dev_info(chip->dev, "[%s] data = %d\n", __func__, data);
	if (data == 0x20)
		return 1;
	else
		return 0;
}

static void rx1619_wi_boost_en(int enable)
{
	if (gpio_is_valid(g_chip->tx_on_gpio)) {
		gpio_set_value(g_chip->tx_on_gpio, enable);
		pr_err("set wi_boost_en %s\n", enable ? "on" : "off");
		if (enable)
				msleep(100);
	}
}

static int rx_get_property_names(struct rx1619_chg *chip)
{
	chip->batt_psy = power_supply_get_by_name("battery");
	if (!chip->batt_psy) {
		dev_err(chip->dev, "no batt_psy,return\n");
		return -EINVAL;
	}

	chip->dc_psy = power_supply_get_by_name("dc");
	if (!chip->dc_psy) {
		dev_err(chip->dev, "no dc_psy,return\n");
		return -EINVAL;
	}

	chip->wireless_psy = power_supply_get_by_name("wireless");
	if (!chip->wireless_psy) {
		dev_err(chip->dev, "no wireless_psy,return\n");
		return -EINVAL;
	}

	chip->usb_psy = power_supply_get_by_name("usb");
	if (!chip->usb_psy) {
		dev_err(chip->dev, "[idt] no usb_psy,return\n");
		return -EINVAL;
	}

	return 0;
}

unsigned int rx1619_get_cep_value(struct rx1619_chg *chip)
{
	u8 data = 0;

	rx1619_read(chip, &data, REG_CEP_VALUE);//cep-0x0008
	dev_info(chip->dev, "[%s] cep value=0x%x \n",
				__func__, data);

	return data;
}


unsigned int rx1619_get_rx_vrect(struct rx1619_chg *chip)
{
	u16 vrect = 0;
	u8  data = 0;

	rx1619_read(chip, &data, 0x000A);//vrect-0x000A
	vrect = (data*27500) >> 8;
	dev_info(chip->dev, "[rx1619] [%s] data=%d, Vrect=%d mV \n",
				__func__, data, vrect);

	return vrect;
}

unsigned int rx1619_get_rx_vout(struct rx1619_chg *chip)
{
	u16 vout = 0;
	u8  data = 0;

	rx1619_read(chip, &data, 0x0009);//vout-0x0009
	vout = (int)(data*22500) >> 8;
	dev_info(chip->dev, "[rx1619] [%s] data=%d, Vout=%d mV \n",
				__func__, data, vout);

	return vout;
}

unsigned int rx1619_get_rx_iout(struct rx1619_chg *chip)
{
	u16 iout = 0;
	u8  data = 0;

	rx1619_read(chip, &data, 0x000B);//Iout-0x000B
	iout = (int)(data*2500) >> 8;
	dev_info(chip->dev, "[rx1619] [%s] data=%d, iout=%d mA \n",
				__func__, data, iout);

	return iout;
}


int rx1619_set_vout(struct rx1619_chg *chip, int volt)
{
	u8 value_h,value_l,ret;
	u16 vout_set,vrect_set;

	if ((volt < MIN_VOUT) && (volt > MAX_VOUT))
	{
		volt = 6000;  //6V
	}

	volt += g_Delta;
	dev_info(chip->dev, "[rx1619] [%s] volt = %d, g_Delta=%d \n",
				__func__, volt, g_Delta);

	vout_set = (u16)((volt*3352) >> 16);//(u16)(volt*1023/20000)
	vrect_set = (u16)(((volt+200)*2438) >> 16);//((volt+200)*1023/27500)

	value_h = (u8)(vout_set >> 8);
	value_l = (u8)(vout_set & 0xFF);
	ret = rx1619_write(chip, value_h, 0x0001);
	ret = rx1619_write(chip, value_l, 0x0002);

	value_h = (u8)(vrect_set >> 8);
	value_l = (u8)(vrect_set & 0xFF);
	ret = rx1619_write(chip, value_h, 0x0003);
	ret = rx1619_write(chip, value_l, 0x0004);

	ret = rx1619_write(chip, 0x80, 0x0000);
	ret = rx1619_write(chip, 0x55, 0x000C);

	return ret;
}


bool rx1619_is_vout_on(struct rx1619_chg *chip)
{
	bool vout_status = false;
	unsigned int  voltage = 0;

	voltage = rx1619_get_rx_vout(chip);

	dev_err(chip->dev, "[rx1619] [%s] Vout = %d \n", __func__, voltage);

	if((voltage > MIN_VOUT) && (voltage < MAX_VOUT))//4V~21V
	{
		vout_status = true;
	}
	else
	{
		vout_status = false;
	}

	return vout_status;
}


//mode1: gain_code = gain/1000*65535/100; offset_code = offset/100
//mode2,3,4: gain_code = gain/1000*65535; offset_code = offset/10
void rx1619_set_fod_param(struct rx1619_chg *chip, u8 mode)
{
	rx1619_write(chip, 0x85, REG_RX_SENT_CMD);//send fod parameters

	if (mode == 1) {
		rx1619_write(chip, 0x1, REG_RX_SENT_DATA1);
		rx1619_write(chip, fod_param[0], REG_RX_SENT_DATA2);
		rx1619_write(chip, fod_param[1], REG_RX_SENT_DATA3);
		chip->fod_mode = 0x1;
		dev_info(chip->dev, "[%s] 0x%x,0x%x \n", __func__, fod_param[0], fod_param[1]);
	} else if (mode == 2) {
		rx1619_write(chip, 0x2, REG_RX_SENT_DATA1);
		rx1619_write(chip, fod_param[2], REG_RX_SENT_DATA2);
		rx1619_write(chip, fod_param[3], REG_RX_SENT_DATA3);
		chip->fod_mode = 0x2;
		dev_info(chip->dev, "[%s] 0x%x,0x%x \n", __func__, fod_param[2], fod_param[3]);
	} else if (mode == 3) {
		rx1619_write(chip, 0x3, REG_RX_SENT_DATA1);
		rx1619_write(chip, fod_param[4], REG_RX_SENT_DATA2);
		rx1619_write(chip, fod_param[5], REG_RX_SENT_DATA3);
		chip->fod_mode = 0x3;
		dev_info(chip->dev, "[%s] 0x%x,0x%x \n", __func__, fod_param[4], fod_param[5]);
	} else if (mode == 4) {
		rx1619_write(chip, 0x4, REG_RX_SENT_DATA1);
		rx1619_write(chip, fod_param[6], REG_RX_SENT_DATA2);
		rx1619_write(chip, fod_param[7], REG_RX_SENT_DATA3);
		chip->fod_mode = 0x4;
		dev_info(chip->dev, "[%s] 0x%x,0x%x \n", __func__, fod_param[6], fod_param[7]);
	}

	rx1619_write(chip, AP_SENT_DATA_OK, REG_AP_RX_COMM);
	dev_info(chip->dev, "[%s] mode = 0x%x \n", __func__, mode);
}


static void determine_initial_status(struct rx1619_chg *chip)
{
	bool vout_on = false;

	vout_on = rx1619_is_vout_on(chip);
	if (vout_on) {
		g_rx1619_restart_flag = true;
	}

	dev_err(chip->dev, "[%s] initial vout_on = %d \n",
				__func__, vout_on);
}

/****************************/


/////////////////////////////////
static int rx1619_enter_write_mode(struct rx1619_chg *chip)
{
	int ret;

	dev_err(chip->dev, "[rx1619] [%s] enter \n", __func__);

	ret = rx1619_write(chip, 0x01, 0x0017);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x30, 0x1000);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x5a, 0x001a);
	if (ret < 0)
		return ret;

	return 1;
}


static int rx1619_exit_write_mode(struct rx1619_chg *chip)
{
	int ret;

	dev_err(chip->dev, "[rx1619] [%s] enter \n", __func__);

	ret = rx1619_write(chip, 0x00, 0x001a);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x00, 0x0017);
	if (ret < 0)
		return ret;

	return 1;
}

static int rx1619_enter_read_mode(struct rx1619_chg *chip)
{
	int ret;

	dev_err(chip->dev, "[rx1619] [%s] enter \n", __func__);

	ret = rx1619_write(chip, 0x01, 0x0017);
	if (ret < 0)
		return ret;

	return 1;
}

static int rx1619_exit_read_mode(struct rx1619_chg *chip)
{
	int ret;

	dev_err(chip->dev, "[rx1619] [%s] enter \n", __func__);

	ret = rx1619_write(chip, 0x00, 0x0017);
	if (ret < 0)
		return ret;

	return 1;
}

static int rx1619_read_pause(struct rx1619_chg *chip)
{
	int ret;

	ret = rx1619_write(chip, 0x02, 0x0018);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x00, 0x0018);
	if (ret < 0)
		return ret;

	return 1;
}


static bool rx1619_check_confirm_data(struct rx1619_chg *chip, u8 confirm_data)
{
	u16 addr = 0;
	u8  addr_h, addr_l;
	u8 data[4] = {0, 0, 0, 0};

	/************prepare_for_mtp_read************/
	rx1619_write(chip, 0x69, 0x2017);
	rx1619_write(chip, 0x96, 0x2017);
	rx1619_write(chip, 0x66, 0x2017);
	rx1619_write(chip, 0x99, 0x2017);
	rx1619_write(chip, 0xff, 0x2018);
	rx1619_write(chip, 0xff, 0x2019);
	rx1619_write(chip, 0x5a, 0x0001);
	rx1619_write(chip, 0xa5, 0x0003);

	rx1619_write(chip, 0x01, 0x0017);
	/************prepare_for_mtp_read************/

	msleep(10);

	addr = 8191;

	/************write_mtp_addr************/
	addr_h = (u8)(addr >> 8);
	addr_l = (u8)(addr & 0xff);
	rx1619_write(chip, addr_h, 0x0010);
	rx1619_write(chip, addr_l, 0x0011);
	/************write_mtp_addr************/

	/************read pause************/
	rx1619_write(chip, 0x02, 0x0018);
	rx1619_write(chip, 0x00, 0x0018);
	/************read pause************/

	/************read data************/
	rx1619_read(chip, &data[3], 0x0013);
	rx1619_read(chip, &data[2], 0x0014);
	rx1619_read(chip, &data[1], 0x0015);
	rx1619_read(chip, &data[0], 0x0016);
	/************read data************/

	/***********end************/
	rx1619_write(chip, 0x00, 0x0017);
	/***********end************/

	/************exit dtm************/
	rx1619_write(chip, 0x00, 0x2018);
	rx1619_write(chip, 0x00, 0x2019);
	rx1619_write(chip, 0x00, 0x0001);
	rx1619_write(chip, 0x00, 0x0003);
	rx1619_write(chip, 0x55, 0x2017);
	/************exit dtm************/

	dev_err(chip->dev, "addr=%d  confirm data = 0x%x, 0x%x, 0x%x, 0x%x\n",
				addr, data[0], data[1], data[2], data[3]);

	if (data[0] == 0x66) {
 		if((data[3] >= (u8)(~fw_data_boot[1015])) && (data[2] >= (u8)(~fw_data_rx[18423])) && (data[1] >= (u8)(~fw_data_tx[13303]))) {
			dev_err(chip->dev, "Update confirm_data success!!!  confirm_data = 0x%x \n", confirm_data);
			dev_err(chip->dev, "confirm_data and fw version Good!!!\n");
			chip->need_update_firmware = false;
		} else {
			dev_err(chip->dev, "fw version is old!!!\n");
			chip->need_update_firmware = true;
		}
	} else {
		dev_err(chip->dev, "confirm_data error!!!\n");
		chip->need_update_firmware = true;
	}

	if(data[0] == confirm_data)
	{
		return true;
	} else {
		return false;
	}
}

static bool rx1619_set_confirm_data(struct rx1619_chg *chip, u8 confirm_data)
{
	u16 addr = 0;
	u8  addr_h, addr_l;
//	u8 data[4] = {0, 0, 0, 0};

	/************prepare_for_mtp_write************/
	rx1619_write(chip, 0x69, 0x2017);
	rx1619_write(chip, 0x96, 0x2017);
	rx1619_write(chip, 0x66, 0x2017);
	rx1619_write(chip, 0x99, 0x2017);
	rx1619_write(chip, 0xff, 0x2018);
	rx1619_write(chip, 0xff, 0x2019);
	rx1619_write(chip, 0x5a, 0x0001);
	rx1619_write(chip, 0xa5, 0x0003);

	rx1619_write(chip, 0x10, 0x1000);
	rx1619_write(chip, 0x3e, 0x1130);
	/************prepare_for_mtp_write************/

	msleep(20);

	/************write_mtp_addr************/

	addr = 8191;//8191

	addr_h = (u8)(addr >> 8);
	addr_l = (u8)(addr & 0xff);
	rx1619_write(chip, addr_h, 0x0010);
	rx1619_write(chip, addr_l, 0x0011);
	/************write_mtp_addr************/

	/************enable write************/
	rx1619_write(chip, 0x01, 0x0017);
	rx1619_write(chip, 0x30, 0x1000);
	rx1619_write(chip, 0x5a, 0x001a);
	/************enable write************/

	/************write data************/
	if(confirm_data == 0x66) {
		usleep_range(2000, 2100);
		rx1619_write(chip, (u8)(~fw_data_boot[1015]), 0x0012);
		usleep_range(2000, 2100);
		rx1619_write(chip, (u8)(~fw_data_rx[18423]), 0x0012);
		usleep_range(2000, 2100);
		rx1619_write(chip, (u8)(~fw_data_tx[13303]), 0x0012);
		usleep_range(2000, 2100);
		rx1619_write(chip, confirm_data, 0x0012); //0x66 download Ok, 0x99 download fail
	} else {
		usleep_range(2000, 2100);
		rx1619_write(chip, 0x00, 0x0012);
		usleep_range(2000, 2100);
		rx1619_write(chip, 0x00, 0x0012);
		usleep_range(2000, 2100);
		rx1619_write(chip, 0x00, 0x0012);
		usleep_range(2000, 2100);
		rx1619_write(chip, confirm_data, 0x0012); //0x66 download Ok, 0x99 download fail
	}
	/************write data************/

	dev_err(chip->dev, "addr=%d  0x%x, 0x%x, 0x%x\n",
				addr, (u8)(~fw_data_boot[1015]), (u8)(~fw_data_rx[18423]), (u8)(~fw_data_tx[13303]));

	/************end************/
	rx1619_write(chip, 0x00, 0x001a);
	rx1619_write(chip, 0x00, 0x0017);
	/************end************/

	/************exit dtm************/
	rx1619_write(chip, 0x00, 0x2018);
	rx1619_write(chip, 0x00, 0x2019);
	rx1619_write(chip, 0x00, 0x0001);
	rx1619_write(chip, 0x00, 0x0003);
	rx1619_write(chip, 0x55, 0x2017);
	/************exit dtm************/

	msleep(100);//-------------------------------------------------------------------------

	if(rx1619_check_confirm_data(chip, confirm_data)) {
		dev_err(chip->dev, "set confirm_data success!!!\n");
		return true;
	} else {
		dev_err(chip->dev, "set confirm_data fail!!!\n");
		return false;
	}
}



static int rx1619_wirte_firmware_data(struct rx1619_chg *chip, u16 addr, u16 length)
{
	const char *fw_data = NULL;
	u8  addr_h, addr_l;
	int i = 0;
	u8 j = 0;
	u32 count = 0;
	int ret;

	/************write_mtp_addr************/
	if (addr == 0) {
		fw_data = fw_data_boot;
	}
	if (addr == 256) {
		fw_data = fw_data_rx;
	}
	if (addr == 4864) {
		fw_data = fw_data_tx;
	}

	dev_err(chip->dev, "[rx1619] [%s] addr=%d length=%d \n", __func__ , addr, length);

	addr_h = (u8)(addr >> 8);
	addr_l = (u8)(addr & 0xff);
	ret = rx1619_write(chip, addr_h, 0x0010);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, addr_l, 0x0011);
	if (ret < 0)
		return ret;
	/************write_mtp_addr************/

	ret = rx1619_enter_write_mode(chip);
	if (ret < 0)
		return ret;

	/************write data************/
	for (i = 0; i < length; i += 4) {
		//usleep_range(1200, 1400);
		ret = rx1619_write(chip, fw_data[i+3], 0x0012);
		if (ret < 0)
			return ret;

		for(j=0;j<4;j++)
		{
			if(gpio_get_value(chip->power_good_gpio)==1)
			{
				usleep_range(300, 350);
				if(gpio_get_value(chip->power_good_gpio)==0)
				{
					//dev_err(chip->dev, "[rx1619] [%s] 1 -> 0 \n", __func__ );
				 	break;
				}
			} else if (gpio_get_value(chip->power_good_gpio)==0)
			{
				//dev_err(chip->dev, "[rx1619] [%s] 0 ---------------------> 0 \n", __func__ );
				usleep_range(100, 150);
				count++;
				break;
			}
		}
		//usleep_range(1200, 1400);
		ret = rx1619_write(chip, fw_data[i+2], 0x0012);
		if (ret < 0)
			return ret;

		for(j=0;j<4;j++)
		{
			if(gpio_get_value(chip->power_good_gpio)==1)
			{
				usleep_range(300, 350);
				if(gpio_get_value(chip->power_good_gpio)==0)
				{
					//dev_err(chip->dev, "[rx1619] [%s] 1 -> 0 \n", __func__ );
				 	break;
				}
			} else if (gpio_get_value(chip->power_good_gpio)==0)
			{
				//dev_err(chip->dev, "[rx1619] [%s] 0 ---------------------> 0 \n", __func__ );
				usleep_range(100, 150);
				count++;
				break;
			}
		}
		//usleep_range(1200, 1400);
		ret = rx1619_write(chip, fw_data[i+1], 0x0012);
		if (ret < 0)
			return ret;

		for(j=0;j<4;j++)
		{
			if(gpio_get_value(chip->power_good_gpio)==1)
			{
				usleep_range(300, 350);
				if(gpio_get_value(chip->power_good_gpio)==0)
				{
					//dev_err(chip->dev, "[rx1619] [%s] 1 -> 0 \n", __func__ );
				 	break;
				}
			} else if (gpio_get_value(chip->power_good_gpio)==0)
			{
				//dev_err(chip->dev, "[rx1619] [%s] 0 ---------------------> 0 \n", __func__ );
				usleep_range(100, 150);
				count++;
				break;
			}
		}
		//usleep_range(1200, 1400);
		ret = rx1619_write(chip, fw_data[i+0], 0x0012);
		if (ret < 0)
			return ret;

		for(j=0;j<4;j++)
		{
			if(gpio_get_value(chip->power_good_gpio)==1)
			{
				usleep_range(300, 350);
				if(gpio_get_value(chip->power_good_gpio)==0)
				{
					//dev_err(chip->dev, "[rx1619] [%s] 1 -> 0 \n", __func__ );
				 	break;
				}
			} else if (gpio_get_value(chip->power_good_gpio)==0)
			{
				//dev_err(chip->dev, "[rx1619] [%s] 0 ---------------------> 0 \n", __func__ );
				usleep_range(100, 150);
				count++;
				break;
			}
		}
	}
	/************write data************/

	ret = rx1619_exit_write_mode(chip);
	if (ret < 0)
		return ret;

	dev_err(chip->dev, "[rx1619] [%s] count=%d \n", __func__ , count);

	return 1;
}

static int rx1619_config_gpio_1V8(struct rx1619_chg *chip)
{
	int ret;

	dev_err(chip->dev, "[rx1619] [%s] enter \n", __func__);

	ret = rx1619_write(chip, 0x10, 0x1000);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x3e, 0x1130);
	if (ret < 0)
		return ret;

	return 1;
}


static int rx1619_enter_dtm_mode(struct rx1619_chg *chip)
{
	int ret;

	dev_err(chip->dev, "[rx1619] [%s] enter \n", __func__);

	ret = rx1619_write(chip, 0x69, 0x2017);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x96, 0x2017);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x66, 0x2017);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x99, 0x2017);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0xff, 0x2018);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0xff, 0x2019);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x5a, 0x0001);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0xa5, 0x0003);
	if (ret < 0)
		return ret;

	return 1;
}


static int rx1619_exit_dtm_mode(struct rx1619_chg *chip)
{
	int ret;

	dev_err(chip->dev, "[rx1619] [%s] enter \n", __func__);

	ret = rx1619_write(chip, 0x00, 0x2018);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x00, 0x2019);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x00, 0x0001);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x00, 0x0003);
	if (ret < 0)
		return ret;

	ret = rx1619_write(chip, 0x55, 0x2017);
	if (ret < 0)
		return ret;

	return 1;
}

static bool rx1619_req_checksum_and_fw_version(struct rx1619_chg *chip, u8 *boot_check_sum, u8 *rx_check_sum, u8 *tx_check_sum,
							u8 *boot_ver, u8 *rx_ver, u8 *tx_ver)
{
	u8 read_buffer1[4];
	u8 read_buffer2[4];

	rx1619_write(g_chip, 0x21, 0x000d);
	msleep(20);

	rx1619_read_buffer(chip, read_buffer1, 0x0008, 3);
	dev_info(g_chip->dev, "check sum value: 0x0008,9,a = 0x%x,0x%x,0x%x \n", read_buffer1[0], read_buffer1[1], read_buffer1[2]);
	rx1619_read_buffer(chip, read_buffer2, 0x0020, 5);
	dev_info(g_chip->dev, "0x0020,21,22,23,24 = 0x%x,0x%x,0x%x,0x%x,0x%x \n",
				read_buffer2[0], read_buffer2[1], read_buffer2[2], read_buffer2[3], read_buffer2[4]);


	*boot_check_sum = read_buffer1[0];
	*rx_check_sum = read_buffer1[1];
	*tx_check_sum = read_buffer1[2];
	*boot_ver = read_buffer2[2];
	*rx_ver = read_buffer2[1];
	*tx_ver = read_buffer2[0];

	g_fw_boot_id = *boot_ver;
	g_fw_rx_id = *rx_ver;
	g_fw_tx_id = *tx_ver;
	g_hw_id_h = read_buffer2[3];
	g_hw_id_l = read_buffer2[4];

	return true;
}


static bool g_boot_no_need_update = false;
static bool g_rx_no_need_update = false;
static bool g_tx_no_need_update = false;
static bool rx1619_check_firmware_version(struct rx1619_chg *chip)
{
	u8 boot_checksum, rx_checksum, tx_checksum, boot_version, rx_version, tx_version;

	rx1619_req_checksum_and_fw_version(chip, &boot_checksum, &rx_checksum, &tx_checksum, &boot_version, &rx_version, &tx_version);
	dev_info(g_chip->dev, "MTP check_sum: 0x%x,0x%x,0x%x  Version:0x%x,0x%x,0x%x \n",
			      boot_checksum, rx_checksum, tx_checksum, boot_version, rx_version, tx_version);

	dev_info(g_chip->dev, "boot ver: (0xff&(~fw_data_boot[1020-5]))=0x%x \n", (0xff&(~fw_data_boot[1020-5])));
	dev_info(g_chip->dev, "rx ver: (0xff&(~fw_data_rx[18428-5]))=0x%x \n", (0xff&(~fw_data_rx[18428-5])));
	dev_info(g_chip->dev, "tx ver: (0xff&(~fw_data_tx[13308-5]))=0x%x \n", (0xff&(~fw_data_tx[13308-5])));

	if((boot_version >= (0xff&(~fw_data_boot[1020-5]))) && (boot_checksum == 0x66)) {
		g_boot_no_need_update = true;
		dev_err(chip->dev, "[rx1619] [%s] g_boot_no_need_update = true \n", __func__);
	}

	if((rx_version >= (0xff&(~fw_data_rx[18428-5]))) && (rx_checksum == 0x66)) {
		g_rx_no_need_update = true;
		dev_err(chip->dev, "[rx1619] [%s] g_rx_no_need_update = true \n", __func__);
	}

	if((tx_version >= (0xff&(~fw_data_tx[13308-5]))) && (tx_checksum == 0x66)) {
		g_tx_no_need_update = true;
		dev_err(chip->dev, "[rx1619] [%s] g_tx_no_need_update = true \n", __func__);
	}

	dev_info(g_chip->dev, "g_boot_no_need_update=%d, g_rx_no_need_update=%d, g_tx_no_need_update=%d \n",
				g_boot_no_need_update, g_rx_no_need_update, g_tx_no_need_update);

	if ((g_boot_no_need_update) && (g_rx_no_need_update) && (g_tx_no_need_update)) {
		return true;
	} else {
		return false;
	}
}


static u32 rx1619_read_firmware_data_32k(struct rx1619_chg *chip)
{
	u16 addr = 0;
	u8  addr_h, addr_l;
	int i = 0;
//	int j = 0;
	u8 read_buf[4] = {0,0,0,0};
//	const char *fw_data = NULL;
//	u32 success_count = 0;
	int ret = 0;

	dev_info(chip->dev, "[rx1619] [%s] enter \n", __func__);

		addr = 0;
		g_fw_data_lenth = 32768;

	/************prepare_for_mtp_read************/
	ret = rx1619_enter_dtm_mode(chip);
	if (ret < 0)
		return ret;

	ret = rx1619_enter_read_mode(chip);
	if (ret < 0)
		return ret;
	/************prepare_for_mtp_read************/

	msleep(10);

	for (i = 0; i < g_fw_data_lenth; i += 4) {
		/************write_mtp_addr************/
		addr_h = (u8)(addr >> 8);
		addr_l = (u8)(addr & 0xff);
		rx1619_write(chip, addr_h, 0x0010);
		rx1619_write(chip, addr_l, 0x0011);
		/************write_mtp_addr************/

		addr++;

		/************read pause************/
		ret = rx1619_read_pause(chip);
		if (ret < 0)
			return ret;
		/************read pause************/

		/************read data************/
		rx1619_read(chip, &read_buf[3], 0x0013);
		rx1619_read(chip, &read_buf[2], 0x0014);
		rx1619_read(chip, &read_buf[1], 0x0015);
		rx1619_read(chip, &read_buf[0], 0x0016);
		/************read data************/

		msleep(10);

		dev_err(chip->dev, "0x%x 0x%x 0x%x 0x%x \n", read_buf[0],read_buf[1],read_buf[2],read_buf[3]);
	}

	/***********end************/
	ret = rx1619_exit_read_mode(chip);
	if (ret < 0)
		return ret;
	/***********end************/

	/************exit dtm************/
	ret = rx1619_exit_dtm_mode(chip);
	if (ret < 0)
		return ret;
	/************exit dtm************/

	return 1;
}



static u32 rx1619_check_firmware_area(struct rx1619_chg *chip, u8 area)
{
	u16 addr = 0;
	u8  addr_h, addr_l;
	int i = 0;
	int j = 0;
	u8 read_buf[4] = {0,0,0,0};
	const char *fw_data = NULL;
	u32 success_count = 0;
	int ret = 0;

	dev_info(chip->dev, "[rx1619] [%s] enter \n", __func__);

	if (area == BOOT_AREA) {
		addr = 0;
		g_fw_data_lenth = sizeof(fw_data_boot);
		fw_data = fw_data_boot;
	} else if (area == RX_AREA) {
		/* 1024...19452 */
		addr = 256;
		g_fw_data_lenth = sizeof(fw_data_rx);
		fw_data = fw_data_rx;
	} else if (area == TX_AREA) {
		/* 19456 */
		addr = 4864;
		g_fw_data_lenth = sizeof(fw_data_tx);
		fw_data = fw_data_tx;
	}

	/************prepare_for_mtp_read************/
	ret = rx1619_enter_dtm_mode(chip);
	if (ret < 0)
		return ret;

	ret = rx1619_enter_read_mode(chip);
	if (ret < 0)
		return ret;
	/************prepare_for_mtp_read************/

	msleep(10);

	for (i = 0; i < g_fw_data_lenth; i += 4) {
		/************write_mtp_addr************/
		addr_h = (u8)(addr >> 8);
		addr_l = (u8)(addr & 0xff);
		rx1619_write(chip, addr_h, 0x0010);
		rx1619_write(chip, addr_l, 0x0011);
		/************write_mtp_addr************/

		addr++;

		/************read pause************/
		ret = rx1619_read_pause(chip);
		if (ret < 0)
			return ret;
		/************read pause************/

		/************read data************/
		rx1619_read(chip, &read_buf[3], 0x0013);
		rx1619_read(chip, &read_buf[2], 0x0014);
		rx1619_read(chip, &read_buf[1], 0x0015);
		rx1619_read(chip, &read_buf[0], 0x0016);
		/************read data************/

		if ((read_buf[0] == fw_data[i+0]) &&
			(read_buf[1] == fw_data[i+1]) &&
			(read_buf[2] == fw_data[i+2]) &&
			(read_buf[3] == fw_data[i+3])) {
			success_count++;
		} else {
			j++;
			/* if error addr >= 50, new IC */
			if (j >= 50)
				goto check_fw_end;
		}
	}

check_fw_end:
	/***********end************/
	ret = rx1619_exit_read_mode(chip);
	if (ret < 0)
		return ret;
	/***********end************/

	/************exit dtm************/
	ret = rx1619_exit_dtm_mode(chip);
	if (ret < 0)
		return ret;
	/************exit dtm************/

	dev_err(chip->dev, "error_conut= %d, success_count=%d\n", j, success_count);

	if (g_fw_data_lenth == (success_count*4)) {
		return true;
	} else {
		return false;
	}
}


static u32 rx1619_check_firmware(struct rx1619_chg *chip)
{
#if 0 //方法1
	u8 boot_checksum, rx_checksum, tx_checksum, boot_version, rx_version, tx_version;

	rx1619_req_checksum_and_fw_version(chip, &boot_checksum, &rx_checksum, &tx_checksum, &boot_version, &rx_version, &tx_version);
	dev_info(g_chip->dev, "check_sum: 0x%x,0x%x,0x%x  Version:0x%x,0x%x,0x%x \n",
			      boot_checksum, rx_checksum, tx_checksum, boot_version, rx_version, tx_version);

	if ((tx_checksum == 0x66) && (rx_checksum == 0x66) && (boot_checksum == 0x66)) {
		return true;
	} else {
		return false;
	}
#endif

#if 1 //fangfa2
	bool status = false;

	status = rx1619_check_firmware_area(chip, BOOT_AREA);
	if (!status) {
		dev_err(chip->dev, "nu1619_rx_check_firmware BOOT_AREA fail!!! \n");
		return false;
	}

	status = rx1619_check_firmware_area(chip, RX_AREA);
	if (!status) {
		dev_err(chip->dev, "nu1619_rx_check_firmware RX_AREA fail!!! \n");
		return false;
	}

	status = rx1619_check_firmware_area(chip, TX_AREA);
	if (!status) {
		dev_err(chip->dev, "nu1619_rx_check_firmware TX_AREA fail!!! \n");
		return false;
	}

	return true;

#endif
}


static bool rx1619_download_firmware_data(struct rx1619_chg *chip, u8 area)
{
	int ret;

	dev_err(chip->dev, "[rx1619] [%s] enter \n", __func__);

	ret = rx1619_enter_dtm_mode(chip);
	if (ret < 0)
		return false;

	ret = rx1619_config_gpio_1V8(chip);
	if (ret < 0)
		return false;

	msleep(10);

	if (area == BOOT_AREA) {
		ret = rx1619_wirte_firmware_data(chip, 0, sizeof(fw_data_boot));
		if (ret < 0)
			return false;
	}

	if (area == RX_AREA) {
		ret = rx1619_wirte_firmware_data(chip, 256, sizeof(fw_data_rx));
		if (ret < 0)
			return false;
	}

	if (area == TX_AREA) {
		ret = rx1619_wirte_firmware_data(chip, 4864, sizeof(fw_data_tx));
		if (ret < 0)
			return false;
	}

	ret = rx1619_exit_dtm_mode(chip);
	if (ret < 0)
		return false;

	dev_err(chip->dev, "[rx1619] [%s] exit \n", __func__ );

	return true;
}


bool rx1619_check_i2c_is_ok(struct rx1619_chg *chip)
{
	u8 read_data = 0;

	rx1619_write(chip, 0x88, 0x0000);
	msleep(10);
	rx1619_read(chip, &read_data, 0x0000);

	if (read_data == 0x88) {
		return true;
	} else {
		return false;
	}
}


bool rx1619_download_firmware_area(struct rx1619_chg *chip, u8 area)
{
	bool status = false;

	if (area == BOOT_AREA) {
		g_fw_data_lenth = sizeof(fw_data_boot);
	} else if (area == RX_AREA) {
		g_fw_data_lenth = sizeof(fw_data_rx);
	} else if (area == TX_AREA) {
		g_fw_data_lenth = sizeof(fw_data_tx);
	}

	status = rx1619_download_firmware_data(chip, area);
	if (!status) {
		return false;
	}

	return true;
}

bool rx1619_download_firmware(struct rx1619_chg *chip)
{
	bool status = false;

	if (!g_boot_no_need_update) {
		status = rx1619_download_firmware_area(chip, BOOT_AREA);
		if (!status) {
			dev_err(chip->dev, "BOOT_AREA download fail!!! \n");
			return false;
		}
	}

	msleep(20);

	if (!g_rx_no_need_update) {
		status = rx1619_download_firmware_area(chip, RX_AREA);
		if (!status) {
			dev_err(chip->dev, "RX_AREA download fail!!! \n");
			return false;
		}
	}

	msleep(20);

	if (!g_tx_no_need_update) {
		status = rx1619_download_firmware_area(chip, TX_AREA);
		if (!status) {
			dev_err(chip->dev, "TX_AREA download fail!!! \n");
			return false;
		}
	}

	return true;
}


bool rx1619_onekey_download_firmware(struct rx1619_chg *chip)
{
	bool status = false;
	dev_err(chip->dev, "[rx1619] [%s] enter \n", __func__);

	if (!rx1619_check_i2c_is_ok(chip)) {
		dev_err(chip->dev, " i2c error! \n");
		return false;
	}

	rx1619_check_confirm_data(chip, 0x00);

	if(!chip->need_update_firmware) {
		dev_err(chip->dev, "firmware is the newest, do not need to update!!! \n");
//		return false;
	}

	status = rx1619_set_confirm_data(chip, 0x00);
	if (!status) {
		dev_err(chip->dev, "Clean confirm data fail!!! \n");
		return false;
	}
	/*status = rx1619_check_firmware_version(chip);
	if (status) {
		dev_err(chip->dev, "NO need download fw!!! \n");
		//return true;
	}*/

	status = rx1619_download_firmware(chip);
	if (!status) {
		dev_err(chip->dev, "rx1619_download_firmware fail!!! \n");
		return false;
	}

	dev_err(chip->dev, "*****************download finished!************************ \n");
	msleep(20);

	status = rx1619_check_firmware(chip);
	if (!status) {
		dev_err(chip->dev, "rx1619_check_firmware fail!!! \n");
		return false;
	}

	status = rx1619_set_confirm_data(chip, 0x66);
	if (!status) {
		dev_err(chip->dev, "Set confirm data fail!!! \n");
		return false;
	}

	dev_err(chip->dev, "[rx1619] [%s] --------\n", __func__);

	return true;
}

void rx1619_dump_reg(void)
{
	u8 data[32] = {0};
//	int i;

	rx1619_write(g_chip, 0x66, 0x0000);
	msleep(10);

	//for(i=0;i<10000;i++)
	{
		msleep(10);
		rx1619_read(g_chip, &data[0], 0x0000);
		dev_info(g_chip->dev, "reave--[rx1619] [%s] REG:0x0000=0x%x\n",
						__func__, data[0]);
	}

	rx1619_read(g_chip, &data[0], 0x0000);
	rx1619_read(g_chip, &data[1], 0x0001);
	rx1619_read(g_chip, &data[2], 0x0002);
	rx1619_read(g_chip, &data[3], 0x0003);
	rx1619_read(g_chip, &data[4], 0x0004);
	rx1619_read(g_chip, &data[5], 0x0005);
	rx1619_read(g_chip, &data[6], 0x0008);
	rx1619_read(g_chip, &data[7], 0x0009);
	rx1619_read(g_chip, &data[8], 0x000A);
	rx1619_read(g_chip, &data[9], 0x000B);
	rx1619_read(g_chip, &data[10], 0x000C);
	rx1619_read(g_chip, &data[11], 0x000D);
	rx1619_read(g_chip, &data[12], 0x0020);
	rx1619_read(g_chip, &data[13], 0x0021);
	rx1619_read(g_chip, &data[14], 0x0022);
	rx1619_read(g_chip, &data[15], 0x0023);
	rx1619_read(g_chip, &data[16], 0x0024);

	dev_info(g_chip->dev, "reave--[rx1619] [%s] REG:0x0000=0x%x\n",
					__func__, data[0]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x0001=0x%x\n",
					__func__, data[1]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x0002=0x%x\n",
					__func__, data[2]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x0003=0x%x\n",
					__func__, data[3]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x0004=0x%x\n",
					__func__, data[4]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x0005=0x%x\n",
					__func__, data[5]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x0008=0x%x\n",
					__func__, data[6]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x0009=0x%x\n",
					__func__, data[7]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x000A=0x%x\n",
					__func__, data[8]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x000B=0x%x\n",
					__func__, data[9]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x000C=0x%x\n",
					__func__, data[10]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x000D=0x%x\n",
					__func__, data[11]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x0020=0x%x\n",
					__func__, data[12]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x0021=0x%x\n",
					__func__, data[13]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x0022=0x%x\n",
					__func__, data[14]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x0023=0x%x\n",
					__func__, data[15]);
	dev_info(g_chip->dev, "[rx1619] [%s] REG:0x0024=0x%x\n",
					__func__, data[16]);
}


void rx1619_set_pmi_icl(struct rx1619_chg *chip, int mA)
{
	union power_supply_propval val = {0, };

	val.intval = mA;

	if (!chip->dc_psy)
		chip->dc_psy = power_supply_get_by_name("dc");

	if (chip->dc_psy)
		power_supply_set_property(chip->dc_psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val);

	dev_info(chip->dev, "[rx1619] [%s] [rx1619] set icl: %d\n",
						 __func__, val.intval);
}

static void rx_set_charging_param(struct rx1619_chg *chip)
{
#if 1
	union power_supply_propval val = {0, };
	int soc = 0, health = 0, batt_sts = 0;
	int vol_now = 0, cur_now = 0;
	int ret = 0;

	//get_usb_type_current(chip, g_USB_TYPE);

	if (!chip->batt_psy) {
		ret = rx_get_property_names(chip);
		if (ret < 0)
			return;
	}

	power_supply_get_property(chip->batt_psy,
		POWER_SUPPLY_PROP_STATUS, &val);
	batt_sts = val.intval;

	power_supply_get_property(chip->batt_psy,
		POWER_SUPPLY_PROP_CAPACITY, &val);
	soc = val.intval;

	power_supply_get_property(chip->batt_psy,
		POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	vol_now = val.intval;

	power_supply_get_property(chip->batt_psy,
		POWER_SUPPLY_PROP_CURRENT_NOW, &val);
	cur_now = val.intval;

	power_supply_get_property(chip->batt_psy,
		POWER_SUPPLY_PROP_HEALTH, &val);
	health = val.intval;


	dev_info(chip->dev, "soc:%d,vol_now:%d,cur_now:%d,health:%d, bat_status:%d \n",
			soc, vol_now, cur_now, health, batt_sts);
#endif
#if 1
	/*epp 10W*/
	if ((g_USB_TYPE >= 6 && g_USB_TYPE <= 7) && (chip->epp)) {
		rx1619_set_pmi_icl(chip, 1000000);//1A
	}
	/*epp plus*/
	if (g_USB_TYPE >= 9) {
		rx1619_set_pmi_icl(chip, 2000000);//2A
	}
#endif
}


static void rx_charging_info(struct rx1619_chg *chip)
{
	int vout, iout, vrect;
	if (!chip)
		return;

	vout = rx1619_get_rx_vout(chip);
	iout = rx1619_get_rx_iout(chip);
	vrect = rx1619_get_rx_vrect(chip);

	dev_info(chip->dev, "%s:Vout:%dmV, Iout:%dmA, Vrect:%dmV\n",
					 __func__, vout, iout, vrect);
}

#define CHARGING_PERIOD_S	10
static void rx_monitor_work(struct work_struct *work)
{
	struct rx1619_chg *chip =
		 container_of(work, struct rx1619_chg,
					chg_monitor_work.work);
	rx_charging_info(chip);

	rx_set_charging_param(chip);

	schedule_delayed_work(&chip->chg_monitor_work,
			msecs_to_jiffies(3000));

}

static void rx1619_tx_recheck_work(struct work_struct *work)
{
	struct rx1619_chg *chip = container_of(work, struct rx1619_chg, tx_recheck_work.work);
	if (!chip->present && gpio_is_valid(chip->tx_on_gpio)) {
		chip->txon = true;
		gpio_set_value(chip->tx_on_gpio, 1);
		msleep(100);
		rx1619_start_tx_function(chip);
		pr_err("%s---recheck to tx mode\n", __func__);
	} else
		pr_err("%s---recheck stay in rx mode\n", __func__);
}

#define REG_RX_SENT_CMD      0x0000
#define REG_RX_SENT_DATA1    0x0001
#define REG_RX_SENT_DATA2    0x0002
#define REG_RX_SENT_DATA3    0x0003
#define REG_RX_SENT_DATA4    0x0004
#define REG_RX_SENT_DATA5    0x0005
#define REG_RX_SENT_DATA6    0x0006
#define REG_RX_REV_CMD       0x0020
#define REG_RX_REV_DATA1     0x0021
#define REG_RX_REV_DATA2     0x0022
#define REG_RX_REV_DATA3     0x0023
#define REG_RX_REV_DATA4     0x0024

#define AP_REV_DATA_OK       0xaa
#define AP_SENT_DATA_OK      0x55
#define PRIVATE_VBUCK_SET_CMD 0x80
#define PRIVATE_ID_CMD       0x86
#define PRIVATE_USB_TYPE_CMD 0x87
#define PRIVATE_FAST_CHG_CMD 0x88
#define PRIVATE_PRODUCT_TEST_CMD 0x8D
#define PRIVATE_TX_HW_ID_CMD 0x8b

#define REG_AP_RX_COMM       0x000C
u8 g_Clear_Int = 0;
static void rx1619_wireless_int_work(struct work_struct *work)
{
	u8 rx_rev_data[4] = {0, 0, 0, 0};
	u8 rx_req = 0;
	u8 usb_type;
	u8 g_tx_id_h = 0;
	u8 g_tx_id_l = 0;
	u8 g_shaone_data_h = 0;
	u8 g_shaone_data_l = 0;
	u8 g_fc_status = 0;
	u8 i;
	int iout=0;

	struct rx1619_chg *chip = container_of(work, struct rx1619_chg, wireless_int_work.work);

	if (chip->txon) {
		iout = rx1619_get_rx_iout(chip);
		if(iout <= 0 && gpio_is_valid(chip->tx_on_gpio)) {
			gpio_set_value(chip->tx_on_gpio, 0);
			chip->txon = false;
			pr_err("%s---Set tx to rx\n", __func__);
			schedule_delayed_work(&chip->tx_recheck_work, msecs_to_jiffies(1000));
			return;
		}
	}

	mutex_lock(&chip->wireless_chg_int_lock);

#if 1
	for (i = 0; i < 3; i++) {
		rx1619_read(chip, &rx_req, REG_RX_REV_CMD); //0x0020
		if (rx_req <= 0) {
			dev_info(chip->dev, "rx cmd error:%d\n", rx_req);
			msleep(10);
		//	return;
		} else
			break;
	}
	dev_info(chip->dev, "rx_req = 0x%x\n", rx_req);

	//read data
	rx1619_read(chip, &rx_rev_data[0], REG_RX_REV_DATA1);//0x0021
	rx1619_read(chip, &rx_rev_data[1], REG_RX_REV_DATA2);//0x0022
	rx1619_read(chip, &rx_rev_data[2], REG_RX_REV_DATA3);//0x0023
	rx1619_read(chip, &rx_rev_data[3], REG_RX_REV_DATA4);//0x0024

	dev_info(chip->dev, "[%s] rx_req,rx_rev_data=0x%x,0x%x,0x%x,0x%x,0x%x\n",
				__func__, rx_req, rx_rev_data[0], rx_rev_data[1],
				rx_rev_data[2], rx_rev_data[3]);

	switch (rx_req) {
	case 0x80: //get fw ver
		rx1619_write(chip, AP_REV_DATA_OK, REG_AP_RX_COMM);    //receive ok
		msleep(10);

		if ((rx_rev_data[0] == 0) || (rx_rev_data[1] == 0) || (rx_rev_data[2] == 0)) {//boot,rx or tx version is invalid
			rx1619_write(g_chip, 0x84, 0x0000);//ept
			rx1619_write(g_chip, 0x55, 0x000C);
			dev_info(chip->dev, "---0x84 EPT req---\n");
		}
		break;
	case 0x10: //get epp tx id
		rx1619_write(chip, AP_REV_DATA_OK, REG_AP_RX_COMM);    //receive ok
		msleep(10);
		dev_info(chip->dev, "epp tx id int \n");
		//rx1619_write(chip, 0x8f, REG_RX_SENT_CMD);    //0x8f for chuanyin
		//rx1619_write(chip, AP_SENT_DATA_OK, REG_AP_RX_COMM);
		//rx1619_write(chip, 0xbb, REG_AP_RX_COMM);//0x000c 0xaa
		//dev_info(chip->dev, "send 0x8f ... for BPP to EPP+ \n");
		break;

	case 0x01: //LDO on Int
		rx1619_write(chip, AP_REV_DATA_OK, REG_AP_RX_COMM);    //receive ok
		msleep(10);
		//rx1619_set_fod_param(chip, 0x1);
		IS_EPP = chip->epp = (rx_rev_data[0] >> 7) & 0xff;
		dev_info(chip->dev, "[%s] LDO on Int \n", __func__);
		dev_err(chip->dev, "[%s] wireless charge tx is %s \n", __func__, chip->epp ? "epp" : "bpp");
		if (chip->epp) {
			if ((rx_rev_data[0] & 0x7f) >= 0xf)
				IS_EPP_15W = 1;
			else
				IS_EPP_15W = 0;
			dev_err(chip->dev, "[%s] epp max power is %dw \n", __func__, rx_rev_data[0] & 0x7f);
		} else
			IS_EPP_15W = 0;
		break;

	case 0x02://null
		rx1619_write(chip, AP_REV_DATA_OK, REG_AP_RX_COMM);    //receive ok
		/*if (chip->fod_mode == 0x1) {
			rx1619_set_fod_param(chip, 0x2);
		} else if (chip->fod_mode == 0x2) {
			rx1619_set_fod_param(chip, 0x3);
		} else if (chip->fod_mode == 0x3) {
			rx1619_set_fod_param(chip, 0x4);
		}*/
		dev_info(chip->dev, "[rx1619] [%s] fod param setting \n", __func__);
		break;

	case 0x03://cali ok
		rx1619_write(chip, AP_REV_DATA_OK, REG_AP_RX_COMM);
		msleep(10);
		dev_info(chip->dev, "[rx1619] [%s] Calibration OK! \n", __func__);
		break;

	case 0x04: //id ok
		rx1619_write(chip, AP_REV_DATA_OK, REG_AP_RX_COMM);    //receive ok
		msleep(10);

		rx1619_read(chip, &g_tx_id_h, REG_RX_REV_DATA1);//0x0021
		rx1619_read(chip, &g_tx_id_l, REG_RX_REV_DATA2);//0x0022

		rx1619_write(chip, PRIVATE_ID_CMD, REG_RX_SENT_CMD);    //0x86 authen req
		rx1619_write(chip, AP_SENT_DATA_OK, REG_AP_RX_COMM);
		dev_err(chip->dev, "[rx1619] [%s] ID OK! \n", __func__);
		break;

	case 0x05: //sha one ok
		rx1619_write(chip, AP_REV_DATA_OK, REG_AP_RX_COMM);    //receive ok
		msleep(10);

		rx1619_read(chip, &g_shaone_data_h, REG_RX_REV_DATA1);//0x0021
		rx1619_read(chip, &g_shaone_data_l, REG_RX_REV_DATA2);//0x0022

		rx1619_write(chip, PRIVATE_USB_TYPE_CMD, REG_RX_SENT_CMD);//0x87 usb type req
		rx1619_write(chip, AP_SENT_DATA_OK, REG_AP_RX_COMM);
		dev_info(chip->dev, "[rx1619] [%s] SHA ONE OK! \n", __func__);
		break;

	case 0x06: //USB type 0x6,0x14,0x0,0x19,0x5
		rx1619_write(chip, AP_REV_DATA_OK, REG_AP_RX_COMM);    //receive ok
		msleep(10);

		rx1619_read(chip, &usb_type, REG_RX_REV_DATA1);

		if(chip->epp == 1) {
			//rx1619_set_vout(g_chip, 12000);

			//msleep(3000);

			/*rx1619_write(g_chip, 0x38, REG_RX_SENT_DATA1);  //sent header
			rx1619_write(g_chip, 0x0a, REG_RX_SENT_DATA2);  //sent cmd
			rx1619_write(g_chip, 0x98, REG_RX_SENT_DATA3);
			rx1619_write(g_chip, 0x3a, REG_RX_SENT_DATA4);*/

			//rx1619_write(chip, PRIVATE_FAST_CHG_CMD, REG_RX_SENT_CMD);    //0x88 fast charge req
			//rx1619_write(chip, AP_SENT_DATA_OK, REG_AP_RX_COMM);
			//dev_err(chip->dev, "[rx1619] [%s] 0x88 fast charge req---------- \n", __func__);
		}

		dev_info(chip->dev, "[rx1619] [%s] usb_type=0x%x\n",
							__func__, usb_type);
		break;

	case 0x07: //FC status 0x7,0x1,0x0,0x19,0x5
		rx1619_write(chip, AP_REV_DATA_OK, REG_AP_RX_COMM);
		msleep(10);

		rx1619_read(chip, &g_fc_status, REG_RX_REV_DATA1);
		dev_info(chip->dev, "[%s] FC status = %d\n",
						__func__, g_fc_status);
		break;

	default:
		rx1619_write(chip, AP_REV_DATA_OK, REG_AP_RX_COMM);    //receive ok
		dev_info(chip->dev, "[rx1619] [%s] other private cmd---------- \n", __func__);
		break;
	}
#endif

	mutex_unlock(&chip->wireless_chg_int_lock);

	return;
}

static void rx1619_enable_charging(struct rx1619_chg *chip, bool enable)
{
	int ret;

	if (gpio_is_valid(chip->enable_gpio)) {
		ret = gpio_get_value(chip->enable_gpio);
		if (ret == enable)
			gpio_set_value(chip->enable_gpio, !enable);
	}
}

static void rx1619_wireless_det_work(struct work_struct *work)
{
	struct rx1619_chg *chip = container_of(work, struct rx1619_chg, wireless_det_work.work);
	int ret = 0;

	if (gpio_is_valid(chip->power_good_gpio)) {
		ret = gpio_get_value(chip->power_good_gpio);
		if (ret && !chip->is_suspend && !chip->txon) {
			dev_info(chip->dev, "power_good high, wireless attached\n");
			chip->present = true;
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
			WIP_PRESENT = true;
			if (OTG_STAT) {
				input_report_key(chip->input_wireless, KEY_WIRELESS, 1);
				input_report_key(chip->input_wireless, KEY_WIRELESS, 0);
				input_sync(chip->input_wireless);
				pr_err("otg is on, please remove otg to use wireless charger\n");
			}
#endif
		} else {
			dev_info(chip->dev, "power_good low, wireless detached\n");
			chip->present = false;
			IS_EPP = 0;
			IS_EPP_15W = 0;
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
			WIP_PRESENT = false;
#endif
		}
		power_supply_changed(chip->wip_psy);
	}
}

static irqreturn_t rx1619_chg_stat_handler(int irq, void *dev_id)
{
	struct rx1619_chg *chip = dev_id;

	if (chip->txon) {
		schedule_delayed_work(&chip->wireless_int_work, msecs_to_jiffies(1000));
		return IRQ_HANDLED;
	}
	schedule_delayed_work(&chip->wireless_int_work, 0);

	return IRQ_HANDLED;
}

static irqreturn_t rx1619_power_good_handler(int irq, void *dev_id)
{
	struct rx1619_chg *chip = dev_id;

	if (chip->fw_update)
		return IRQ_HANDLED;

	schedule_delayed_work(&chip->wireless_det_work, 0);

	return IRQ_HANDLED;
}


static int rx1619_parse_dt(struct rx1619_chg *chip)
{
	struct device_node *node = chip->dev->of_node;

	if (!node) {
		dev_err(chip->dev, "[rx1619] [%s] No DT data Failing Probe\n", __func__);
		return -EINVAL;
	}

	chip->tx_on_gpio = of_get_named_gpio(node, "rx,tx_on", 0);
	if (!gpio_is_valid(chip->tx_on_gpio)) {
		dev_err(chip->dev, "[rx1619] [%s] fail_tx_on gpio %d\n",
						 __func__, chip->tx_on_gpio);
		return -EINVAL;
	}
/*	chip->flagn_gpio = of_get_named_gpio(node, "rx,flagn", 0);
	if (!gpio_is_valid(chip->flagn_gpio)) {
		dev_err(chip->dev, "[rx1619] [%s] fail_flagn_gpio %d\n",
						 __func__, chip->flagn_gpio);
		return -EINVAL;
	}*/

	//set rx,enable to 1 to disable rx default
	chip->enable_gpio = of_get_named_gpio(node, "rx,enable", 0);
	if (!gpio_is_valid(chip->enable_gpio)) {
		dev_err(chip->dev, "[rx1619] [%s] fail_enable_gpio %d\n",
						 __func__, chip->enable_gpio);
		return -EINVAL;
	}

	chip->irq_gpio = of_get_named_gpio(node, "rx,irq_gpio", 0);
	if (!gpio_is_valid(chip->irq_gpio)) {
		dev_err(chip->dev, "[rx1619] [%s] fail_irq_gpio %d\n",
						 __func__, chip->irq_gpio);
		return -EINVAL;
	}

	chip->power_good_gpio = of_get_named_gpio(node, "rx,power_good", 0);
	if (!gpio_is_valid(chip->power_good_gpio)) {
		dev_err(chip->dev, "[rx1619] [%s] fail_power_good_gpio %d\n",
						 __func__, chip->power_good_gpio);
		return -EINVAL;
	}

	return 0;
}

static int rx1619_gpio_init(struct rx1619_chg *chip)
{
	int ret = 0;
	/*chip->rx_pinctrl = devm_pinctrl_get(chip->dev);
	if (IS_ERR_OR_NULL(chip->rx_pinctrl)) {
		dev_err(chip->dev, "No pinctrl config specified\n");
		ret = PTR_ERR(chip->dev);
		return ret;
	}

	chip->rx_gpio_active =
		pinctrl_lookup_state(chip->rx_pinctrl, "nu_active");
	if (IS_ERR_OR_NULL(chip->rx_gpio_active)) {
		dev_err(chip->dev, "No active config specified\n");
		ret = PTR_ERR(chip->rx_gpio_active);
		return ret;
	}
	chip->rx_gpio_suspend =
		pinctrl_lookup_state(chip->rx_pinctrl, "nu_suspend");
	if (IS_ERR_OR_NULL(chip->rx_gpio_suspend)) {
		dev_err(chip->dev, "No suspend config specified\n");
		ret = PTR_ERR(chip->rx_gpio_suspend);
		return ret;
	}

	ret = pinctrl_select_state(chip->rx_pinctrl,
			chip->rx_gpio_suspend);
	if (ret < 0) {
		dev_err(chip->dev, "fail to select pinctrl active rc=%d\n",
				ret);
		return ret;
	}*/
	if (gpio_is_valid(chip->tx_on_gpio)) { //colin1
		ret = gpio_request(chip->tx_on_gpio, "txon_gpio");
		if (ret < 0){
			printk("chip->tx_on_gpio request error\n");
			goto fail_tx_on_gpio;
		}else{
			gpio_direction_output(chip->tx_on_gpio, 0);
			pr_err("chip->tx_on_gpio request success\n");
		}
	}

	if (gpio_is_valid(chip->enable_gpio)) { //colin1
		ret = gpio_request(chip->enable_gpio, "enable_gpio");
		if (ret < 0){
			printk("chip->enable_gpio request error\n");
			goto fail_enable_gpio;
		}else{
			gpio_direction_output(chip->enable_gpio, 0);
			pr_err("chip->enable_gpio request success\n");
		}
	}

	if (gpio_is_valid(chip->power_good_gpio)) { //colin1
		ret = gpio_request(chip->power_good_gpio, "power_good_gpio");
		if (ret < 0){
			printk("chip->power_good_gpio request error\n");
			goto fail_power_good_gpio;
		}else{
			gpio_direction_input(chip->power_good_gpio);
			chip->power_good_irq = gpio_to_irq(chip->power_good_gpio);
			if(chip->power_good_irq < 0) {
				dev_err(chip->dev, "[rx1619] [%s] gpio_to_irq Fail! \n", __func__);
				goto fail_power_good_gpio;
			}
		}
	}

	if (gpio_is_valid(chip->irq_gpio)) {
		gpio_direction_input(chip->irq_gpio);//colin
		chip->client->irq=gpio_to_irq(chip->irq_gpio);
		if (chip->client->irq < 0) {
			dev_err(chip->dev, "[rx1619] [%s] gpio_to_irq Fail! \n", __func__);
			goto fail_irq_gpio;
		}
	} else {
		dev_err(chip->dev, "%s: irq gpio not provided\n", __func__);
		goto fail_irq_gpio;
	}

	return ret;


fail_irq_gpio:
	gpio_free(chip->irq_gpio);
fail_power_good_gpio:
	gpio_free(chip->power_good_gpio);
fail_enable_gpio:
	gpio_free(chip->enable_gpio);
fail_tx_on_gpio:
	gpio_free(chip->tx_on_gpio);

	return ret;
}


static ssize_t chip_cep_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	u8 cep_value;

	cep_value = rx1619_get_cep_value(g_chip);

	return sprintf(buf, "rx1619 cep : 0x%x \n", cep_value);
}



static ssize_t chip_vrect_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	unsigned int vrect = 0;

	vrect = rx1619_get_rx_vrect(g_chip);

	return sprintf(buf, "rx1619 Vrect : %d mV\n", vrect);
}


static ssize_t chip_vout_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	unsigned int vout = 0;

	vout = rx1619_get_rx_vout(g_chip);

	return sprintf(buf, "rx1619 Vout : %d mV\n", vout);
}


static ssize_t chip_iout_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	unsigned int iout = 0;

	iout = rx1619_get_rx_iout(g_chip);

	return sprintf(buf, "rx1619 Iout: %d mA\n", iout);
}


static ssize_t chip_vout_store(struct device *dev,
		struct device_attribute *attr,
		const char *buf,
		size_t count)
{
	int index;

	index = (int)simple_strtoul(buf, NULL, 10);

	if ((index < 4000) || (index > 21000)) {
		dev_err(g_chip->dev, "[rx1619] [%s] Store Voltage %s is invalid\n",
							__func__, buf);
		return count;
	} else {
		dev_info(g_chip->dev, "[rx1619] [%s] --Store output_voltage = %d\n",
							__func__, index);
		rx1619_set_vout(g_chip, index);
	}

	return count;
}


static ssize_t chip_debug_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	u8 data = 0;

	rx1619_dump_reg();
	/*msleep(100);
	rx1619_get_rx_vout(g_chip);
	rx1619_get_rx_vrect(g_chip);
	rx1619_get_rx_iout(g_chip);*/

	return sprintf(buf, "AP REQ DATA : 0x%x \n", data);
}


static ssize_t chip_debug_store(struct device *dev,
		struct device_attribute *attr,
		const char *buf,
		size_t count)
{
	int index = 0;
//	int ret = 0;
	u8 data[4] = {0x11,0x22,0x33,0x44};

	index = (int)simple_strtoul(buf, NULL, 10);

	if(index == 1) {//38 0a e0 2e
		//rx1619_set_vout(g_chip, 12000);

		//dev_err(g_chip->dev, "[rx1619] [%s] --------set vout  12V---- \n", __func__);
		//msleep(3000);

		//rx1619_write(g_chip, 0x38, REG_RX_SENT_DATA1);  //sent header
		//rx1619_write(g_chip, 0x0a, REG_RX_SENT_DATA2);  //sent cmd
		//rx1619_write(g_chip, 0x98, REG_RX_SENT_DATA3);
		//rx1619_write(g_chip, 0x3a, REG_RX_SENT_DATA4);

		rx1619_write(g_chip, PRIVATE_FAST_CHG_CMD, REG_RX_SENT_CMD);    //0x88 fast charge req
		rx1619_write(g_chip, AP_SENT_DATA_OK, REG_AP_RX_COMM);
		dev_err(g_chip->dev, "[rx1619] [%s] 0x88 fast charge req---------- \n", __func__);
	}

	if(index == 1) {
		rx1619_read_firmware_data_32k(g_chip);
	}

	if(index == 2) {
		rx1619_set_confirm_data(g_chip, 0x66);
	}

	if(index == 3) {
		rx1619_set_confirm_data(g_chip, 0x00);
	}

	if(index == 5) {
		rx1619_write_buffer(g_chip, data, 0x0000, 4);
		msleep(100);
		rx1619_write_buffer(g_chip, data, 0x0000, 4);
		msleep(100);
		rx1619_write_buffer(g_chip, data, 0x0000, 4);
		msleep(100);
		rx1619_write_buffer(g_chip, data, 0x0000, 4);
		msleep(100);
	}

	if(index == 6) {//38 0a e0 2e
		rx1619_write(g_chip, 0x18, REG_RX_SENT_DATA1);  //sent header
		rx1619_write(g_chip, 0x0a, REG_RX_SENT_DATA2);  //sent cmd

		rx1619_write(g_chip, 0x8D, REG_RX_SENT_CMD);   //sent test cmd
		rx1619_write(g_chip, AP_SENT_DATA_OK, REG_AP_RX_COMM);
		dev_err(g_chip->dev, "[rx1619] [%s] ---------0x92 set frequency---------- \n", __func__);
	}

	if(index == 7) {//38 0a e0 2e
		rx1619_write(g_chip, 0x28, REG_RX_SENT_DATA1);  //sent header
		rx1619_write(g_chip, 0x0a, REG_RX_SENT_DATA2);  //sent cmd
		rx1619_write(g_chip, 0xe0, REG_RX_SENT_DATA3);

		rx1619_write(g_chip, 0x8d, REG_RX_SENT_CMD);   //sent test cmd
		rx1619_write(g_chip, AP_SENT_DATA_OK, REG_AP_RX_COMM);
		dev_err(g_chip->dev, "[rx1619] [%s] ---------0x92 set frequency---------- \n", __func__);
	}

	if(index == 8) {//38 0a e0 2e
		rx1619_write(g_chip, 0x92, REG_RX_SENT_CMD);   //sent test cmd
		rx1619_write(g_chip, AP_SENT_DATA_OK, REG_AP_RX_COMM);
		dev_err(g_chip->dev, "[rx1619] [%s] ---------0x92 set frequency---------- \n", __func__);
	}

	if(index == 9) {//38 0a e0 2e
		rx1619_write(g_chip, 0x38, REG_RX_SENT_DATA1);  //sent header
		rx1619_write(g_chip, 0x0a, REG_RX_SENT_DATA2);  //sent cmd
		rx1619_write(g_chip, 0xe0, REG_RX_SENT_DATA3);
		rx1619_write(g_chip, 0x2e, REG_RX_SENT_DATA4);

		rx1619_write(g_chip, PRIVATE_PRODUCT_TEST_CMD, REG_RX_SENT_CMD);   //sent test cmd
		rx1619_write(g_chip, AP_SENT_DATA_OK, REG_AP_RX_COMM);
		dev_err(g_chip->dev, "[rx1619] [%s] ---------0x8d exit fast charge---------- \n", __func__);
	}

	return count;
}


static ssize_t chip_fod_parameter_store(struct device *dev,
		struct device_attribute *attr,
		const char *buf,
		size_t count)
{
	int i;
	for (i = 0; i < 8; i++) {
		fod_param[i] = (char)simple_strtoul(buf, NULL, 16);//fod_param[0]
		buf += 3;
	}

	for (i = 0; i < 8; i++)
		dev_info(g_chip->dev, "[%s]: fod_param[%d] = 0x%x\n", __func__, i, fod_param[i]);

	return count;
}


static ssize_t chip_firmware_update_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{

	bool status = false;

	if (g_chip->fw_update) {
		dev_err(g_chip->dev, "[sp6001] [%s] Firmware Update is on going!\n", __func__);
		return  scnprintf(buf, PAGE_SIZE, "Firmware Update is on going!\n");
	}
	rx1619_wi_boost_en(1);
	g_chip->fw_update = true;
	dev_info(g_chip->dev, "[sp6001] [%s] Firmware Update begin\n", __func__);
	status = rx1619_onekey_download_firmware(g_chip);
	rx1619_wi_boost_en(0);
	g_chip->fw_update = false;
	if (!status) {
		dev_err(g_chip->dev, "[rx1619] [%s] Firmware Update failed! Please try again!\n",
						__func__);
		return scnprintf(buf, PAGE_SIZE, "Firmware Update failed! Please try again! \n");

	} else {
		dev_info(g_chip->dev, "Firmware Update Success!!! boot_fw=0x%02x, tx_fw=0x%02x, rx_fw=0x%02x \n",
					g_fw_boot_id, g_fw_rx_id, g_fw_tx_id);

		dev_info(g_chip->dev, "[rx1619] [%s] Firmware Update Success!!! \n", __func__);
		return scnprintf(buf, PAGE_SIZE, "Firmware Update Success!!! boot_fw=0x%02x, tx_fw=0x%02x, rx_fw=0x%02x \n",
					g_fw_boot_id, g_fw_rx_id, g_fw_tx_id);
	}
}


static ssize_t chip_version_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	rx1619_check_firmware_version(g_chip);

	return scnprintf(buf, PAGE_SIZE, "rx_fw=V%02x, tx_fw=V%02x, chip:Nu%x%x \n",
				g_fw_rx_id, g_fw_tx_id, g_hw_id_h,g_hw_id_l);
}


static ssize_t txon_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	int ret;

	if (gpio_is_valid(g_chip->tx_on_gpio))
		ret = gpio_get_value(g_chip->tx_on_gpio);
	else {
		dev_err(g_chip->dev, "%s: txon gpio not provided\n", __func__);
		ret = -1;
	}

	dev_info(g_chip->dev, "txon gpio: %d\n", ret);
	return sprintf(buf, "txon enable : %d\n", ret);
}


static ssize_t txon_store(struct device *dev,
		struct device_attribute *attr,
		const char *buf,
		size_t count)
{
	int ret, enable;
	ret = (int)simple_strtoul(buf, NULL, 10);
	enable = !!ret;

	if(enable) {
		if (gpio_is_valid(g_chip->tx_on_gpio)) {
			g_chip->txon = true;
			gpio_set_value(g_chip->tx_on_gpio, 1);
			msleep(100);
			rx1619_start_tx_function(g_chip);
		}
	} else {
		if (gpio_is_valid(g_chip->tx_on_gpio)) {
			gpio_set_value(g_chip->tx_on_gpio, 0);
			msleep(100);
			g_chip->txon = false;
		}
	}

	return count;
}


static bool rx1619_push_rx_firmware(struct rx1619_chg *chip)
{
	u16 addr = 256;
	u8  addr_h, addr_l;
	int i = 0;
	int j = 0;
	u8 read_buf[4] = {0,0,0,0};
	char *fw_data = NULL;
	int pass_count = 0;
	int ret;

	if (chip->rx_fw_bin == NULL) {
		dev_err(chip->dev, "[rx1619] g_chip->rx_fw_bin == NULL \n");
		return false;
	}

	dev_err(chip->dev, "[rx1619] g_chip->rx_fw_bin != NULL \n");
	dev_err(chip->dev, "[rx1619] [%s] download rx enter \n", __func__);

	addr = 256;
	g_fw_data_lenth = (chip->rx_fw_len);
	fw_data = chip->rx_fw_bin;

	dev_err(chip->dev, "[rx1619] g_fw_data_lenth = %d  \n",g_fw_data_lenth);

	/************prepare_for_mtp_write************/
	ret = rx1619_enter_dtm_mode(chip);
	if (ret < 0)
		return false;

	dev_err(chip->dev, "[rx1619] 1 \n");

	ret = rx1619_config_gpio_1V8(chip);
	if (ret < 0)
		return false;
	/************prepare_for_mtp_write************/

	dev_err(chip->dev, "[rx1619] 2 \n");

	msleep(20);

	/************write_mtp_addr************/
	addr_h = (u8)(addr >> 8);
	addr_l = (u8)(addr & 0xff);
	rx1619_write(chip, addr_h, 0x0010);
	rx1619_write(chip, addr_l, 0x0011);
	/************write_mtp_addr************/

	/************enable write************/
	ret = rx1619_enter_write_mode(chip);
	if (ret < 0)
		return ret;
	/************enable write************/

	dev_err(chip->dev, "[rx1619] 3 \n");

	/************write data************/
	for (i = 0; i < g_fw_data_lenth; i += 4) {
		rx1619_write(chip, 0xff&(~fw_data[i+3]), 0x0012);
		usleep_range(1000, 1100);
		rx1619_write(chip, 0xff&(~fw_data[i+2]), 0x0012);
		usleep_range(1000, 1100);
		rx1619_write(chip, 0xff&(~fw_data[i+1]), 0x0012);
		usleep_range(1000, 1100);
		rx1619_write(chip, 0xff&(~fw_data[i+0]), 0x0012);
		usleep_range(1000, 1100);
	}
	/************write data************/

	/************end************/
	ret = rx1619_exit_write_mode(chip);
	if (ret < 0)
		return false;
	/************end************/

	dev_err(chip->dev, "[rx1619] 4 \n");

	/************exit dtm************/
	ret = rx1619_exit_dtm_mode(chip);
	if (ret < 0)
		return false;
	/************exit dtm************/

	dev_err(chip->dev, "[rx1619] [%s] download rx exit \n", __func__);

	msleep(500);

	dev_info(chip->dev, "[rx1619] [%s] check rx enter \n", __func__);
	pass_count = 0;

	/************prepare_for_mtp_read************/
	ret = rx1619_enter_dtm_mode(chip);
	if (ret < 0)
		return false;

	ret = rx1619_enter_read_mode(chip);
	if (ret < 0)
		return false;
	/************prepare_for_mtp_read************/

	msleep(10);

	for (i = 0; i < g_fw_data_lenth; i += 4) {
		/************write_mtp_addr************/
		addr_h = (u8)(addr >> 8);
		addr_l = (u8)(addr & 0xff);
		rx1619_write(chip, addr_h, 0x0010);
		rx1619_write(chip, addr_l, 0x0011);
		/************write_mtp_addr************/

		addr++;

		/************read pause************/
		ret = rx1619_read_pause(chip);
		if (ret < 0)
			return false;
		/************read pause************/

		/************read data************/
		rx1619_read(chip, &read_buf[3], 0x0013);
		rx1619_read(chip, &read_buf[2], 0x0014);
		rx1619_read(chip, &read_buf[1], 0x0015);
		rx1619_read(chip, &read_buf[0], 0x0016);
		/************read data************/

		if (i<20) {
			dev_err(chip->dev, "read_buf[3]=0x%x \n",read_buf[3]);
			dev_err(chip->dev, "read_buf[2]=0x%x \n",read_buf[2]);
			dev_err(chip->dev, "read_buf[1]=0x%x \n",read_buf[1]);
			dev_err(chip->dev, "read_buf[0]=0x%x \n",read_buf[0]);

			dev_err(chip->dev, "fw_data[3]=0x%x \n",(0xff&(~fw_data[i+3])));
			dev_err(chip->dev, "fw_data[2]=0x%x \n",(0xff&(~fw_data[i+3])));
			dev_err(chip->dev, "fw_data[1]=0x%x \n",(0xff&(~fw_data[i+1])));
			dev_err(chip->dev, "fw_data[0]=0x%x \n",(0xff&(~fw_data[i+0])));
		}

		if ((read_buf[0] == (0xff&(~fw_data[i+0]))) &&
				(read_buf[1] == (0xff&(~fw_data[i+1]))) &&
				(read_buf[2] == (0xff&(~fw_data[i+2]))) &&
				(read_buf[3] == (0xff&(~fw_data[i+3])))) {
				pass_count++;
		} else {
			j++;
			if(j >= 50) {
				goto CCC;
			}
		}
	}

CCC:
	/***********end************/
	ret = rx1619_exit_read_mode(chip);
	if (ret < 0)
		return false;
	/***********end************/

	/************exit dtm************/
	ret = rx1619_exit_dtm_mode(chip);
	if (ret < 0)
		return false;
	/************exit dtm************/

	dev_err(chip->dev, "error_conut= %d, pass_count=%d, (sizeof(fw_data_rx)) = %ld \n",
				j, pass_count, (sizeof(fw_data_rx)));

	dev_info(chip->dev, "fw_data version=0x%x, 0x%x, 0x%x, 0x%x \n",
			0xff&(~fw_data[g_fw_data_lenth-4]), 0xff&(~fw_data[g_fw_data_lenth-3]),
			0xff&(~fw_data[g_fw_data_lenth-2]), 0xff&(~fw_data[g_fw_data_lenth-1]));

	rx_fw_version = fw_data[g_fw_data_lenth-1];
	rx_bin_project_id_h = fw_data[g_fw_data_lenth-3];
	rx_bin_project_id_l = fw_data[g_fw_data_lenth-2];

	dev_info(chip->dev, "[rx1619] [%s] check rx exit \n", __func__);

	if (g_fw_data_lenth == (pass_count*4)) {
		dev_info(chip->dev, "[rx1619] [%s] Push rx success! \n", __func__);
		return true;
	} else {
		dev_info(chip->dev, "[rx1619] [%s] Push rx fail! \n", __func__);
		return false;
	}
}


static ssize_t attr_firmware_bin_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	bool ret = false;
	ret = rx1619_push_rx_firmware(g_chip);

	if (!ret) {
		dev_err(g_chip->dev, "[rx1619] [%s] RX Firmware Push failed! Please try again!\n",
						__func__);
		return scnprintf(buf, PAGE_SIZE, "RX Firmware Push failed! Please try again! \n");

	} else {
		dev_info(g_chip->dev, "rx_fw_version=%c%c_V%02x \n", rx_bin_project_id_h, rx_bin_project_id_l, rx_fw_version);
		dev_info(g_chip->dev, "[rx1619] [%s] RX Firmware Push Success!!! \n", __func__);
		return scnprintf(buf, PAGE_SIZE, "RX Firmware Push Success!!! rx_fw_ver=%c%c_V%02x\n",
				rx_bin_project_id_h, rx_bin_project_id_l, rx_fw_version);
	}
}


static ssize_t attr_firmware_bin_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	u8 *rx_fw_bin = NULL;
	if(g_chip->rx_fw_len + count >= 2 * 1024 * 1024) {
		dev_err(g_chip->dev, "The firmware is too large.\n");
		goto out;
	}

	rx_fw_bin = kmalloc(count + g_chip->rx_fw_len, GFP_KERNEL);
	if(rx_fw_bin == NULL) {
		dev_err(g_chip->dev, "write %d bytes failed.\n", (int)count);
		goto out;
	}

	memcpy(rx_fw_bin, g_chip->rx_fw_bin, g_chip->rx_fw_len);
	memcpy(rx_fw_bin + g_chip->rx_fw_len, buf, count);
	if(g_chip->rx_fw_bin != NULL) {
		kfree(g_chip->rx_fw_bin);
	}
	g_chip->rx_fw_bin = rx_fw_bin;
	g_chip->rx_fw_len += count;

out:
	return count;
}


static DEVICE_ATTR(chip_cep, S_IRUGO, chip_cep_show, NULL);
static DEVICE_ATTR(chip_vrect, S_IRUGO, chip_vrect_show, NULL);
static DEVICE_ATTR(chip_firmware_update, S_IWUSR | S_IRUGO, chip_firmware_update_show, NULL);
static DEVICE_ATTR(chip_fw_bin, S_IWUSR | S_IRUGO, attr_firmware_bin_show, attr_firmware_bin_store);
static DEVICE_ATTR(chip_version, S_IRUGO, chip_version_show, NULL);
static DEVICE_ATTR(chip_vout, S_IWUSR | S_IRUGO, chip_vout_show, chip_vout_store);
static DEVICE_ATTR(chip_iout, S_IRUGO, chip_iout_show, NULL);
static DEVICE_ATTR(chip_debug, S_IWUSR | S_IRUGO, chip_debug_show, chip_debug_store);
static DEVICE_ATTR(chip_fod_parameter, S_IWUSR, NULL, chip_fod_parameter_store);
static DEVICE_ATTR(txon, S_IWUSR | S_IRUGO, txon_show, txon_store);

static struct attribute *rx1619_sysfs_attrs[] = {
	&dev_attr_chip_cep.attr,
	&dev_attr_chip_vrect.attr,
	&dev_attr_chip_version.attr,
	&dev_attr_chip_vout.attr,
	&dev_attr_chip_iout.attr,
	&dev_attr_chip_debug.attr,
	&dev_attr_chip_fw_bin.attr,
	&dev_attr_chip_fod_parameter.attr,
	&dev_attr_chip_firmware_update.attr,
	&dev_attr_txon.attr,
	NULL,
};

static const struct attribute_group rx1619_sysfs_group_attrs = {
	.attrs = rx1619_sysfs_attrs,
};

#if 1
static enum power_supply_property rx1619_wireless_properties[] = {

	   POWER_SUPPLY_PROP_PRESENT,
	   POWER_SUPPLY_PROP_ONLINE,
//	   POWER_SUPPLY_PROP_CHARGING_ENABLED,
	   POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,

//	   POWER_SUPPLY_PROP_RX_CHIP_ID, //RX chip id

//	   POWER_SUPPLY_PROP_RX_VRECT, //RX vrect
	   POWER_SUPPLY_PROP_VOLTAGE_AVG,

//	   POWER_SUPPLY_PROP_RX_IOUT, //RX output current
	   POWER_SUPPLY_PROP_CURRENT_NOW,

//	   POWER_SUPPLY_PROP_RX_VOUT, //RX output voltage
	   POWER_SUPPLY_PROP_VOLTAGE_NOW,

//	   POWER_SUPPLY_PROP_RX_ILIMIT, //RX Main LDO output current limit
//	   POWER_SUPPLY_PROP_VOUT_SET, //Vout voltage set
	   POWER_SUPPLY_PROP_VOLTAGE_MAX,

	//POWER_SUPPLY_PROP_INPUT_VOLTAGE_REGULATION,
};


static int rx1619_wireless_set_property(struct power_supply *psy,
		enum power_supply_property prop,
		const union power_supply_propval *val)
{
	int ret;
	struct rx1619_chg *chip = power_supply_get_drvdata(psy);
//	int data;

	switch (prop) {
//		case POWER_SUPPLY_PROP_CHARGING_ENABLED:
		case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
			if (val->intval) {
				chip->is_suspend = false;
				rx1619_enable_charging(chip, true);
			} else {
				chip->is_suspend = true;
				rx1619_enable_charging(chip, false);
			}

			break;
//		case POWER_SUPPLY_PROP_VOUT_SET:
		case POWER_SUPPLY_PROP_VOLTAGE_MAX:
			ret = rx1619_set_vout(chip, val->intval);
			if(ret < 0)
				return ret;
			break;

			/*case POWER_SUPPLY_PROP_INPUT_VOLTAGE_REGULATION:
			  data = val->intval/1000;
			  data *= 2;
			  ret = rx1619_set_vout(chip, data);
			  break;*/
		default:
			return -EINVAL;
	}

	return 0;
}


static int rx1619_wireless_get_property(struct power_supply *psy,
		enum power_supply_property prop,
		union power_supply_propval *val)
{
	//int tmp;
	struct rx1619_chg *chip = power_supply_get_drvdata(psy);

	switch (prop) {

		case POWER_SUPPLY_PROP_PRESENT:
			val->intval = chip->present;
			break;
		case POWER_SUPPLY_PROP_ONLINE:
#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
			if (chip->present && !OTG_STAT && !chip->txon && (!DEV_STAT || !CC_STAT)) {
#else
			if (chip->present && !chip->txon){
#endif
				val->intval = chip->online = 1;
			}
			else
				val->intval = chip->online = 0;
			break;
//		case POWER_SUPPLY_PROP_CHARGING_ENABLED:
		case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
			val->intval = !chip->is_suspend;
			break;
//		case POWER_SUPPLY_PROP_RX_CHIP_ID:
			//		   val->intval = rx1619_get_rx_chip_id(chip);
//			break;
//		case POWER_SUPPLY_PROP_RX_VRECT:
		case POWER_SUPPLY_PROP_VOLTAGE_AVG:
			val->intval = rx1619_get_rx_vrect(chip);
			break;
//		case POWER_SUPPLY_PROP_RX_IOUT:
		case POWER_SUPPLY_PROP_CURRENT_NOW:
			val->intval = rx1619_get_rx_iout(chip);
			break;
//		case POWER_SUPPLY_PROP_RX_VOUT:
		case POWER_SUPPLY_PROP_VOLTAGE_NOW:
			val->intval = rx1619_get_rx_vout(chip);
			break;
//		case POWER_SUPPLY_PROP_VOUT_SET:
		case POWER_SUPPLY_PROP_VOLTAGE_MAX:
			val->intval = 0;
			break;

			/*case POWER_SUPPLY_PROP_INPUT_VOLTAGE_REGULATION:
			  tmp = rx1619_get_rx_vout(chip);
			  val->intval = tmp/2;
			  break;*/
		default:
			return -EINVAL;
	}
	return 0;
}
#endif

// first step: define regmap_config
static const struct regmap_config rx1619_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0xFFFF,
};

static int rx1619_prop_is_writeable(struct power_supply *psy,
		enum power_supply_property psp)
{
	int rc;

	switch (psp) {
//	case POWER_SUPPLY_PROP_CHARGING_ENABLED:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		rc = 1;
		break;
/*	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_REGULATION:
		return 1;*/
	default:
		rc = 0;
		break;
	}

	return rc;
}

/*
static void firmware_update(void)
{
	bool status = false;

	if (g_chip->fw_update) {
		dev_err(g_chip->dev, "[sp6001] [%s] Firmware Update is on going!\n", __func__);
		return;
	}
	rx1619_wi_boost_en(1);
	g_chip->fw_update = true;
	dev_info(g_chip->dev, "[sp6001] [%s] Firmware Update begin\n", __func__);
	status = rx1619_onekey_download_firmware(g_chip);
	if (!status) {
		dev_err(g_chip->dev, "[rx1619] [%s] Firmware Update failed! Please try again!\n",
						__func__);
	} else {
		dev_info(g_chip->dev, "Firmware Update Success!!! boot_fw=0x%02x, tx_fw=0x%02x, rx_fw=0x%02x \n",
					g_fw_boot_id, g_fw_rx_id, g_fw_tx_id);
		dev_info(g_chip->dev, "[rx1619] [%s] Firmware Update Success!!! \n", __func__);
	}
	rx1619_wi_boost_en(0);
	g_chip->fw_update = false;
}*/

static int rx1619_probe(struct i2c_client *client,const struct i2c_device_id *id)
{
	int ret = 0;
	struct rx1619_chg *chip;
//	struct kobject *rx1619_kobj;

	struct power_supply_config wip_psy_cfg = {};

	/*
	   int hw_id;

	   struct power_supply *batt_psy;

	   batt_psy = power_supply_get_by_name("battery");
	   if (!batt_psy) {
	   dev_err(&client->dev, "Battery supply not found; defer probe\n");
	   return -EPROBE_DEFER;
	   }
	 */

	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip) {
		dev_err(&client->dev, "i2c allocated device info data failed!\n");
		return -ENOMEM;
	}

	chip->regmap = devm_regmap_init_i2c(client, &rx1619_regmap_config);
	if (!chip->regmap) {
		dev_err(&client->dev, "parent regmap is missing\n");
		return -EINVAL;
	}

	chip->client = client;
	chip->dev = &client->dev;

	//chip->batt_psy = batt_psy;
	//chip->online = 0;
	chip->rx_fw_bin = NULL;
	chip->fw_update = false;
	chip->txon = false;

	device_init_wakeup(&client->dev, true);
	i2c_set_clientdata(client, chip);

	devm_pinctrl_get_select_default(&chip->client->dev);
	rx1619_parse_dt(chip);
	rx1619_gpio_init(chip);

#ifdef CONFIG_ARCH_PROJECT_SIM2FW010
	chip->input_wireless = devm_input_allocate_device(chip->dev);
	if (!chip->input_wireless)
		pr_err("rx1619 devm_input_allocate_device fail\n");
	else {
		chip->input_wireless->name = "wireless-charger";
		input_set_capability(chip->input_wireless, EV_KEY, KEY_WIRELESS);
		set_bit(INPUT_PROP_DIRECT, chip->input_wireless->propbit);
		ret = input_register_device(chip->input_wireless);
		if (ret) {
			dev_err(chip->dev, "Unable to register input device, error: %d \n", ret);
			return ret;
		}
	}
#endif

	mutex_init(&chip->wireless_chg_lock);
	mutex_init(&chip->wireless_chg_int_lock);
	INIT_DELAYED_WORK(&chip->wireless_int_work, rx1619_wireless_int_work);
	INIT_DELAYED_WORK(&chip->wireless_det_work, rx1619_wireless_det_work);
	INIT_DELAYED_WORK(&chip->tx_recheck_work, rx1619_tx_recheck_work);

	INIT_DELAYED_WORK(&chip->chg_monitor_work, rx_monitor_work);

	chip->wip_psy_d.name                    = "rx1619";
	chip->wip_psy_d.type                    = POWER_SUPPLY_TYPE_WIRELESS;
	chip->wip_psy_d.get_property            = rx1619_wireless_get_property;
	chip->wip_psy_d.set_property            = rx1619_wireless_set_property;
	chip->wip_psy_d.properties            = rx1619_wireless_properties;
	chip->wip_psy_d.num_properties        = ARRAY_SIZE(rx1619_wireless_properties);
	chip->wip_psy_d.property_is_writeable = rx1619_prop_is_writeable,

	wip_psy_cfg.drv_data = chip;

	chip->wip_psy = devm_power_supply_register(chip->dev, &chip->wip_psy_d, &wip_psy_cfg);
	if (IS_ERR(chip->wip_psy)) {
		dev_err(chip->dev, "Couldn't register wip psy rc=%ld\n", PTR_ERR(chip->wip_psy));
		return ret;
	}

	if(chip->client->irq) {
		ret = devm_request_threaded_irq(&chip->client->dev, chip->client->irq, NULL,
				rx1619_chg_stat_handler,
				(IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING | IRQF_ONESHOT),
				"rx1619_chg_stat_irq", chip);
		if (ret) {
			dev_err(chip->dev, "Failed irq = %d ret = %d\n", chip->client->irq, ret);
		}
	}
	enable_irq_wake(chip->client->irq);

	if(chip->power_good_irq) {
		ret = devm_request_threaded_irq(&chip->client->dev, chip->power_good_irq, NULL,
				rx1619_power_good_handler,
				(IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING | IRQF_ONESHOT),
				"rx1619_power_good_irq", chip);
		if (ret) {
			dev_err(chip->dev, "Failed irq = %d ret = %d\n", chip->power_good_irq, ret);
		}
	}
	enable_irq_wake(chip->power_good_irq);
	schedule_delayed_work(&chip->wireless_det_work, 0);

/*	rx1619_kobj = kobject_create_and_add("rx1619", NULL);
	if (!rx1619_kobj) {
		dev_err(chip->dev, "sysfs_create_group fail");
		goto error_sysfs;
	}*/

//	create_debugfs_entry(chip);
	ret = sysfs_create_group(&chip->dev->kobj,&rx1619_sysfs_group_attrs);
	if (ret < 0)
	{
		dev_err(chip->dev, "sysfs_create_group fail %d\n", ret);
		goto error_sysfs;
	}

	determine_initial_status(chip);
	//rx1619_dump_reg();
	g_chip = chip;
//	firmware_update();

	dev_err(chip->dev, "[rx1619] [%s] success! \n", __func__);

	return 0;


error_sysfs:
	sysfs_remove_group(&chip->dev->kobj, &rx1619_sysfs_group_attrs);
	dev_err(chip->dev, "[rx1619] [%s] rx1619 probe error_sysfs! \n", __func__);

	mutex_destroy(&chip->wireless_chg_lock);
	mutex_destroy(&chip->wireless_chg_int_lock);

	if (chip->irq_gpio > 0)
		gpio_free(chip->irq_gpio);

	return 0;
}

static int rx1619_remove(struct i2c_client *client)
{
	struct rx1619_chg *chip = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&chip->chg_monitor_work);
	cancel_delayed_work_sync(&chip->wireless_det_work);
	cancel_delayed_work_sync(&chip->wireless_int_work);

	return 0;
}

static const struct i2c_device_id rx1619_id[] = {
	{rx1619_DRIVER_NAME, 0},
	{},
};
MODULE_DEVICE_TABLE(i2c, rx1619_id);

static struct of_device_id  rx1619_match_table[] = {
	{ .compatible = "nuvolta,wl_charger_rx1619",},
	{}
};

static struct i2c_driver rx1619_driver = {
	.driver = {
		.name = rx1619_DRIVER_NAME,
		.of_match_table = rx1619_match_table,
	},
	.probe = rx1619_probe,
	.remove = rx1619_remove,
	.id_table = rx1619_id,
};

static int __init rx1619_init(void)
{
	int ret;

	ret = i2c_add_driver(&rx1619_driver);
	if (ret)
		printk(KERN_ERR "rx1619 i2c driver init failed!\n");

	return ret;
}

static void __exit rx1619_exit(void)
{
	i2c_del_driver(&rx1619_driver);
}

module_init(rx1619_init);
module_exit(rx1619_exit);

MODULE_AUTHOR("colin");
MODULE_DESCRIPTION("NUVOLTA Wireless Power Charger Monitor driver");
MODULE_LICENSE("GPL");
