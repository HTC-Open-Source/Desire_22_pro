#include <linux/slab.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/stat.h>
#include <linux/of.h>
#include <linux/of_gpio.h>

#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/input.h>
#include <linux/workqueue.h>
//#include <linux/gpio_event.h>
#include <linux/gpio.h>
#include <linux/regulator/consumer.h>

#define n303_nrf24le1_DEBUG
#ifdef n303_nrf24le1_DEBUG
#define STD(fmt, args...) printk(fmt, ##args)
#else
#define STD(fmt, args...) do { } while (0)
#endif

#define CTL_BEIDOU      "2"
#define CTL_GPS         "1"
#define CTL_POWER_OFF   "0"

static struct class *n303_nrf24le1_power_calss = NULL;
static struct device *n303_nrf24le1_power_dev = NULL;
static unsigned int power_flag = 0;
static int gps_en_gpio0 = -1;
static int gps_en_gpio1 = -1;
static int hw_ver = 1;

static ssize_t n303_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	char * s = buf;
	STD("%s\n", __func__);
	s += sprintf(buf, "%u\n%d\n%d\n", power_flag,gps_en_gpio0,gps_en_gpio1);
	return s - buf;
}

static ssize_t n303_store(struct device *dev,
		struct device_attribute *attr, const char *buf,
		size_t count)
{
unsigned long value;

    int err = 0;

    if (count > 2)
        return -EINVAL;

     err = kstrtoul(buf, 10, &value);
     if (err != 0)
        return err;

	printk(">>>>>>>>>>>>start>>>>>>>>>>%s,%s\n",__FUNCTION__,buf);
	if (value == 2){
		STD("n303 module power up\n");
		gpio_set_value(gps_en_gpio0, 1);//89
		gpio_set_value(gps_en_gpio1, 1);//88
		power_flag=2;
		printk(">>>>>>>>>>beidou>>>>>>>>>>>>>>>>%s\n",__FUNCTION__);
	    }
	else if (value == 1){
		STD("n303 module power down\n");
		gpio_set_value(gps_en_gpio0, 1);//89
		gpio_set_value(gps_en_gpio1, 0);//88
		power_flag=1;
		printk(">>>>>>>>>>GPS>>>>>>>>>>>>>>>>%s\n",__FUNCTION__);

	    }
	else if (value == 0){
		STD("n303 module power down\n");
		gpio_set_value(gps_en_gpio0, 0);
		gpio_set_value(gps_en_gpio1, 0);
		power_flag=0;
		printk(">>>>>>>>>>off>>>>>>>>>>>>>>>>%s\n",__FUNCTION__);
	    }
	else
	    {
		STD("Invalid cmd.\n");
	    }

	return count;
}

static ssize_t nrf24le1_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	/* char * s = buf; */
	STD("%s\n", __func__);
	/* s += sprintf(buf, "%u\n", power_flag); */
	return strlen(buf);
}

static ssize_t nrf24le1_store(struct device *dev,
		struct device_attribute *attr, const char *buf,
		size_t count)
{
unsigned long value;

    int err = 0;

    if (count > 2)
        return -EINVAL;

     err = kstrtoul(buf, 10, &value);
     if (err != 0)
        return err;

	printk(">>>>>>>>>>>>start>>>>>>>>>>%s,%s\n",__FUNCTION__,buf);
	if (value == 2){
		STD("n303 module power up\n");
		gpio_set_value(gps_en_gpio0, 1);//89
		gpio_set_value(gps_en_gpio1, 1);//88
		printk(">>>>>>>>>>beidou>>>>>>>>>>>>>>>>%s\n",__FUNCTION__);
	}
	else if (value == 1){
		STD("n303 module power down\n");
		gpio_set_value(gps_en_gpio0, 1);//89
		gpio_set_value(gps_en_gpio1, 0);//88
		printk(">>>>>>>>>>GPS>>>>>>>>>>>>>>>>%s\n",__FUNCTION__);
	}
	
	else if (value == 0){
		STD("n303 module power down\n");
		gpio_set_value(gps_en_gpio0, 0);
		gpio_set_value(gps_en_gpio1, 0);
		printk(">>>>>>>>>>off>>>>>>>>>>>>>>>>%s\n",__FUNCTION__);
	 }
	else
	    {
		STD("Invalid cmd.\n");
	    }
	

	return count;
}


static struct device_attribute n303_dev_attr = {
	.attr = {
		.name = "ctl_n303",
		.mode = S_IRWXU|S_IRWXG|S_IRWXO,
	},
	.show = n303_show,
	.store = n303_store,
};

static struct device_attribute nrf24le1_dev_attr = {
	.attr = {
		.name = "ctl_nrf24le1",
		.mode = S_IRWXU|S_IRWXG|S_IRWXO,
	},
	.show = nrf24le1_show,
	.store = nrf24le1_store,
};


int gpio_init(struct device_node *np, int hw_ver)
{
	int ret = 0;
	printk(">>>>>>>>>>>>>>>>>>>>>>>>>>%s\n",__FUNCTION__);

	gps_en_gpio0 = of_get_named_gpio(np, "gps_en_gpio0", 0);
	printk("gps_en_gpio0:%d\n",gps_en_gpio0);

	if(gpio_is_valid(gps_en_gpio0)){
		printk("en gpio is valid\n");
		ret = gpio_request(gps_en_gpio0,"n303_nrf24le1_en_gpio");
		if (ret) {
			STD("%s: request gps_en_gpio0 failed\n", __func__);
			goto ERR1;
		}
	}

	ret = gpio_direction_output(gps_en_gpio0, 0);
	if (ret) {
		STD("%s: gps_en_gpio0 direction output failed\n", __func__);
		goto ERR2;
	}

	gpio_set_value(gps_en_gpio0, 0);

	gps_en_gpio1 = of_get_named_gpio(np, "gps_en_gpio1", 0);
	printk("gps_en_gpio1:%d\n",gps_en_gpio1);

	if(gpio_is_valid(gps_en_gpio1)){
		ret = gpio_request(gps_en_gpio1, "nrf24le1_ls_gpio");
		printk("en gpio1 is valid\n");
		if (ret) {
			STD("%s: request gps_en_gpio1 failed\n", __func__);
			goto ERR2;
		}
	}

	ret = gpio_direction_output(gps_en_gpio1, 0);
	if (ret) {
		STD("%s: gps_en_gpio1 direction output failed\n", __func__);
		goto ERR3;
	}
	
	gpio_set_value(gps_en_gpio1, 0);

	return 0;
ERR1:
	return ret;
ERR2:
	gpio_free(gps_en_gpio0);
	return ret;
ERR3:
	gpio_free(gps_en_gpio0);
	gpio_free(gps_en_gpio1);
	return ret;
}

static int n303_nrf24le1_probe(struct platform_device *pdev)
{
	int ret = 0;
	struct device_node *np = pdev->dev.of_node;


	if (!pdev || !np){
		STD("%s:pdev null or of_node not found", __func__);
		return -EINVAL;
	}
	//hw_ver = get_board_version();
	ret = gpio_init(np, hw_ver);
	if (ret)
	{
		STD("%s: gpio init failed\n", __func__);
		return ret;
	}
	
	n303_nrf24le1_power_calss = class_create(THIS_MODULE, "n303_nrf24le1_power");
	if(IS_ERR(n303_nrf24le1_power_calss))
	{
		ret = PTR_ERR(n303_nrf24le1_power_calss);
		printk("Failed to create class.\n");
		return ret;
	}
	
	n303_nrf24le1_power_dev = device_create(n303_nrf24le1_power_calss, NULL, 0, NULL, "n303_nrf24le1");
	if (IS_ERR(n303_nrf24le1_power_dev))
	{
		ret = PTR_ERR(n303_nrf24le1_power_calss);
		printk("Failed to create device(n303_nrf24le1_power_dev)!\n");
		return ret;
	}
	
	ret = device_create_file(n303_nrf24le1_power_dev, &n303_dev_attr);
	if (ret)
		STD("%s: n303 creat sysfs failed\n",__func__);

	ret = device_create_file(n303_nrf24le1_power_dev, &nrf24le1_dev_attr);
	if (ret)
		STD("%s: nrf24le1 creat sysfs failed\n",__func__);
	return 0;
}

static int n303_nrf24le1_remove(struct platform_device *pdev)
{
	device_destroy(n303_nrf24le1_power_calss, 0);
	class_destroy(n303_nrf24le1_power_calss);
	device_remove_file(n303_nrf24le1_power_dev, &n303_dev_attr);
	if (gpio_is_valid(gps_en_gpio0))
	{
		gpio_free(gps_en_gpio0);
	}
	if (gpio_is_valid(gps_en_gpio1))
	{
		gpio_free(gps_en_gpio1);
	}
	device_remove_file(n303_nrf24le1_power_dev, &nrf24le1_dev_attr);
	return 0;
}

static struct of_device_id n303_nrf24le1_match_table[] = {
	{.compatible = "n303,nrf24le1"},
	{}
};

static struct platform_driver n303_nrf24le1_driver = {
	.driver = {
		.name = "n303_nrf24le1",
		.of_match_table = n303_nrf24le1_match_table,
	},
	.probe = n303_nrf24le1_probe,
	.remove = n303_nrf24le1_remove,
};

static __init int n303_nrf24le1_init(void)
{
	printk(">>>>>>>>>>>>>>>>>>>>>>>>>>%s\n",__FUNCTION__);
	return platform_driver_register(&n303_nrf24le1_driver);
}

static void __exit n303_nrf24le1_exit(void)
{
	printk(">>>>>>>>>>>>>>>>>>>>>>>>>>%s\n",__FUNCTION__);
	platform_driver_unregister(&n303_nrf24le1_driver);
}
module_init(n303_nrf24le1_init);
module_exit(n303_nrf24le1_exit);

MODULE_AUTHOR("KEDACOM, zhouliangjiong@kedacom.com");
MODULE_DESCRIPTION("KEDACOM GPS/BD RFID Combo Module");
MODULE_LICENSE("GPL");
