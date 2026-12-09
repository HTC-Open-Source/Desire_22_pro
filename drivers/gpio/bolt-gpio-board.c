
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/gpio/driver.h>
#include <linux/platform_device.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/sysfs.h>

#define DRV_NAME "bolt_board_id"

/*struct bolt_board_id_gpio {
	int bord_id_gpio0;
	int bord_id_gpio1;
	int bord_id_gpio2;
};*/

struct board_id_pinctrl {
	struct pinctrl *ts_pinctrl;
	struct pinctrl_state *int_default;
};
struct board_id_pinctrl board_pinctrl;

static int curr_board_id = 0;

static int board_id_pinctrl_init(struct platform_device *pdev)
{
	int ret = 0;


	board_pinctrl.ts_pinctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR_OR_NULL(board_pinctrl.ts_pinctrl)) {
		printk("Failed to get pinctrl");
		ret = PTR_ERR(board_pinctrl.ts_pinctrl);
		board_pinctrl.ts_pinctrl= NULL;
		return ret;
	}

	board_pinctrl.int_default = pinctrl_lookup_state(board_pinctrl.ts_pinctrl, "default");
	if (IS_ERR_OR_NULL(board_pinctrl.int_default)) {
		printk("Pin state[default] not found");
		ret = PTR_ERR(board_pinctrl.int_default);
		goto exit_put;
	}

	return 0;
exit_put:

	return ret;
}

static bool board_id_read(struct platform_device *pdev)
{
	int value;
        int board_id_gpio =0;
        int ret;

	pr_err("%s: configure gpios for BOLT_HW_BORAD_ID\n", __func__);

	board_id_gpio = of_get_named_gpio(pdev->dev.of_node,"sim,bord_id_gpio", 0);
	if (board_id_gpio < 0) {
		dev_err(&pdev->dev,
			"property %s in node %s not found %d\n",
			"sim,bord_id_gpio0", pdev->dev.of_node->full_name,
			board_id_gpio);
                        return -EINVAL;
	} else {
		if (!gpio_is_valid(board_id_gpio)) {
			pr_err("%s: Invalid gpio: %d", __func__,board_id_gpio);
			return -EINVAL;
		}
	}
        //pr_err("%s: board_id_gpio:%d\n", __func__,board_id_gpio);

        ret= board_id_pinctrl_init(pdev);

	value = gpio_get_value_cansleep(board_id_gpio);
	curr_board_id = value;

        pr_err("%s: curr_board_id:%d\n", __func__,curr_board_id);
	return true;
}

static ssize_t board_id_show(struct device *device, struct device_attribute *attr,  char *buf)
{
        return sprintf(buf,"board_id:%d\n",curr_board_id);
}

static ssize_t board_id_store(struct device *device, struct device_attribute *attr,  const char *buf, size_t count)
{
	return count;
}


static DEVICE_ATTR(board_id_status,S_IRUGO, board_id_show,board_id_store);


static struct device_attribute *board_id_status_attr_list[] = {
	&dev_attr_board_id_status,
};

static int board_id_status_create_attr(struct device *dev)
{
	int idx, err = 0;
	int num = (int)(sizeof(board_id_status_attr_list) / sizeof(board_id_status_attr_list[0]));
pr_err("%s:%d\n", __func__, __LINE__);
	if (!dev)
		return -EINVAL;
pr_err("%s:%d\n", __func__, __LINE__);
	for (idx = 0; idx < num; idx++) {
		err = device_create_file(dev, board_id_status_attr_list[idx]);
		break;
		if (err) {
			pr_err("device_create_file (%s) = %d\n", board_id_status_attr_list[idx]->attr.name, err);
			break;
		}
	}
	return err;
}

static int bolt_board_id_probe(struct platform_device *pdev)
{

	board_id_read(pdev);

	if (board_id_status_create_attr(&pdev->dev) != 0)
	{
		dev_dbg(&pdev->dev, "unable to create attributes!!\n");
pr_err("%s:%d\n", __func__, __LINE__);
	}

	return 0;
}

static int bolt_board_id_remove(struct platform_device *pdev)
{
	return 0;
}

static const struct of_device_id bolt_board_id_of_match[]  = {
	{ .compatible = "sim,bord-id-gpio", },
	{},
};

static struct platform_driver bolt_board_id_driver = {
	.driver = {
		.name = DRV_NAME,
		.owner = THIS_MODULE,
		.of_match_table = bolt_board_id_of_match,
	},
	.probe = bolt_board_id_probe,
	.remove = bolt_board_id_remove,
};

static int __init bolt_board_id_init(void)
{
	return platform_driver_register(&bolt_board_id_driver);
}
late_initcall(bolt_board_id_init);

static void __exit bolt_board_id_exit(void)
{
	return platform_driver_unregister(&bolt_board_id_driver);
}
module_exit(bolt_board_id_exit);

MODULE_DESCRIPTION("Simcom HW");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("platform:" DRV_NAME);
MODULE_DEVICE_TABLE(of, bolt_board_id_of_match);

