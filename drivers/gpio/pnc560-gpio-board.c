
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/gpio/driver.h>
#include <linux/platform_device.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/sysfs.h>

#define DRV_NAME "pnc560_board_id"

struct pnc560_board_id_gpio {
	int bord_id_gpio0;
	int bord_id_gpio1;
	int bord_id_gpio2;
};

struct board_id_pinctrl {
	struct pinctrl *ts_pinctrl;
	struct pinctrl_state *int_default;
};
struct board_id_pinctrl mt_pinctrl;

static int curr_board_id = 0;

static int board_id0_gpio_support(struct platform_device *pdev,struct pnc560_board_id_gpio *pdata)
{
	pdata->bord_id_gpio0 = of_get_named_gpio(pdev->dev.of_node,"sim,bord_id_gpio0", 0);
	if (pdata->bord_id_gpio0 < 0) {
		dev_err(&pdev->dev,
			"property %s in node %s not found %d\n",
			"sim,bord_id_gpio0", pdev->dev.of_node->full_name,
			pdata->bord_id_gpio0);
	} else {
		if (!gpio_is_valid(pdata->bord_id_gpio0)) {
			pr_err("%s: Invalid gpio: %d", __func__,pdata->bord_id_gpio0);
			return -EINVAL;
		}
	}
	return 0;
}

static int board_id1_gpio_support(struct platform_device *pdev,struct pnc560_board_id_gpio *pdata)
{
	pdata->bord_id_gpio1 = of_get_named_gpio(pdev->dev.of_node,"sim,bord_id_gpio1", 0);
	if (pdata->bord_id_gpio1 < 0) {
		dev_err(&pdev->dev,
			"property %s in node %s not found %d\n",
			"sim,bord_id_gpio1", pdev->dev.of_node->full_name,
			pdata->bord_id_gpio1);
	} else {
		if (!gpio_is_valid(pdata->bord_id_gpio1)) {
			pr_err("%s: Invalid gpio: %d", __func__,pdata->bord_id_gpio1);
			return -EINVAL;
		}
	}
	return 0;
}
static int board_id2_gpio_support(struct platform_device *pdev,struct pnc560_board_id_gpio *pdata)
{
	pdata->bord_id_gpio2 = of_get_named_gpio(pdev->dev.of_node,"sim,bord_id_gpio2", 0);
	if (pdata->bord_id_gpio2 < 0) {
		dev_err(&pdev->dev,
			"property %s in node %s not found %d\n",
			"sim,bord_id_gpio2", pdev->dev.of_node->full_name,
			pdata->bord_id_gpio2);
	} else {
		if (!gpio_is_valid(pdata->bord_id_gpio2)) {
			pr_err("%s: Invalid gpio: %d", __func__,pdata->bord_id_gpio2);
			return -EINVAL;
		}
	}
	return 0;
}

static bool board_id_read(struct pnc560_board_id_gpio *pdata)
{
	int value;

	pr_debug("%s: configure gpios for PNC560_HW_BORAD_ID\n", __func__);

	value = gpio_get_value_cansleep(pdata->bord_id_gpio0);
	curr_board_id = curr_board_id | (value << 0);

	value = gpio_get_value_cansleep(pdata->bord_id_gpio1);
	curr_board_id = curr_board_id | (value << 1);

	value = gpio_get_value_cansleep(pdata->bord_id_gpio2);
	curr_board_id = curr_board_id | (value << 2);

        //pr_err("%s: curr_board_id:%d\n", __func__,curr_board_id);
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

	if (!dev)
		return -EINVAL;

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

static int board_id_pinctrl_init(struct platform_device *pdev)
{
	int ret = 0;


	mt_pinctrl.ts_pinctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR_OR_NULL(mt_pinctrl.ts_pinctrl)) {
		printk("Failed to get pinctrl");
		ret = PTR_ERR(mt_pinctrl.ts_pinctrl);
		mt_pinctrl.ts_pinctrl= NULL;
		return ret;
	}

	mt_pinctrl.int_default = pinctrl_lookup_state(mt_pinctrl.ts_pinctrl, "default");
	if (IS_ERR_OR_NULL(mt_pinctrl.int_default)) {
		printk("Pin state[default] not found");
		ret = PTR_ERR(mt_pinctrl.int_default);
		goto exit_put;
	}

	return 0;
exit_put:

	return ret;
}

static int pnc560_board_id_probe(struct platform_device *pdev)
{
	struct pnc560_board_id_gpio *pdata = NULL;
	int ret;
	pdata = devm_kzalloc(&pdev->dev,
			sizeof(struct pnc560_board_id_gpio), GFP_KERNEL);
	if (!pdata)
		return -ENOMEM;

	ret = board_id0_gpio_support(pdev, pdata);
	if (ret < 0) {
		pr_err("%s: failed to board_id0_gpio_support %d\n",__func__, ret);
		return ret;
	}

	ret = board_id1_gpio_support(pdev, pdata);
	if (ret < 0) {
		pr_err("%s: failed to board_id1_gpio_support %d\n",__func__, ret);
		return ret;
	}

	ret = board_id2_gpio_support(pdev, pdata);
	if (ret < 0) {
		pr_err("%s: failed to board_id2_gpio_support %d\n",__func__, ret);
		return ret;
	}

        ret= board_id_pinctrl_init(pdev);

	board_id_read(pdata);

	if (board_id_status_create_attr(&pdev->dev) != 0)
	{
		dev_dbg(&pdev->dev, "unable to create attributes!!\n");
	}

	return 0;
}

static int pnc560_board_id_remove(struct platform_device *pdev)
{
	return 0;
}

static const struct of_device_id pnc560_board_id_of_match[]  = {
	{ .compatible = "sim,bord-id-gpio", },
	{},
};

static struct platform_driver pnc560_board_id_driver = {
	.driver = {
		.name = DRV_NAME,
		.owner = THIS_MODULE,
		.of_match_table = pnc560_board_id_of_match,
	},
	.probe = pnc560_board_id_probe,
	.remove = pnc560_board_id_remove,
};

static int __init pnc560_board_id_init(void)
{
	return platform_driver_register(&pnc560_board_id_driver);
}
late_initcall(pnc560_board_id_init);

static void __exit pnc560_board_id_exit(void)
{
	return platform_driver_unregister(&pnc560_board_id_driver);
}
module_exit(pnc560_board_id_exit);

MODULE_DESCRIPTION("Simcom HW");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("platform:" DRV_NAME);
MODULE_DEVICE_TABLE(of, pnc560_board_id_of_match);

