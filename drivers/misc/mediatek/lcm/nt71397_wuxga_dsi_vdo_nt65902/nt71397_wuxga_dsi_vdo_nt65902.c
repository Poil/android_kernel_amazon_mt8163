/*
 * NT71397 WUXGA DSI video-mode panel (NT65902 power IC) — Acer Iconia Tab 10 A3-A40.
 *
 * Reconstructed from the stock Acer kernel (3.18.22, 9.001.00_WW_GEN1) by
 * disassembly; see a3-a40/analysis/REPORT.md. Panel datasheet reference:
 * OSD100T2587-53TS (NT71397, "turn on peripheral" 0x32 required).
 *
 * Stock DT node: lcm { compatible = "mediatek,lcm";
 *   lcm_power_gpio = <&pio 84 0>; lcm_reset_gpio = <&pio 30 0>;
 *   reg-lcm-supply = <VGP3>; }
 */
#include <linux/string.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/gpio.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/regulator/consumer.h>
#include "lcm_drv.h"

#define FRAME_WIDTH  1920
#define FRAME_HEIGHT 1200

static LCM_UTIL_FUNCS lcm_util;
#define MDELAY(n) (lcm_util.mdelay(n))
#define dsi_set_cmdq(pdata, queue_size, force_update) \
	lcm_util.dsi_set_cmdq(pdata, queue_size, force_update)

static int gpio_lcd_pwr_en = -1;
static int gpio_lcd_rst = -1;
static struct regulator *lcm_vgp;

static void lcm_get_gpio(void)
{
	struct device_node *np;

	if (gpio_is_valid(gpio_lcd_pwr_en) && gpio_is_valid(gpio_lcd_rst))
		return;
	np = of_find_compatible_node(NULL, NULL, "mediatek,lcm");
	if (!np) {
		pr_err("LCM: no mediatek,lcm node\n");
		return;
	}
	gpio_lcd_pwr_en = of_get_named_gpio(np, "lcm_power_gpio", 0);
	gpio_lcd_rst = of_get_named_gpio(np, "lcm_reset_gpio", 0);
	pr_notice("LCM: nt71397 pwr gpio %d, rst gpio %d\n", gpio_lcd_pwr_en, gpio_lcd_rst);
}

static void lcm_set_gpio_output(int gpio, int value)
{
	if (!gpio_is_valid(gpio))
		return;
	gpio_direction_output(gpio, value);
	gpio_set_value(gpio, value);
}

static int nt71397_vgp_enable(void)
{
	int ret;

	if (IS_ERR_OR_NULL(lcm_vgp))
		return 0;
	ret = regulator_set_voltage(lcm_vgp, 1800000, 1800000);
	if (ret)
		pr_err("LCM: set VGP3 1.8V failed %d\n", ret);
	ret = regulator_get_voltage(lcm_vgp);
	if (ret != 1800000)
		pr_err("LCM: check regulator voltage=1800000 fail! (voltage: %d)\n", ret);
	return regulator_enable(lcm_vgp);
}

static int nt71397_vgp_disable(void)
{
	if (!IS_ERR_OR_NULL(lcm_vgp) && regulator_is_enabled(lcm_vgp))
		return regulator_disable(lcm_vgp);
	return 0;
}

static void init_lcm_registers(void)
{
	unsigned int data_array[1];

	MDELAY(10);
	MDELAY(80);
	data_array[0] = 0x00003200; /* DSI "Turn On Peripheral" short packet */
	dsi_set_cmdq(data_array, 1, 1);
}

static void lcm_set_util_funcs(const LCM_UTIL_FUNCS *util)
{
	memcpy(&lcm_util, util, sizeof(LCM_UTIL_FUNCS));
}

static void lcm_get_params(LCM_PARAMS *params)
{
	memset(params, 0, sizeof(LCM_PARAMS));

	params->type = LCM_TYPE_DSI;
	params->width = FRAME_WIDTH;
	params->height = FRAME_HEIGHT;

	params->dsi.mode = SYNC_EVENT_VDO_MODE;
	params->dsi.LANE_NUM = LCM_FOUR_LANE;
	params->dsi.data_format.format = LCM_DSI_FORMAT_RGB888;
	params->dsi.packet_size = 256;
	params->dsi.PS = LCM_PACKED_PS_24BIT_RGB888;
	params->dsi.word_count = FRAME_WIDTH * 3;

	params->dsi.vertical_sync_active = 2;
	params->dsi.vertical_backporch = 15;
	params->dsi.vertical_frontporch = 60;
	params->dsi.vertical_active_line = FRAME_HEIGHT;

	params->dsi.horizontal_sync_active = 2;
	params->dsi.horizontal_backporch = 60;
	params->dsi.horizontal_frontporch = 80;
	params->dsi.horizontal_active_pixel = FRAME_WIDTH;

	params->dsi.PLL_CLOCK = 455;
	params->dsi.ssc_disable = 1;
	params->dsi.cont_clock = 1;
}

static void lcm_init(void)
{
	lcm_get_gpio();
	lcm_set_gpio_output(gpio_lcd_pwr_en, 1);
	nt71397_vgp_enable();
	MDELAY(20);
	lcm_set_gpio_output(gpio_lcd_rst, 1);
	MDELAY(20);
	MDELAY(200);
	init_lcm_registers();
}

static void lcm_suspend(void)
{
	lcm_get_gpio();
	lcm_set_gpio_output(gpio_lcd_rst, 0);
	MDELAY(20);
	lcm_set_gpio_output(gpio_lcd_pwr_en, 0);
	nt71397_vgp_disable();
	MDELAY(20);
}

static void lcm_resume(void)
{
	lcm_init();
}

LCM_DRIVER nt71397_wuxga_dsi_vdo_nt65902_lcm_drv = {
	.name = "NT71397_WUXGA_DSI_VDO_NT65902",
	.set_util_funcs = lcm_set_util_funcs,
	.get_params = lcm_get_params,
	.init = lcm_init,
	.suspend = lcm_suspend,
	.resume = lcm_resume,
};

/* Platform driver: only fetches the reg-lcm (VGP3) supply, as the stock one. */
static int lcm_probe(struct platform_device *pdev)
{
	lcm_vgp = devm_regulator_get(&pdev->dev, "reg-lcm");
	if (IS_ERR(lcm_vgp)) {
		dev_err(&pdev->dev, "failed to get reg-lcm LDO, %ld\n", PTR_ERR(lcm_vgp));
		return PTR_ERR(lcm_vgp);
	}
	lcm_get_gpio();
	/* LK already powered the panel: keep the supply enabled and counted. */
	return regulator_enable(lcm_vgp);
}

static const struct of_device_id lcm_of_ids[] = {
	{ .compatible = "mediatek,lcm", },
	{}
};

static struct platform_driver lcm_driver = {
	.probe = lcm_probe,
	.driver = {
		.name = "mtk_lcm",
		.owner = THIS_MODULE,
		.of_match_table = lcm_of_ids,
	},
};

static int __init lcm_drv_init(void)
{
	return platform_driver_register(&lcm_driver);
}
late_initcall(lcm_drv_init);
MODULE_DESCRIPTION("NT71397 WUXGA DSI panel for Acer A3-A40");
MODULE_LICENSE("GPL");
