/*
 * Minimal Elan eKTH3260 touchscreen driver for the Acer Iconia Tab 10 A3-A40.
 *
 * Protocol taken from the Elan "elan_ktf" driver (LineageOS
 * android_kernel_asus_P024, drivers/input/touchscreen/ekth3260). This driver
 * never enters IAP / firmware update mode: it only resets the controller,
 * reads its info and reports touches (multitouch protocol B).
 *
 * DT (Acer): i2c0 cap_touch@10 { compatible = "mediatek,cap_touch";
 *   interrupts = <EINT 46 falling>; int-gpio = <35>; rst-gpio = <45>; }
 * Power: PMIC "vibr" LDO (vtouch-supply), 2.8 V.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2.
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/of_irq.h>
#include <linux/regulator/consumer.h>

#define ELAN_PACKET_SIZE	36
#define ELAN_MAX_FINGERS	10

#define HELLO_PKT		0x55
#define TWO_FINGERS_PKT		0x5A
#define FIVE_FINGERS_PKT	0x5D
#define MTK_FINGERS_PKT		0x6D
#define TEN_FINGERS_PKT		0x62
#define CMD_R_PKT		0x53
#define CMD_S_PKT		0x52

/*
 * Axis mapping, settable on the kernel command line (elan_a3a40.swap_xy=1 ...).
 * Coordinates are reported in the panel's native portrait frame (1200x1920);
 * Android rotates them with the display (stock: landscape, SurfaceOrientation 1).
 * Validated: raw x (0..2048) is the short axis, inverted; raw y the long axis.
 */
static bool swap_xy;
module_param(swap_xy, bool, 0444);
static bool invert_x = true;
module_param(invert_x, bool, 0444);
static bool invert_y;
module_param(invert_y, bool, 0444);
static int debug_packets = 20;
module_param(debug_packets, int, 0444);

struct elan_a3a40 {
	struct i2c_client *client;
	struct input_dev *input;
	struct regulator *vdd;
	int int_gpio;
	int rst_gpio;
	u16 x_res;	/* raw controller range */
	u16 y_res;
	u16 x_max;	/* reported range, after swap */
	u16 y_max;
};

static int elan_wait_int(struct elan_a3a40 *ts, int timeout_ms)
{
	int i;

	if (!gpio_is_valid(ts->int_gpio)) {
		msleep(timeout_ms / 10 + 20);
		return 0;
	}
	for (i = 0; i < timeout_ms; i++) {
		if (!gpio_get_value(ts->int_gpio))
			return 0;
		usleep_range(1000, 1500);
	}
	return -ETIMEDOUT;
}

static int elan_cmd(struct elan_a3a40 *ts, const u8 *cmd, int clen,
		    u8 *resp, int rlen)
{
	int rc = i2c_master_send(ts->client, cmd, clen);

	if (rc != clen)
		return rc < 0 ? rc : -EIO;
	if (elan_wait_int(ts, 500))
		return -ETIMEDOUT;
	rc = i2c_master_recv(ts->client, resp, rlen);
	return rc == rlen ? 0 : (rc < 0 ? rc : -EIO);
}

static void elan_hw_reset(struct elan_a3a40 *ts)
{
	if (!gpio_is_valid(ts->rst_gpio))
		return;
	gpio_direction_output(ts->rst_gpio, 1);
	usleep_range(10000, 11000);
	gpio_direction_output(ts->rst_gpio, 0);
	usleep_range(10000, 11000);
	gpio_direction_output(ts->rst_gpio, 1);
}

static int elan_initialize(struct elan_a3a40 *ts)
{
	struct device *dev = &ts->client->dev;
	static const u8 cmd_fw[] = { CMD_R_PKT, 0x00, 0x00, 0x01 };
	static const u8 cmd_id[] = { CMD_R_PKT, 0xf0, 0x00, 0x01 };
	static const u8 cmd_xr[] = { CMD_R_PKT, 0x60, 0x00, 0x00 };
	static const u8 cmd_yr[] = { CMD_R_PKT, 0x63, 0x00, 0x00 };
	u8 buf[8] = { 0 };
	int rc;

	elan_hw_reset(ts);
	msleep(20);
	rc = elan_wait_int(ts, 1000);
	rc = i2c_master_recv(ts->client, buf, 8);
	dev_info(dev, "hello %*ph (rc %d)\n", 8, buf, rc);
	if (rc < 0)
		return rc;
	if (buf[0] == 0x55 && buf[1] == 0x55 && buf[2] == 0x80 && buf[3] == 0x80) {
		dev_err(dev, "controller is in recovery (IAP) mode, not touching it\n");
		return -ENODEV;
	}
	/* calibration packet 55 55 55 55 / 66 66 66 66 may follow */
	if (!elan_wait_int(ts, 400)) {
		rc = i2c_master_recv(ts->client, buf, 8);
		dev_info(dev, "calib %*ph\n", 8, buf);
	}

	if (!elan_cmd(ts, cmd_fw, 4, buf, 4))
		dev_info(dev, "fw version 0x%02x%02x\n",
			 ((buf[1] & 0x0f) << 4) | (buf[2] >> 4),
			 ((buf[2] & 0x0f) << 4) | (buf[3] >> 4));
	if (!elan_cmd(ts, cmd_id, 4, buf, 4))
		dev_info(dev, "fw id 0x%02x%02x\n",
			 ((buf[1] & 0x0f) << 4) | (buf[2] >> 4),
			 ((buf[2] & 0x0f) << 4) | (buf[3] >> 4));

	/* defaults from the stock Acer kernel log */
	ts->x_res = 2048;
	ts->y_res = 3264;
	if (!elan_cmd(ts, cmd_xr, 4, buf, 4) && buf[0] == CMD_S_PKT) {
		u16 v = ((buf[3] & 0xf0) << 4) | buf[2];

		dev_info(dev, "x res resp %*ph -> %u\n", 4, buf, v);
		if (v > 256 && v < 8192)
			ts->x_res = v;
	}
	if (!elan_cmd(ts, cmd_yr, 4, buf, 4) && buf[0] == CMD_S_PKT) {
		u16 v = ((buf[3] & 0xf0) << 4) | buf[2];

		dev_info(dev, "y res resp %*ph -> %u\n", 4, buf, v);
		if (v > 256 && v < 8192)
			ts->y_res = v;
	}
	dev_info(dev, "raw range %ux%u, swap_xy %d invert_x %d invert_y %d\n",
		 ts->x_res, ts->y_res, swap_xy, invert_x, invert_y);
	return 0;
}

static void elan_report(struct elan_a3a40 *ts, const u8 *buf)
{
	struct input_dev *in = ts->input;
	int fingers, idx, i;
	u16 fbits;

	switch (buf[0]) {
	case TEN_FINGERS_PKT:
		fingers = 10;
		fbits = ((buf[2] & 0x30) << 4) | buf[1];
		idx = 3;
		break;
	case FIVE_FINGERS_PKT:
	case MTK_FINGERS_PKT:
		fingers = 5;
		fbits = buf[1] >> 3;
		idx = 2;
		break;
	case TWO_FINGERS_PKT:
		fingers = 2;
		fbits = buf[7] & 0x03;
		idx = 1;
		break;
	default:
		dev_dbg(&ts->client->dev, "packet %*ph\n", 8, buf);
		return;
	}

	for (i = 0; i < fingers; i++, idx += 3, fbits >>= 1) {
		bool active = fbits & 1;
		u16 rx, ry, x, y;

		input_mt_slot(in, i);
		input_mt_report_slot_state(in, MT_TOOL_FINGER, active);
		if (!active)
			continue;
		rx = ((buf[idx] & 0xf0) << 4) | buf[idx + 1];
		ry = ((buf[idx] & 0x0f) << 8) | buf[idx + 2];
		if (swap_xy) {
			x = ry;
			y = rx;
		} else {
			x = rx;
			y = ry;
		}
		if (invert_x)
			x = ts->x_max > x ? ts->x_max - x : 0;
		if (invert_y)
			y = ts->y_max > y ? ts->y_max - y : 0;
		input_report_abs(in, ABS_MT_POSITION_X, x);
		input_report_abs(in, ABS_MT_POSITION_Y, y);
		input_report_abs(in, ABS_MT_TOUCH_MAJOR, 100);
		input_report_abs(in, ABS_MT_PRESSURE, 100);
	}
	input_mt_sync_frame(in);
	input_sync(in);
}

static irqreturn_t elan_irq(int irq, void *data)
{
	struct elan_a3a40 *ts = data;
	u8 buf[ELAN_PACKET_SIZE];
	int rc;

	rc = i2c_master_recv(ts->client, buf, sizeof(buf));
	if (rc != sizeof(buf)) {
		dev_err(&ts->client->dev, "read packet: %d\n", rc);
		return IRQ_HANDLED;
	}
	if (debug_packets > 0) {
		debug_packets--;
		dev_info(&ts->client->dev, "pkt %*ph\n", 12, buf);
	}
	elan_report(ts, buf);
	return IRQ_HANDLED;
}

static int elan_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct device_node *np = dev->of_node;
	struct elan_a3a40 *ts;
	int rc, irq;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->client = client;
	i2c_set_clientdata(client, ts);

	ts->int_gpio = of_get_named_gpio(np, "int-gpio", 0);
	ts->rst_gpio = of_get_named_gpio(np, "rst-gpio", 0);
	dev_info(dev, "int-gpio %d rst-gpio %d irq %d\n",
		 ts->int_gpio, ts->rst_gpio, client->irq);

	ts->vdd = devm_regulator_get(dev, "vtouch");
	if (IS_ERR(ts->vdd)) {
		rc = PTR_ERR(ts->vdd);
		if (rc == -EPROBE_DEFER)
			return rc;
		dev_warn(dev, "no vtouch supply (%d)\n", rc);
		ts->vdd = NULL;
	} else {
		rc = regulator_set_voltage(ts->vdd, 2800000, 2800000);
		if (rc)
			dev_warn(dev, "set vtouch 2.8V: %d\n", rc);
		rc = regulator_enable(ts->vdd);
		if (rc) {
			dev_err(dev, "enable vtouch: %d\n", rc);
			return rc;
		}
		msleep(20);
	}

	if (gpio_is_valid(ts->rst_gpio)) {
		rc = devm_gpio_request(dev, ts->rst_gpio, "elan-rst");
		if (rc)
			dev_warn(dev, "request rst gpio: %d\n", rc);
	}
	if (gpio_is_valid(ts->int_gpio)) {
		rc = devm_gpio_request(dev, ts->int_gpio, "elan-int");
		if (rc)
			dev_warn(dev, "request int gpio: %d\n", rc);
		gpio_direction_input(ts->int_gpio);
	}

	rc = elan_initialize(ts);
	if (rc)
		goto err_power;

	ts->x_max = swap_xy ? ts->y_res : ts->x_res;
	ts->y_max = swap_xy ? ts->x_res : ts->y_res;

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input) {
		rc = -ENOMEM;
		goto err_power;
	}
	ts->input->name = "elan-touchscreen";
	ts->input->id.bustype = BUS_I2C;
	ts->input->dev.parent = dev;
	__set_bit(INPUT_PROP_DIRECT, ts->input->propbit);
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, ts->x_max, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, ts->y_max, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	rc = input_mt_init_slots(ts->input, ELAN_MAX_FINGERS,
				 INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (rc)
		goto err_power;
	rc = input_register_device(ts->input);
	if (rc)
		goto err_power;

	irq = client->irq;
	if (irq <= 0 && gpio_is_valid(ts->int_gpio))
		irq = gpio_to_irq(ts->int_gpio);
	rc = devm_request_threaded_irq(dev, irq, NULL, elan_irq,
				       IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
				       "elan_a3a40", ts);
	if (rc) {
		dev_err(dev, "request irq %d: %d\n", irq, rc);
		goto err_power;
	}
	dev_info(dev, "ready, irq %d, range %ux%u\n", irq, ts->x_max, ts->y_max);
	return 0;

err_power:
	if (ts->vdd)
		regulator_disable(ts->vdd);
	return rc;
}

static int elan_remove(struct i2c_client *client)
{
	struct elan_a3a40 *ts = i2c_get_clientdata(client);

	if (ts->vdd)
		regulator_disable(ts->vdd);
	return 0;
}

static const struct i2c_device_id elan_id[] = {
	{ "cap_touch", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, elan_id);

static const struct of_device_id elan_of_match[] = {
	{ .compatible = "mediatek,cap_touch" },
	{ }
};
MODULE_DEVICE_TABLE(of, elan_of_match);

static struct i2c_driver elan_driver = {
	.driver = {
		.name = "elan_a3a40",
		.owner = THIS_MODULE,
		.of_match_table = elan_of_match,
	},
	.probe = elan_probe,
	.remove = elan_remove,
	.id_table = elan_id,
};
module_i2c_driver(elan_driver);

MODULE_DESCRIPTION("Elan eKTH3260 touchscreen (Acer A3-A40)");
MODULE_LICENSE("GPL");
