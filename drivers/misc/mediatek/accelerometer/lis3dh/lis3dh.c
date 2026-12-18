/*
 * ST LIS3DH accelerometer for the MediaTek accelerometer framework (accel.c),
 * written for the Acer Iconia Tab 10 A3-A40 (I2C bus 2, address 0x19).
 *
 * Board data come from the DT node "mediatek,lis3dh" (cust_accel: direction,
 * firlen...); the I2C device is the "mediatek,gsensor" node on the I2C bus.
 * Data are read in high-resolution mode, +/-2 g (1 mg/digit), and reported in
 * mm/s^2 (vender_div 1000), as the other drivers of this framework do.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2.
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/delay.h>
#include <linux/platform_device.h>
#include <linux/compat.h>
#include <linux/mutex.h>
#include <cust_acc.h>
#include <accel.h>
#include <hwmsensor.h>
#include <hwmsen_dev.h>
#include <sensors_io.h>
#include <hwmsen_helper.h>

#define LIS3DH_DEV_NAME		"LIS3DH"

#define LIS3DH_WHO_AM_I		0x0f
#define LIS3DH_WHO_AM_I_VAL	0x33
#define LIS3DH_CTRL_REG1	0x20
#define LIS3DH_CTRL_REG4	0x23
#define LIS3DH_OUT_X_L		0x28
#define LIS3DH_AUTO_INC		0x80

#define CTRL1_XYZ_EN		0x07
#define CTRL4_BDU_HR_2G		0x88	/* block data update, high resolution, +/-2 g */

#define AXES			3

struct lis3dh_data {
	struct i2c_client *client;
	struct acc_hw *hw;
	struct hwmsen_convert cvt;
	int cali[AXES];		/* software offsets, mm/s^2, in the reported frame */
	bool enabled;
	u8 odr;			/* CTRL_REG1[7:4] when enabled */
};

static struct acc_hw accel_cust;
static struct acc_hw *hw = &accel_cust;
static struct lis3dh_data *lis_obj;
static DEFINE_MUTEX(lis_mutex);
static int lis_init_flag = -1;

static int lis3dh_local_init(void);
static int lis3dh_remove(void);

static struct acc_init_info lis3dh_init_info = {
	.name = "lis3dh",
	.init = lis3dh_local_init,
	.uninit = lis3dh_remove,
};

static int lis3dh_write(struct i2c_client *c, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(c, reg, val);
}

static int lis3dh_set_power(struct lis3dh_data *obj, bool on)
{
	int err = lis3dh_write(obj->client, LIS3DH_CTRL_REG1,
			       on ? (obj->odr << 4) | CTRL1_XYZ_EN : 0x00);

	if (!err)
		obj->enabled = on;
	return err;
}

/* raw accelerations of the chip axes, in mg */
static int lis3dh_read_raw(struct lis3dh_data *obj, int raw[AXES])
{
	u8 buf[6];
	int err, i;

	err = i2c_smbus_read_i2c_block_data(obj->client,
					    LIS3DH_OUT_X_L | LIS3DH_AUTO_INC,
					    sizeof(buf), buf);
	if (err != sizeof(buf))
		return err < 0 ? err : -EIO;
	for (i = 0; i < AXES; i++)
		raw[i] = (s16)(buf[2 * i] | (buf[2 * i + 1] << 8)) >> 4;
	return 0;
}

/* accelerations in the device frame, mm/s^2, calibrated */
static int lis3dh_read_acc(struct lis3dh_data *obj, int acc[AXES])
{
	int raw[AXES], err, i;

	err = lis3dh_read_raw(obj, raw);
	if (err)
		return err;
	for (i = 0; i < AXES; i++)
		acc[obj->cvt.map[i]] = obj->cvt.sign[i] * raw[i] * GRAVITY_EARTH_1000 / 1000;
	for (i = 0; i < AXES; i++)
		acc[i] += obj->cali[i];
	return 0;
}

static int lis3dh_init_client(struct lis3dh_data *obj)
{
	int id = i2c_smbus_read_byte_data(obj->client, LIS3DH_WHO_AM_I);

	if (id != LIS3DH_WHO_AM_I_VAL) {
		pr_err("[lis3dh] WHO_AM_I 0x%x, expected 0x%x\n", id, LIS3DH_WHO_AM_I_VAL);
		return -ENODEV;
	}
	obj->odr = 5;	/* 100 Hz */
	if (lis3dh_write(obj->client, LIS3DH_CTRL_REG4, CTRL4_BDU_HR_2G))
		return -EIO;
	return lis3dh_set_power(obj, false);
}

/* ---- framework control / data path ---- */

static int lis3dh_open_report_data(int open)
{
	return 0;
}

static int lis3dh_enable_nodata(int en)
{
	int err;

	if (!lis_obj)
		return -ENODEV;
	mutex_lock(&lis_mutex);
	err = lis3dh_set_power(lis_obj, en);
	mutex_unlock(&lis_mutex);
	return err;
}

static int lis3dh_set_delay(u64 ns)
{
	int ms = (int)div_u64(ns, 1000000);
	u8 odr;
	int err = 0;

	if (!lis_obj)
		return -ENODEV;
	if (ms <= 5)
		odr = 6;	/* 200 Hz */
	else if (ms <= 10)
		odr = 5;	/* 100 Hz */
	else if (ms <= 20)
		odr = 4;	/* 50 Hz */
	else if (ms <= 40)
		odr = 3;	/* 25 Hz */
	else
		odr = 2;	/* 10 Hz */

	mutex_lock(&lis_mutex);
	lis_obj->odr = odr;
	if (lis_obj->enabled)
		err = lis3dh_set_power(lis_obj, true);
	mutex_unlock(&lis_mutex);
	return err;
}

static int lis3dh_get_data(int *x, int *y, int *z, int *status)
{
	int acc[AXES], err;

	if (!lis_obj)
		return -ENODEV;
	mutex_lock(&lis_mutex);
	err = lis3dh_read_acc(lis_obj, acc);
	mutex_unlock(&lis_mutex);
	if (err)
		return err;
	*x = acc[0];
	*y = acc[1];
	*z = acc[2];
	*status = SENSOR_STATUS_ACCURACY_MEDIUM;
	return 0;
}

/* ---- /dev/gsensor (calibration and factory tools) ---- */

static int lis3dh_open(struct inode *inode, struct file *file)
{
	return lis_obj ? nonseekable_open(inode, file) : -ENODEV;
}

static int lis3dh_release(struct inode *inode, struct file *file)
{
	return 0;
}

static long lis3dh_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *data = (void __user *)arg;
	struct SENSOR_DATA sd;
	char str[64];
	int acc[AXES], err = 0;

	mutex_lock(&lis_mutex);
	switch (cmd) {
	case GSENSOR_IOCTL_INIT:
		err = lis3dh_set_power(lis_obj, true);
		break;
	case GSENSOR_IOCTL_READ_CHIPINFO:
		strlcpy(str, "LIS3DH Chip", sizeof(str));
		if (copy_to_user(data, str, strlen(str) + 1))
			err = -EFAULT;
		break;
	case GSENSOR_IOCTL_READ_SENSORDATA:
	case GSENSOR_IOCTL_READ_RAW_DATA:
		if (!lis_obj->enabled)
			lis3dh_set_power(lis_obj, true);
		err = lis3dh_read_acc(lis_obj, acc);
		if (err)
			break;
		snprintf(str, sizeof(str), "%04x %04x %04x", acc[0], acc[1], acc[2]);
		if (copy_to_user(data, str, strlen(str) + 1))
			err = -EFAULT;
		break;
	case GSENSOR_IOCTL_SET_CALI:
		if (copy_from_user(&sd, data, sizeof(sd))) {
			err = -EFAULT;
			break;
		}
		lis_obj->cali[0] = sd.x;
		lis_obj->cali[1] = sd.y;
		lis_obj->cali[2] = sd.z;
		break;
	case GSENSOR_IOCTL_CLR_CALI:
		memset(lis_obj->cali, 0, sizeof(lis_obj->cali));
		break;
	case GSENSOR_IOCTL_GET_CALI:
		sd.x = lis_obj->cali[0];
		sd.y = lis_obj->cali[1];
		sd.z = lis_obj->cali[2];
		if (copy_to_user(data, &sd, sizeof(sd)))
			err = -EFAULT;
		break;
	default:
		err = -ENOIOCTLCMD;
	}
	mutex_unlock(&lis_mutex);
	return err;
}

#ifdef CONFIG_COMPAT
static long lis3dh_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	/* same numbers and layouts for the commands handled here */
	return lis3dh_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct file_operations lis3dh_fops = {
	.owner = THIS_MODULE,
	.open = lis3dh_open,
	.release = lis3dh_release,
	.unlocked_ioctl = lis3dh_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = lis3dh_compat_ioctl,
#endif
};

static struct miscdevice lis3dh_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "gsensor",
	.fops = &lis3dh_fops,
};

/* ---- I2C driver ---- */

static int lis3dh_i2c_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct lis3dh_data *obj;
	struct acc_control_path ctl = { 0 };
	struct acc_data_path data = { 0 };
	int err;

	obj = devm_kzalloc(&client->dev, sizeof(*obj), GFP_KERNEL);
	if (!obj)
		return -ENOMEM;
	obj->client = client;
	obj->hw = hw;
	err = hwmsen_get_convert(hw->direction, &obj->cvt);
	if (err) {
		dev_err(&client->dev, "invalid direction %d\n", hw->direction);
		return err;
	}
	i2c_set_clientdata(client, obj);

	err = lis3dh_init_client(obj);
	if (err)
		return err;
	lis_obj = obj;

	err = misc_register(&lis3dh_misc);
	if (err)
		goto err_obj;

	ctl.open_report_data = lis3dh_open_report_data;
	ctl.enable_nodata = lis3dh_enable_nodata;
	ctl.set_delay = lis3dh_set_delay;
	ctl.is_report_input_direct = false;
	ctl.is_support_batch = false;
	err = acc_register_control_path(&ctl);
	if (err)
		goto err_misc;

	data.get_data = lis3dh_get_data;
	data.vender_div = 1000;
	err = acc_register_data_path(&data);
	if (err)
		goto err_misc;

	err = batch_register_support_info(ID_ACCELEROMETER, false, 102, 0);
	if (err)
		goto err_misc;

	lis_init_flag = 0;
	dev_info(&client->dev, "LIS3DH ready, direction %d\n", hw->direction);
	return 0;

err_misc:
	misc_deregister(&lis3dh_misc);
err_obj:
	lis_obj = NULL;
	dev_err(&client->dev, "probe failed: %d\n", err);
	return err;
}

static int lis3dh_i2c_remove(struct i2c_client *client)
{
	misc_deregister(&lis3dh_misc);
	lis_obj = NULL;
	return 0;
}

static int lis3dh_suspend(struct device *dev)
{
	struct lis3dh_data *obj = i2c_get_clientdata(to_i2c_client(dev));

	mutex_lock(&lis_mutex);
	lis3dh_write(obj->client, LIS3DH_CTRL_REG1, 0x00);
	mutex_unlock(&lis_mutex);
	return 0;
}

static int lis3dh_resume(struct device *dev)
{
	struct lis3dh_data *obj = i2c_get_clientdata(to_i2c_client(dev));

	mutex_lock(&lis_mutex);
	lis3dh_write(obj->client, LIS3DH_CTRL_REG4, CTRL4_BDU_HR_2G);
	if (obj->enabled)
		lis3dh_set_power(obj, true);
	mutex_unlock(&lis_mutex);
	return 0;
}

static SIMPLE_DEV_PM_OPS(lis3dh_pm_ops, lis3dh_suspend, lis3dh_resume);

static const struct i2c_device_id lis3dh_i2c_id[] = {
	{ LIS3DH_DEV_NAME, 0 },
	{ }
};

static const struct of_device_id lis3dh_of_match[] = {
	{ .compatible = "mediatek,gsensor" },	/* Acer A3-A40: i2c2 gsensor@19 */
	{ .compatible = "st,lis3dh" },
	{ }
};

static struct i2c_driver lis3dh_i2c_driver = {
	.driver = {
		.name = LIS3DH_DEV_NAME,
		.of_match_table = lis3dh_of_match,
		.pm = &lis3dh_pm_ops,
	},
	.probe = lis3dh_i2c_probe,
	.remove = lis3dh_i2c_remove,
	.id_table = lis3dh_i2c_id,
};

/* ---- framework hooks ---- */

static int lis3dh_local_init(void)
{
	if (i2c_add_driver(&lis3dh_i2c_driver)) {
		pr_err("[lis3dh] add i2c driver failed\n");
		return -1;
	}
	if (lis_init_flag == -1) {
		i2c_del_driver(&lis3dh_i2c_driver);
		return -1;
	}
	return 0;
}

static int lis3dh_remove(void)
{
	i2c_del_driver(&lis3dh_i2c_driver);
	return 0;
}

static int __init lis3dh_init(void)
{
	hw = get_accel_dts_func("mediatek,lis3dh", hw);
	if (!hw) {
		pr_err("[lis3dh] no mediatek,lis3dh DT node\n");
		return -ENODEV;
	}
	acc_driver_add(&lis3dh_init_info);
	return 0;
}

module_init(lis3dh_init);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("LIS3DH accelerometer for the MediaTek sensor framework (Acer A3-A40)");
