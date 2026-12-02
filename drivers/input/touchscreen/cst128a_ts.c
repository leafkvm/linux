// SPDX-License-Identifier: GPL-2.0
/*
 * Hynitron CST128A touchscreen, and the FocalTech FT3269 that replaces it
 * on newer panels with the same FT5x06-style register protocol.
 *
 * The CST128A reports up to 5 contacts, the FT3269 up to 2; the remaining
 * point slots read 0xff (event "no event") on the FT3269. A lifted contact
 * is reported once with the UP event and is no longer counted in
 * TD_STATUS, so with a non-zero count all slots have to be scanned.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <asm/unaligned.h>

#define CST128_REG_TD_STATUS	0x02	/* point count, then the point slots */
#define CST128_REG_CHIP_ID	0xa3	/* 0x64 CST128A, 0x52 FT3269 */

#define CST128_MAX_POINTS	5
#define CST128_POINT_SIZE	6	/* XH XL YH YL weight area */

/* event flag in XH[7:6] */
#define CST128_EVENT_UP		1
#define CST128_EVENT_NONE	3

struct cst128_ts {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties prop;
};

static irqreturn_t cst128_ts_isr(int irq, void *dev_id)
{
	struct cst128_ts *ts = dev_id;
	u8 buf[1 + CST128_MAX_POINTS * CST128_POINT_SIZE];
	int i, ret;

	ret = i2c_smbus_read_i2c_block_data(ts->client, CST128_REG_TD_STATUS,
					    sizeof(buf), buf);
	if (ret != sizeof(buf)) {
		dev_err_ratelimited(&ts->client->dev, "read failed: %d\n", ret);
		return IRQ_HANDLED;
	}

	/*
	 * With no contact counted, slot 0 may still hold stale bytes. Every
	 * slot not reported here is released by input_mt_sync_frame().
	 */
	for (i = 0; (buf[0] & 0x0f) && i < CST128_MAX_POINTS; i++) {
		const u8 *p = &buf[1 + i * CST128_POINT_SIZE];
		unsigned int event = p[0] >> 6;
		unsigned int id = p[2] >> 4;

		if (event == CST128_EVENT_UP || event == CST128_EVENT_NONE ||
		    id >= CST128_MAX_POINTS)
			continue;

		input_mt_slot(ts->input, id);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop,
				       get_unaligned_be16(&p[0]) & 0x0fff,
				       get_unaligned_be16(&p[2]) & 0x0fff, true);
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

static int cst128_ts_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *reset;
	struct cst128_ts *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->client = client;

	/* assert reset, then give the firmware time to boot (FT3269: ~21 ms) */
	reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "no reset gpio\n");
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(reset, 0);
	msleep(50);

	ret = i2c_smbus_read_byte_data(client, CST128_REG_CHIP_ID);
	if (ret < 0)
		return dev_err_probe(dev, ret, "no response\n");
	dev_info(dev, "chip id 0x%02x\n", ret);

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;
	ts->input->name = "CST128 TouchScreen";
	ts->input->id.bustype = BUS_I2C;

	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 239, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 319, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);

	ret = input_mt_init_slots(ts->input, CST128_MAX_POINTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	/* trigger type from the DT: falling edge, one INT pulse per frame */
	return devm_request_threaded_irq(dev, client->irq, NULL, cst128_ts_isr,
					 IRQF_ONESHOT, client->name, ts);
}

static const struct of_device_id cst128_ts_of_match[] = {
	{ .compatible = "hyn,cst128a" },
	{ }
};
MODULE_DEVICE_TABLE(of, cst128_ts_of_match);

static struct i2c_driver cst128_ts_driver = {
	.driver = {
		.name = "hyn_cst128a",
		.of_match_table = cst128_ts_of_match,
	},
	.probe_new = cst128_ts_probe,
};
module_i2c_driver(cst128_ts_driver);

MODULE_DESCRIPTION("Hynitron CST128A / FocalTech FT3269 touchscreen driver");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("LeafKVM");
