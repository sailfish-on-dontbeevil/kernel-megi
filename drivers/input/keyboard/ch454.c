// SPDX-License-Identifier: GPL-2.0-only
//
// Copyright (C) 2026 Ondřej Jirman <megi@xff.cz>

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/types.h>
#include <linux/input/sparse-keymap.h>
#include <linux/leds.h>
#include <linux/bitmap.h>

#define CH454_KEY(value, scancode) \
	{ KE_KEY, scancode, { value } },

/* Segment addressing clear/set */
#define OP_SEG_CLR          (0x4280)  /* 0100 0010 10XX XXXX */
#define OP_SEG_SET          (0x42c0)  /* 0100 0010 11XX XXXX */

/* Cip reset */
#define OP_CHIP_RESET       (0x4401)  /* 0100 0100 0000 0001 */
#define OP_SLEEP            (0x4402)  /* 0100 0100 0000 0010 */
#define OP_SET_AUX_PARAMS   (0x44a0)  /* 0100 0100 1010 000X */
#define OP_CUSTOM_BCD       (0x4680)  /* 0100 0110 1XXX XXXX */
#define OP_SET_SYS_PARAMS   (0x4800)  /* 0100 1000 XX0X X0XX */
#define OP_SET_DISP_PARAMS  (0x4a00)  /* 0100 1010 MLLL IIII */
#define OP_SET_FLASH_CTL    (0x4c00)  /* 0100 1010 XXXX XXXX */

/* Digit data registers (low byte) */
#define OP_LOAD_DATA0_L     (0x5000)  /* 0101 0000 XXXX XXXX */
#define OP_LOAD_DATA1_L     (0x5200)  /* 0101 0010 XXXX XXXX */
#define OP_LOAD_DATA2_L     (0x5400)  /* 0101 0100 XXXX XXXX */
#define OP_LOAD_DATA3_L     (0x5600)  /* 0101 0110 XXXX XXXX */
#define OP_LOAD_DATA4_L     (0x5800)  /* 0101 1000 XXXX XXXX */
#define OP_LOAD_DATA5_L     (0x5a00)  /* 0101 1010 XXXX XXXX */
#define OP_LOAD_DATA6_L     (0x5c00)  /* 0101 1100 XXXX XXXX */
#define OP_LOAD_DATA7_L     (0x5e00)  /* 0101 1110 XXXX XXXX */

#define OP_LOAD_DATA_L(n)   (0x5000 | ((n) << 9))

/* Digit data registers (high byte) */
#define OP_LOAD_DATA0_H     (0x6000)  /* 0110 0000 XXXX XXXX */
#define OP_LOAD_DATA1_H     (0x6200)  /* 0110 0010 XXXX XXXX */
#define OP_LOAD_DATA2_H     (0x6400)  /* 0110 0100 XXXX XXXX */
#define OP_LOAD_DATA3_H     (0x6600)  /* 0110 0110 XXXX XXXX */
#define OP_LOAD_DATA4_H     (0x6800)  /* 0110 1000 XXXX XXXX */
#define OP_LOAD_DATA5_H     (0x6a00)  /* 0110 1010 XXXX XXXX */
#define OP_LOAD_DATA6_H     (0x6c00)  /* 0110 1100 XXXX XXXX */
#define OP_LOAD_DATA7_H     (0x6e00)  /* 0110 1110 XXXX XXXX */

#define OP_LOAD_DATA_H(n)   (0x6000 | ((n) << 9))

/* Read back */
#define OP_READ_SEG         (0x4300)  /* 0100 0011 XXXX XXXX */
#define OP_READ_XSEG        (0x4500)  /* 0100 0101 XXXX XXXX */
#define OP_READ_BCD         (0x4700)  /* 0100 0111 0XXX XXXX */
#define OP_READ_SYS_PARAM   (0x4900)  /* 0100 1001 XX0X 0XXX */
#define OP_READ_DISP_PARAM  (0x4b00)  /* 0100 1011 MLLL IIII */
#define OP_READ_FLASH_CTL   (0x4d00)  /* 0100 1101 XXXX XXXX */
#define OP_READ_KEY         (0x4f00)  /* 0100 1111 XXXX XXXX */

#define OP_READ_DATA0_L     (0x5100)  /* 0101 0001 XXXX XXXX */
#define OP_READ_DATA1_L     (0x5300)  /* 0101 0011 XXXX XXXX */
#define OP_READ_DATA2_L     (0x5500)  /* 0101 0101 XXXX XXXX */
#define OP_READ_DATA3_L     (0x5700)  /* 0101 0111 XXXX XXXX */
#define OP_READ_DATA4_L     (0x5900)  /* 0101 1001 XXXX XXXX */
#define OP_READ_DATA5_L     (0x5b00)  /* 0101 1011 XXXX XXXX */
#define OP_READ_DATA6_L     (0x5d00)  /* 0101 1101 XXXX XXXX */
#define OP_READ_DATA7_L     (0x5f00)  /* 0101 1111 XXXX XXXX */

#define OP_READ_DATA_H(n)   (0x5100 | ((n) << 9))

#define OP_MASK_SET_BIT_ADDR    GENMASK(4,0)

#define OP_MASK_AUX_LMTC        GENMASK(0,0)

#define OP_MASK_SYS_XGPO        GENMASK(7,7)
#define OP_MASK_SYS_XSOE        GENMASK(6,6)
#define OP_MASK_SYS_SSPD        GENMASK(4,4)
#define OP_MASK_SYS_DPLR        GENMASK(3,3)
#define OP_MASK_SYS_KEYB        GENMASK(1,1)
#define OP_MASK_SYS_DISP        GENMASK(0,0)

#define OP_MASK_DISP_MODE       GENMASK(7,7)
#define OP_MASK_DISP_LIMIT      GENMASK(6,4)
#define OP_MASK_DISP_INTENSITY  GENMASK(3,0)

#define OP_MASK_KEY_DIG         GENMASK(2,0)
#define OP_MASK_KEY_SEG         GENMASK(5,3)
#define OP_MASK_KEY_PRESS       GENMASK(6,6)

/* indexes translate to DIG data register bits as folows:
 *
 * for idx < 32:  DIG_DATA<idx/8>_LO       bit<idx%8>
 * fir idx >= 32: DIG_DATA<(idx-32)/8>_HI  bit<idx%8>
 */
struct ch454_led_entry {
	const char* name;
	const char* color;
	u8 index;
};

struct ch454_device_info {
	u16 init[8]; // up to 7 init ops for init sequence (ends with 0)
	const struct key_entry *keymap;
	const struct ch454_led_entry *ledmap;
};

struct ch454 {
	struct input_dev *input;
	const struct ch454_device_info *dev_info;
	u8 last_key;
	u8 led_status[16];
};

static int ch454_update(struct i2c_client *client, u16 op)
{
	u8 buf = op & 0xff;

	struct i2c_msg msg = {
		.addr = (op >> 9) & 0xff,
		.len = 1,
		.buf = &buf,
	};

	return i2c_transfer(client->adapter, &msg, 1);
}

static int ch454_read(struct i2c_client *client, u16 op, u8 *out)
{
	struct i2c_msg msg = {
		.addr = (op >> 9) & 0xff,
		.flags = I2C_M_RD,
		.len = 1,
		.buf = out,
	};

	return i2c_transfer(client->adapter, &msg, 1);
}

static void ch454_poll(struct input_dev *input)
{
	struct i2c_client *client = input_get_drvdata(input);
	struct ch454 *ch = i2c_get_clientdata(client);
	u8 scancode;
	int ret;

	ret = ch454_read(client, OP_READ_KEY, &scancode);
	if (ret < 0) {
		dev_err(&client->dev, "Failed to read scan code\n");
		return;
	}

	if (scancode == ch->last_key)
		return;

	ch->last_key = scancode;

	sparse_keymap_report_event(input, scancode & 0x3f, !!(scancode & 0x40), false);
}

/*
static int ch454_open(struct input_dev *input)
{
	struct i2c_client *client = input_get_drvdata(input);
	int error;

	error = ch454_set_scan(client, true);
	if (error)
		return error;

	return 0;
}

static void ch454_close(struct input_dev *input)
{
	struct i2c_client *client = input_get_drvdata(input);

	ch454_set_scan(client, false);
}
  */

struct ch454_led {
	struct led_classdev cdev;
	u8 index;
};

static int ch454_led_brightness_set_blocking(struct led_classdev *cdev,
					     enum led_brightness br)
{
	struct ch454_led *led = container_of(cdev, struct ch454_led, cdev);
	struct ch454 *ch = dev_get_drvdata(cdev->dev->parent);
	struct i2c_client *client = input_get_drvdata(ch->input);
	u16 op;

	if (br != LED_OFF)
		ch->led_status[led->index / 8] |= BIT(led->index % 8);
	else
		ch->led_status[led->index / 8] &= ~BIT(led->index % 8);

	if (led->index < 64) {
		op = OP_LOAD_DATA_L(led->index / 8) | ch->led_status[led->index / 8];
	} else {
		op = OP_LOAD_DATA_H((led->index - 64) / 8) | ch->led_status[led->index / 8];
	}

	return ch454_update(client, op);
}

static int ch454_init_leds(struct ch454* ch)
{
	struct i2c_client *client = input_get_drvdata(ch->input);
	struct device *dev = &client->dev;
	struct ch454_led *leds = NULL;
	const struct ch454_led_entry *e;
	int n_leds = 0;
	int ret;

	for (e = ch->dev_info->ledmap; e && e->name; e++)
		n_leds++;

	if (n_leds == 0)
		return 0;

	// clear LED status
	for (unsigned i = 0; i < 8; i++) {
		ch454_update(client, OP_LOAD_DATA_L(i));
		ch454_update(client, OP_LOAD_DATA_H(i));
	}

	leds = devm_kzalloc(dev, sizeof(*leds) * n_leds, GFP_KERNEL);
	if (!leds)
		return -ENOMEM;

	for (e = ch->dev_info->ledmap; e->name; e++) {
		char name[100];

		snprintf(name, sizeof name, "%s:%s", e->color, e->name);

		leds->index = e->index;

		leds->cdev.name = name;
		leds->cdev.brightness_set_blocking = ch454_led_brightness_set_blocking;
		leds->cdev.max_brightness = LED_ON;

		ret = devm_led_classdev_register(&client->dev, &leds->cdev);
		if (ret)
			return dev_err_probe(&client->dev, ret, "Failed to register LED '%s'\n", e->name);

		leds++;
	}

	return 0;
}

static int ch454_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ch454 *ch;
	int ret;

	ch = devm_kzalloc(dev, sizeof(*ch), GFP_KERNEL);
	if (!ch)
		return -ENOMEM;

	i2c_set_clientdata(client, ch);
	ch->dev_info = i2c_get_match_data(client);

	ch->input = devm_input_allocate_device(dev);
	if (!ch->input)
		return -ENOMEM;

	input_set_drvdata(ch->input, client);

	ch->input->name = "UC924 Keypad";
	ch->input->phys = "ch454/input0";
	ch->input->id.bustype = BUS_I2C;
	/*
	ch->input->open = ch454_open;
	ch->input->close = ch454_close;
          */

	const u16 *init = ch->dev_info->init;
	for (int i = 0; i < 8 && init[i]; i++) {
		ret = ch454_update(client, init[i]);
		if (ret < 0)
			return dev_err_probe(dev, ret, "Failed to initialize CH434\n");
	}

	ret = ch454_init_leds(ch);
	if (ret)
		return ret;

	ret = sparse_keymap_setup(ch->input, ch->dev_info->keymap, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to build keymap\n");

	ret = input_setup_polling(ch->input, ch454_poll);
	if (ret)
		return dev_err_probe(dev, ret, "Unable to set up polling\n");

	input_set_poll_interval(ch->input, 100);

	ret = input_register_device(ch->input);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register input\n");

	return 0;
}

static const struct key_entry uc924_keymap[] = {
	/* left LCD column */
	CH454_KEY(KEY_F1, 0x37)
	CH454_KEY(KEY_F2, 0x27)
	CH454_KEY(KEY_F3, 0x36)
	CH454_KEY(KEY_F4, 0x2e)

	/* right LCD column */
	CH454_KEY(KEY_F5, 0x2a)
	CH454_KEY(KEY_F6, 0x22)
	CH454_KEY(KEY_F7, 0x33)
	CH454_KEY(KEY_F8, 0x2b)

	/* bottom LCD row */
	CH454_KEY(KEY_F9, 0x26)
	CH454_KEY(KEY_F10, 0x2d)
	CH454_KEY(KEY_F11, 0x35)
	CH454_KEY(KEY_F12, 0x34)

	/* circular controls */
	CH454_KEY(KEY_UP, 0x2c)
	CH454_KEY(KEY_DOWN, 0x1c)
	CH454_KEY(KEY_LEFT, 0x1d)
	CH454_KEY(KEY_RIGHT, 0x1b)
	CH454_KEY(KEY_ENTER, 0x24)
	CH454_KEY(KEY_ESC, 0x14)

	/* keypad */
	CH454_KEY(KEY_NUMERIC_1, 0x1e)
	CH454_KEY(KEY_NUMERIC_2, 0x25)
	CH454_KEY(KEY_NUMERIC_3, 0x23)
	CH454_KEY(KEY_NUMERIC_4, 0x16)
	CH454_KEY(KEY_NUMERIC_5, 0x15)
	CH454_KEY(KEY_NUMERIC_6, 0x13)
	CH454_KEY(KEY_NUMERIC_7, 0x0e)
	CH454_KEY(KEY_NUMERIC_8, 0x0d)
	CH454_KEY(KEY_NUMERIC_9, 0x0b)
	CH454_KEY(KEY_NUMERIC_STAR, 0x06)
	CH454_KEY(KEY_NUMERIC_0, 0x05)
	CH454_KEY(KEY_NUMERIC_POUND, 0x03)

	/* left side keys */
	CH454_KEY(KEY_ADDRESSBOOK, 0x1f)
	CH454_KEY(KEY_PAUSE, 0x17)
	CH454_KEY(KEY_FORWARD, 0x0f)
	CH454_KEY(KEY_REDO, 0x07)

	/* right side keys */
	CH454_KEY(KEY_VOICEMAIL, 0x1a)
	CH454_KEY(KEY_CONNECT, 0x12)
	CH454_KEY(KEY_MICMUTE, 0x0a)
	CH454_KEY(KEY_PHONE, 0x02)

	/* bottom volume controls */
	CH454_KEY(KEY_VOLUMEUP, 0x04)
	CH454_KEY(KEY_VOLUMEDOWN, 0x0c)
	{ KE_END }
};

static const struct ch454_led_entry uc924_leds[] = {
	{ "keypad-f1",   "red",   86 },
	{ "keypad-f1",   "green", 87 },
	{ "keypad-f2",   "red",   85 },
	{ "keypad-f2",   "green", 84 },
	{ "keypad-f3",   "red",   83 },
	{ "keypad-f3",   "green", 82 },
	{ "keypad-f4",   "red",   80 },
	{ "keypad-f4",   "green", 81 },
	{ "keypad-f5",   "red",   78 },
	{ "keypad-f5",   "green", 79 },
	{ "keypad-f6",   "red",   76 },
	{ "keypad-f6",   "green", 77 },
	{ "keypad-f7",   "red",   75 },
	{ "keypad-f7",   "green", 74 },
	{ "keypad-f8",   "red",   72 },
	{ "keypad-f8",   "green", 73 },
	{ "main", "red",   90 },
	{ "main", "green", 91 },
	{ NULL },
};

static const struct ch454_device_info uc924_data = {
	.init = {
		OP_SET_SYS_PARAMS | 0x43,
		OP_SET_DISP_PARAMS | 0x50,
		OP_SET_AUX_PARAMS,
		OP_SET_FLASH_CTL,
	},
	.keymap = uc924_keymap,
	.ledmap = uc924_leds,
};

static const struct of_device_id ch454_of_match[] = {
	{ .compatible = "htek,uc924-keypad", .data = &uc924_data },
	{ }
};
MODULE_DEVICE_TABLE(of, ch454_of_match);

static struct i2c_driver ch454_driver = {
	.probe		= ch454_probe,
	.driver		= {
		.name		= "ch454",
		.of_match_table = ch454_of_match,
	},
};
module_i2c_driver(ch454_driver);

MODULE_AUTHOR("Ondřej Jirman <megi@xff.cz>");
MODULE_DESCRIPTION("Keypad driver for devices using CH454");
MODULE_LICENSE("GPL");
