// SPDX-License-Identifier: GPL-2.0
/*
 * Himax SPI Driver
 * based on Himax hx83102j
 *
 * Copyright (C) 2019,2024 Himax Corporation.
 * Copyright (C) 2026 Pengyu Luo <mitltlatltl@gmail.com>
 */

/* TODO: DT parse: vdd_dig & avdd_analog */

#include<linux/dev_printk.h>

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/limits.h>
#include <linux/mutex.h>
#include <linux/module.h>
#include <linux/slab.h>

static bool disable_pressure = true;
module_param(disable_pressure, bool, 0444);
MODULE_PARM_DESC(disable_pressure, "Disable ABS_MT_TOUCH_MAJOR and ABS_MT_PRESSURE axes (default: true)");
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#include "himax-cascade.h"
#include "hx-algo.h"

#define HIMAX_BUS_RETRY					3
/* SPI bus read header length */
#define HIMAX_BUS_R_HLEN				3U
/* SPI bus write header length */
#define HIMAX_BUS_W_HLEN				2U
/* TP SRAM address size and data size */
#define HIMAX_REG_SZ					4U
#define HIMAX_MAX_RX					60U
/* Axis resolution in units per millimetre; see himax_input_dev_config(). */
#define HX_RES_UNITS_PER_MM				10
#define HX_RES_UNITS_PER_MM_10X				96
#define HX_SUBPX10_SIZE_X				25600U
#define HX_SUBPX10_SIZE_Y				16000U
#define HIMAX_MAX_TX					40U
#define HIMAX_HX83121A_SAFE_MODE_PASSWORD		0x9527
/* FIXME: this is for hx83120j, ~4928 for hx83121a 40 * 60 * 2 + 128 */
#define HIMAX_HX83121A_STACK_SIZE			128U
#define HIMAX_HX83121A_FULL_STACK_SZ \
(HIMAX_HX83121A_STACK_SIZE + \
(2 + HIMAX_MAX_RX * HIMAX_MAX_TX + \
HIMAX_MAX_TX + HIMAX_MAX_RX) * 2)

/* Clear 4 bytes data */
#define HIMAX_DATA_CLEAR				0x00000000
/* AHB register addresses */
#define HIMAX_AHB_ADDR_BYTE_0				0x00
#define HIMAX_AHB_ADDR_RDATA_BYTE_0			0x08
#define HIMAX_AHB_ADDR_ACCESS_DIRECTION			0x0c
#define HIMAX_AHB_ADDR_INCR4				0x0d
#define HIMAX_AHB_ADDR_CONTI				0x13
#define HIMAX_AHB_ADDR_EVENT_STACK			0x30
#define HIMAX_AHB_ADDR_PSW_LB				0x31

/* AHB register values/commands */
#define HIMAX_AHB_CMD_ACCESS_DIRECTION_READ		0x00
#define HIMAX_AHB_CMD_CONTI				0x31
#define HIMAX_AHB_CMD_INCR4				0x10
#define HIMAX_AHB_CMD_INCR4_ADD_4_BYTE			0x01
#define HIMAX_AHB_CMD_LEAVE_SAFE_MODE			0x0000

/* DSRAM flag addresses */
#define HIMAX_DSRAM_ADDR_2ND_FLASH_RELOAD		0x100072c0
#define HIMAX_DSRAM_ADDR_FLASH_RELOAD			0x10007f00
#define HIMAX_DSRAM_ADDR_SORTING_MODE_EN		0x10007f04
#define HIMAX_DSRAM_ADDR_SET_NFRAME			0x10007294

/* dsram flag data */
#define HIMAX_DSRAM_DATA_FW_RELOAD_DONE			0x000072c0
/* hx83121a-specific register/dsram flags/data */
#define HIMAX_HX83121A_DSRAM_ADDR_RAW_OUT_SEL		0x100072ec
#define HIMAX_HX83121A_FLASH_SIZE			(255 * 1024)

/* hardware register addresses */
#define HIMAX_REG_ADDR_RELOAD_STATUS			0x80050000
#define HIMAX_REG_ADDR_RELOAD_CRC32_RESULT		0x80050018
#define HIMAX_REG_ADDR_RELOAD_ADDR_FROM			0x80050020
#define HIMAX_REG_ADDR_RELOAD_ADDR_CMD_BEAT		0x80050028
#define HIMAX_REG_ADDR_CTRL_FW				0x9000005c
#define HIMAX_REG_ADDR_FW_STATUS			0x900000a8
#define HIMAX_REG_ADDR_ICID				0x900000d0

/* hardware reg data/flags */
#define HIMAX_REG_DATA_FW_STATE_RUNNING			0x05
#define HIMAX_REG_DATA_FW_STATE_SAFE_MODE		0x0c
#define HIMAX_REG_DATA_FW_RE_INIT			0x00
#define HIMAX_REG_DATA_FW_GO_SAFEMODE			0xa5
#define HIMAX_REG_DATA_FW_IN_SAFEMODE			0x87
#define HIMAX_REG_DATA_RELOAD_DONE			0x01
#define HIMAX_REG_DATA_RELOAD_PASSWORD			0x99

/* SPI CS setup time */
#define HIMAX_SPI_CS_SETUP_TIME				300
#define HIMAX_PANEL_REINIT_RETRIES			3
#define HIMAX_PANEL_REINIT_DELAY_MS			50
/* Let the panel and display pipeline settle before TDDI touch recovery. */
#define HIMAX_PANEL_ENABLE_SETTLE_MS			300
/* HIMAX SPI function select, 1st byte of any SPI command sequence */
#define HIMAX_SPI_FUNCTION_READ				0xf3
#define HIMAX_SPI_FUNCTION_WRITE			0xf2
/* TODO: f4 for huawei? */

union himax_dword_data {
	u32 dword;
	u16 word[2];
	u8 byte[4];
};

struct himax_ts_data {
	u8 *xfer_buf;
	u8 *event_buf;
	u32 spi_xfer_max_sz;
	u32 xfer_buf_sz;
	u32 event_buf_sz;
	/* lock for irq_save */
	spinlock_t irq_lock;
	struct mutex op_lock;
	bool irq_enabled;
	bool panel_prepared;
	bool panel_enabled;
	bool shutting_down;
	struct gpio_desc *gpiod_rst;
	struct device *dev;
	struct spi_device *spi;
	struct input_dev *input_dev;
	struct touchscreen_properties props;
	struct drm_panel_follower panel_follower;
	struct delayed_work panel_reinit_work;
	/* IC command mailbox and IDLE, see himax_send_command() */
	u8 cmd_slot;
	u8 idle_state;
	u8 idle_requests;
	bool ic_idle;
	unsigned long idle_at;
	/* frame checks, see himax_frame_valid() */
	bool frame_checks;
	u8 bad_frames;
	u8 check_recoveries;
	struct hx_algo *algo;
	struct dentry *dbg_dir;
};

static void himax_report_tracked_state(struct himax_ts_data *ts, bool report_on);
static int himax_disable_fw_reload(struct himax_ts_data *ts);
static void himax_idle_reset(struct himax_ts_data *ts);
static int himax_cmd_clear(struct himax_ts_data *ts);
static int himax_mcu_power_on_init(struct himax_ts_data *ts);
static int himax_mcu_check_crc(struct himax_ts_data *ts, u32 start_addr,
			       int reload_length, u32 *crc_result);

/* ts->idle_state, see himax_idle_update() */
enum himax_idle_state {
	HIMAX_IDLE_BUSY,	/* something on the panel, or IDLE is off */
	HIMAX_IDLE_WAIT,	/* quiet; ask at idle_at */
	HIMAX_IDLE_ASKED,	/* enter-IDLE sent; next step at idle_at */
	HIMAX_IDLE_ON,		/* the IC scans in IDLE */
};

static const char *const himax_idle_names[] = { "busy", "wait", "asked", "on" };

/*
 * 1st byte is the spi function select, 2nd byte is the command belong to the
 * spi function and 3rd byte is the dummy byte for IC to process the command.
 */
static int himax_spi_read(struct himax_ts_data *ts, u8 cmd, u8 *buf, u32 len)
{
	int ret = -EIO;
	int retry_cnt;
	struct spi_message msg;

	struct spi_transfer xfer = {
		.len = HIMAX_BUS_R_HLEN + len,
		.tx_buf = ts->xfer_buf,
		.rx_buf = ts->xfer_buf,
		.cs_change = 0,
	};

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);

	for (retry_cnt = 0; retry_cnt < HIMAX_BUS_RETRY; retry_cnt++) {
		/*
		 * The command header must be laid down before *every* attempt.
		 * tx_buf and rx_buf are the same buffer, so an attempt that got
		 * far enough to clock in any data has already overwritten it;
		 * retrying without rewriting it asks the IC for whatever the
		 * failed attempt happened to receive.  The data phase is
		 * re-zeroed for the same reason.
		 */
		memset(ts->xfer_buf, 0, HIMAX_BUS_R_HLEN + len);
		ts->xfer_buf[0] = HIMAX_SPI_FUNCTION_READ;
		ts->xfer_buf[1] = cmd;
		ts->xfer_buf[2] = 0x00;

		ret = spi_sync(ts->spi, &msg);
		if (ret < 0)
			dev_err(&ts->spi->dev, "spi transfer error, %d, retry: %d", ret, retry_cnt);
		else
			break;
	}

	if (ret < 0)
		return ret;

	/* Destination may alias xfer_buf when caller reuses driver buffers. */
	memmove(buf, ts->xfer_buf + HIMAX_BUS_R_HLEN, len);
	return 0;
}

/*
 * 1st byte is the spi function select and 2nd byte is the command belong to the
 * spi function. Else is the data to write.
 */
static int himax_spi_write(struct himax_ts_data *ts, u8 *tx_buf, u32 len)
{
	int ret;
	struct spi_message msg;
	struct spi_transfer xfer = {
		.tx_buf = tx_buf,
		.len = len,
		.cs_change = 0,
	};

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);

	ret = spi_sync(ts->spi, &msg);
	if (ret < 0) {
		dev_err(&ts->spi->dev, "spi transfer error, %d", ret);
		return ret;
	}

	return 0;
}

/* TODO: merge into spi_write, fix len (=len(data)) */
static int himax_write(struct himax_ts_data *ts, u8 cmd, u8 *addr, const u8 *data, u32 len)
{
	/** @len: len(data) + len(addr) */
	u8 *ptr = ts->xfer_buf;

	memset(ts->xfer_buf, 0, len + HIMAX_BUS_W_HLEN);
	ts->xfer_buf[0] = HIMAX_SPI_FUNCTION_WRITE;
	ts->xfer_buf[1] = cmd;
	ptr += HIMAX_BUS_W_HLEN;
	len += HIMAX_BUS_W_HLEN;

	if (addr) {
		memcpy(ptr, addr, 4);
		ptr += 4;
	}

	if (data)
		memcpy(ptr, data, len - (ptr - ts->xfer_buf));

	return himax_spi_write(ts, ts->xfer_buf, len);
}

/**
 * himax_mcu_set_burst_mode() - Set burst mode for MCU
 * @ts: Himax touch screen data
 * @auto_add_4_byte: Enable auto add 4 byte mode
 *
 * Set burst mode for MCU, which is used for read/write data from/to MCU.
 * HIMAX_AHB_ADDR_CONTI config the IC to take data continuously,
 * HIMAX_AHB_ADDR_INCR4 config the IC to auto increment the address by 4 byte when
 * each 4 bytes read/write.
 *
 * Return: 0 on success, negative error code on failure
 */
static int himax_mcu_set_burst_mode(struct himax_ts_data *ts, bool auto_add_4_byte)
{
	int ret;
	u8 tmp;

	tmp = HIMAX_AHB_CMD_CONTI;
	ret = himax_write(ts, HIMAX_AHB_ADDR_CONTI, NULL, &tmp, 1);
	if (ret < 0) {
		dev_err(ts->dev, "%s: write ahb_addr_conti failed\n", __func__);
		return ret;
	}

	tmp = HIMAX_AHB_CMD_INCR4;
	if (auto_add_4_byte)
		tmp |= HIMAX_AHB_CMD_INCR4_ADD_4_BYTE;

	ret = himax_write(ts, HIMAX_AHB_ADDR_INCR4, NULL, &tmp, 1);
	if (ret < 0)
		dev_err(ts->dev, "%s: write ahb_addr_incr4 failed\n", __func__);

	return ret;
}

/*
 * Read data from himax internal registers and SRAM
 *
 * We write the (SRAM)address to AHB register to tell where to read. Then set
 * the access direction to read, and read the data from AHB register.
 */
static int himax_mcu_register_read(struct himax_ts_data *ts, u32 addr, u8 *buf, u32 len)
{
	int ret;
	u8 direction_switch = HIMAX_AHB_CMD_ACCESS_DIRECTION_READ;
	union himax_dword_data target_addr;

	ret = himax_mcu_set_burst_mode(ts, len > HIMAX_REG_SZ);
	if (ret)
		return ret;

	target_addr.dword = cpu_to_le32(addr);
	ret = himax_write(ts, HIMAX_AHB_ADDR_BYTE_0, target_addr.byte, NULL, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: write ahb_addr_byte_0 failed\n", __func__);
		return ret;
	}

	ret = himax_write(ts, HIMAX_AHB_ADDR_ACCESS_DIRECTION, NULL,
				  &direction_switch, 1);
	if (ret < 0) {
		dev_err(ts->dev, "%s: write ahb_addr_access_direction failed\n", __func__);
		return ret;
	}

	ret = himax_spi_read(ts, HIMAX_AHB_ADDR_RDATA_BYTE_0, buf, len);
	if (ret < 0) {
		dev_err(ts->dev, "%s: read ahb_addr_rdata_byte_0 failed\n", __func__);
		return ret;
	}

	return himax_mcu_set_burst_mode(ts, !(len > HIMAX_REG_SZ));
}

/* Write the internal (SRAM)address and data to AHB register */
static int himax_mcu_register_write(struct himax_ts_data *ts, u32 addr, const u8 *buf, u32 len)
{
	int ret, burst;

	union himax_dword_data target_addr;

	ret = himax_mcu_set_burst_mode(ts, len > HIMAX_REG_SZ);
	if (ret)
		return ret;

	target_addr.dword = cpu_to_le32(addr);
	ret = himax_write(ts, HIMAX_AHB_ADDR_BYTE_0,
				target_addr.byte, buf, len + HIMAX_REG_SZ);
	if (ret < 0)
		dev_err(ts->dev, "%s: write ahb_addr_byte_0 failed\n", __func__);

	/* switch the burst mode as after a successful write, then report the write's error */
	burst = himax_mcu_set_burst_mode(ts, !(len > HIMAX_REG_SZ));
	return ret < 0 ? ret : burst;
}

/*
 * Wakeup IC bus interface. The IC may enter sleep mode and need to wakeup
 * before any operation.
 */
static int himax_mcu_interface_on(struct himax_ts_data *ts)
{
	int ret;
	u8 buf[HIMAX_REG_SZ];
	u8 buf2[HIMAX_REG_SZ];
	u32 retry_cnt;
	const u32 burst_retry_limit = 10;

	/* Read a dummy register to wake up BUS. */
	ret = himax_spi_read(ts, HIMAX_AHB_ADDR_RDATA_BYTE_0, buf, 4);
	if (ret < 0)
		goto err;

	for (retry_cnt = 0; retry_cnt < burst_retry_limit; retry_cnt++) {
		ret = himax_mcu_set_burst_mode(ts, false);
		if (ret < 0)
			goto err;

		/* Check cmd */
		ret = himax_spi_read(ts, HIMAX_AHB_ADDR_CONTI, buf, 1);
		if (ret < 0)
			goto err;

		ret = himax_spi_read(ts, HIMAX_AHB_ADDR_INCR4, buf2, 1);
		if (ret < 0)
			goto err;

		if (buf[0] == HIMAX_AHB_CMD_CONTI && buf2[0] == HIMAX_AHB_CMD_INCR4)
			return 0;

		usleep_range(1000, 1100);
	}

err:
	dev_err(ts->dev, "%s: failed!\n", __func__);

	return -EIO;
}

static void himax_pin_reset(struct himax_ts_data *ts)
{
	/* TODO: reduce to 10ms, 20ms? */
	gpiod_set_value_cansleep(ts->gpiod_rst, 1);
	usleep_range(20000, 20100);
	gpiod_set_value_cansleep(ts->gpiod_rst, 0);
	usleep_range(50000, 50100);
}

static void himax_int_enable(struct himax_ts_data *ts, bool enable)
{
	unsigned long flags;

	spin_lock_irqsave(&ts->irq_lock, flags);
	if (enable && ts->irq_enabled == false)
		enable_irq(ts->spi->irq);
	else if (!enable && ts->irq_enabled == true)
		disable_irq_nosync(ts->spi->irq);
	ts->irq_enabled = enable;
	spin_unlock_irqrestore(&ts->irq_lock, flags);
}

static void himax_quiesce_irq(struct himax_ts_data *ts)
{
	himax_int_enable(ts, false);
	synchronize_irq(ts->spi->irq);
}

static void himax_lock(struct himax_ts_data *ts)
{
	himax_quiesce_irq(ts);
	mutex_lock(&ts->op_lock);
}

static void himax_unlock(struct himax_ts_data *ts)
{
	mutex_unlock(&ts->op_lock);
}

static void himax_mcu_ic_reset(struct himax_ts_data *ts, bool int_off)
{
	if (int_off)
		himax_int_enable(ts, false);

	himax_pin_reset(ts);

	if (int_off)
		himax_int_enable(ts, true);
}

/**
 * himax_sense_off() - stop the touch MCU
 * @ts: driver state
 * @check_en: read back and confirm that the firmware really stopped
 *
 * Asks the firmware to stop, then enters safe mode (which also resets TCON
 * on some ICs).
 *
 * Return: 0 on success, negative errno otherwise.
 */
static int himax_sense_off(struct himax_ts_data *ts, bool check_en)
{
	int ret;
	u32 retry_cnt;
	const u32 stop_fw_retry_limit = 35;
	const u32 enter_safe_mode_retry_limit = 5;
	const union himax_dword_data safe_mode = {
		.dword = cpu_to_le32(HIMAX_REG_DATA_FW_GO_SAFEMODE)
	};
	union himax_dword_data data;

	dev_info(ts->dev, "%s: check %s\n", __func__, check_en ? "True" : "False");
	if (!check_en)
		goto without_check;

	for (retry_cnt = 0; retry_cnt < stop_fw_retry_limit; retry_cnt++) {
		if (retry_cnt == 0 ||
		    (data.byte[0] != HIMAX_REG_DATA_FW_GO_SAFEMODE &&
		    data.byte[0] != HIMAX_REG_DATA_FW_RE_INIT &&
		    data.byte[0] != HIMAX_REG_DATA_FW_IN_SAFEMODE)) {
			ret = himax_mcu_register_write(ts, HIMAX_REG_ADDR_CTRL_FW,
						       safe_mode.byte, 4);
			if (ret < 0) {
				dev_err(ts->dev, "%s: stop FW failed\n", __func__);
				return ret;
			}
		}
		usleep_range(10000, 11000);

		ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_FW_STATUS, data.byte, 4);
		if (ret < 0) {
			dev_err(ts->dev, "%s: read central state failed\n", __func__);
			return ret;
		}
		if (data.byte[0] != HIMAX_REG_DATA_FW_STATE_RUNNING) {
			dev_info(ts->dev, "%s: Do not need wait FW, Status = 0x%02X!\n", __func__,
			  data.byte[0]);
			break;
		}

		ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_CTRL_FW, data.byte, 4);
		if (ret < 0) {
			dev_err(ts->dev, "%s: read ctrl FW failed\n", __func__);
			return ret;
		}
		if (data.byte[0] == HIMAX_REG_DATA_FW_IN_SAFEMODE)
			break;
	}

	if (data.byte[0] != HIMAX_REG_DATA_FW_IN_SAFEMODE)
		dev_warn(ts->dev, "%s: Failed to stop FW!\n", __func__);

without_check:
	for (retry_cnt = 0; retry_cnt < enter_safe_mode_retry_limit; retry_cnt++) {
		/* set Enter safe mode : 0x31 ==> 0x9527 */
		data.word[0] = cpu_to_le16(HIMAX_HX83121A_SAFE_MODE_PASSWORD);
		ret = himax_write(ts, HIMAX_AHB_ADDR_PSW_LB, NULL, data.byte, 2);
		if (ret < 0) {
			dev_err(ts->dev, "%s: enter safe mode failed\n", __func__);
			return ret;
		}

		/* Check enter_save_mode */
		ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_FW_STATUS, data.byte, 4);
		if (ret < 0) {
			dev_err(ts->dev, "%s: read central state failed\n", __func__);
			return ret;
		}

		if (data.byte[0] == HIMAX_REG_DATA_FW_STATE_SAFE_MODE) {
			dev_info(ts->dev, "%s: Safe mode entered\n", __func__);
			return 0;
		}

		usleep_range(10000, 10100); // TODO: 5ms for HX83121?
		himax_pin_reset(ts);
	}
	dev_err(ts->dev, "%s: failed!\n", __func__);

	return -EIO;
}

static int hx83102j_sense_off(struct himax_ts_data *ts, bool check_en)
{
	return himax_sense_off(ts, check_en);
}

/**
 * himax_sense_on() - restart the touch MCU on its firmware
 * @ts: driver state
 * @sw_reset: %true writes the IC to leave safe mode, %false pin-resets it
 *
 * Return: 0 on success, negative errno otherwise.
 */
static int himax_sense_on(struct himax_ts_data *ts, bool sw_reset)
{
	int ret;
	const union himax_dword_data re_init = {
		.dword = cpu_to_le32(HIMAX_REG_DATA_FW_RE_INIT)
	};
	union himax_dword_data data;

	ret = himax_mcu_interface_on(ts);
	if (ret < 0)
		return ret;

	ret = himax_mcu_register_write(ts, HIMAX_REG_ADDR_CTRL_FW, re_init.byte, 4);
	if (ret < 0)
		return ret;
	usleep_range(10000, 11000);
	if (!sw_reset) {
		himax_mcu_ic_reset(ts, false);
	} else {
		data.word[0] = cpu_to_le16(HIMAX_AHB_CMD_LEAVE_SAFE_MODE);
		ret = himax_write(ts, HIMAX_AHB_ADDR_PSW_LB, NULL, data.byte, 2);
		if (ret < 0)
			return ret;
	}
	/* TODO: more operations for other himax ICs */

	return 0;
}

static int hx83121a_chip_detect(struct himax_ts_data *ts)
{
	int ret;
	u32 retry_cnt;
	const u32 read_icid_retry_limit = 5;
	union himax_dword_data data;

	himax_pin_reset(ts);

	ret = himax_mcu_interface_on(ts);
	if (ret < 0) {
		dev_err(ts->dev, "%s: read ahb_addr_conti failed\n", __func__);
		return ret;
	}

	ret = hx83102j_sense_off(ts, false);
	if (ret)
		return ret;

	for (retry_cnt = 0; retry_cnt < read_icid_retry_limit; retry_cnt++) {
		ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_ICID, data.byte, 4);
		if (ret) {
			dev_err(ts->dev, "%s: Read IC ID Fail\n", __func__);
			return ret;
		}

		/*
		 * For suffix > F, it should be (data.byte[1] & 0xF) + 'A'; // or 'a'
		 * e.g. hx83102j: 0x83102900
		 */
		data.dword = le32_to_cpu(data.dword) >> 8;
		dev_info(ts->dev, "Detected IC HX%06X\n", data.dword);

		if (data.dword == 0x83121a)
			return 0;
	}
	return -ENODEV;
}

/* -------------------------------------------------------------------------- */
/* input subsystem */

/*
 * Coordinate fuzz for ABS_MT_POSITION_X/Y.
 *
 * The historical hard-coded value was 8, picked so that libinput would not turn
 * a resting finger's drift into a swipe.  input_defuzz_abs_event() discards any
 * movement below fuzz/2 outright and damps everything below 2*fuzz, so on this
 * 1600x2560 panel a fuzz of 8 eats every motion under ~0.4 mm and damps up to
 * ~1.6 mm.  Android already applies its own touch slop on top of this, and this
 * driver runs an IIR filter of its own (hx-algo.c), so the kernel-side value
 * wants to be much smaller there.
 *
 * Writable at runtime (0644) so it can be A/B'd against a real finger without a
 * reboot; the default is unchanged, so this alone is a no-op.  DT can still
 * override it via touchscreen-fuzz-x/y, which touchscreen_parse_properties()
 * applies after the input_set_abs_params() calls below.
 */
static unsigned int himax_fuzz = 8;
static struct himax_ts_data *himax_fuzz_ts;

static int himax_fuzz_set(const char *val, const struct kernel_param *kp)
{
	struct himax_ts_data *ts = READ_ONCE(himax_fuzz_ts);
	int ret;

	ret = param_set_uint(val, kp);
	if (ret)
		return ret;

	if (ts && ts->input_dev) {
		input_abs_set_fuzz(ts->input_dev, ABS_MT_POSITION_X, himax_fuzz);
		input_abs_set_fuzz(ts->input_dev, ABS_MT_POSITION_Y, himax_fuzz);
	}

	return 0;
}

static const struct kernel_param_ops himax_fuzz_ops = {
	.set = himax_fuzz_set,
	.get = param_get_uint,
};
module_param_cb(fuzz, &himax_fuzz_ops, &himax_fuzz, 0644);
MODULE_PARM_DESC(fuzz, "ABS_MT_POSITION_X/Y fuzz, writable at runtime (default: 8)");

static int himax_input_dev_config(struct himax_ts_data *ts)
{
	struct input_dev *input_dev;
	int ret;

	input_dev = devm_input_allocate_device(ts->dev);
	if (!input_dev)
		return -ENOMEM;

	ts->input_dev = input_dev;
	input_set_drvdata(input_dev, ts);

	input_dev->name = "Himax Capacitive TouchScreen";
	input_dev->phys = "input/ts";
	input_dev->id.bustype = BUS_SPI;

	/* See the himax_fuzz comment above for why this is a knob and not an 8. */
	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_X,
			     0, SZ_64K - 1, himax_fuzz, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_POSITION_Y,
			     0, SZ_64K - 1, himax_fuzz, 0);

	/*
	 * Report the axis resolution in units per millimetre.  Leaving it at
	 * zero -- which is what a driver that never calls this gets -- tells
	 * userspace "unknown", and Android then has no way to reason about
	 * contact geometry in physical units.  hx_expand_and_resolve() maps the
	 * 60-column grid onto 2560 units and the 40-row grid onto 1600, and the
	 * panel measures 266.0 x 166.3 mm (12.35" 16:10), so both axes come out
	 * at 9.62 units/mm; input_absinfo::resolution is an integer, hence 10.
	 * Both axes share the value, so touchscreen_parse_properties() swapping
	 * the two absinfo structs below cannot get it wrong.
	 */
	input_abs_set_res(ts->input_dev, ABS_MT_POSITION_X, HX_RES_UNITS_PER_MM);
	input_abs_set_res(ts->input_dev, ABS_MT_POSITION_Y, HX_RES_UNITS_PER_MM);

	/*
	 * Contacts that turn out to be part of a hand are reported once as
	 * MT_TOOL_PALM before they are released (hx_hand_filter()); without
	 * the axis the input core would drop that event and the contact would
	 * end in a plain lift, i.e. a tap.
	 */
	input_set_abs_params(ts->input_dev, ABS_MT_TOOL_TYPE, 0, MT_TOOL_MAX, 0, 0);
	// TODO: derive from a model of the data around touch points
	if (!disable_pressure) {
		input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
		input_set_abs_params(ts->input_dev, ABS_MT_PRESSURE, 0, 4095, 0, 0);
		dev_info(ts->dev, "pressure/touch_major axes enabled\n");
	} else {
		dev_info(ts->dev, "pressure/touch_major axes disabled by module parameter\n");
	}
	touchscreen_parse_properties(ts->input_dev, true, &ts->props);
	if (ts->props.max_x == HX_SUBPX10_SIZE_X - 1 &&
	    ts->props.max_y == HX_SUBPX10_SIZE_Y - 1) {
		hx_algo_set_coord_scale(ts->algo, 10);
		input_abs_set_res(ts->input_dev, ABS_MT_POSITION_X,
				  HX_RES_UNITS_PER_MM_10X);
		input_abs_set_res(ts->input_dev, ABS_MT_POSITION_Y,
				  HX_RES_UNITS_PER_MM_10X);
		if (!disable_pressure)
			input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MAJOR,
					     0, 255 * ts->algo->coord_scale,
					     0, 0);
	}

	ret = input_mt_init_slots(ts->input_dev, HIMAX_MAX_TOUCH,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(ts->input_dev);
	if (ret)
		return ret;

	WRITE_ONCE(himax_fuzz_ts, ts);

	return 0;
}

static void himax_release_all_touches(struct himax_ts_data *ts)
{
	if (ts->algo) {
		memset(ts->algo->tracks, 0, sizeof(ts->algo->tracks));
		ts->algo->touch_start_frames = 0;
		ts->algo->touch_active = false;
		ts->algo->iir_initialized = false;
		/* The adaptive baseline recovers quickly from here. */
		ts->algo->base_prev_finger = false;
		ts->algo->base_had_freeze = false;
		memset(ts->algo->base_hold, 0, sizeof(ts->algo->base_hold));
		memset(ts->algo->peak_merge_holds, 0,
		       sizeof(ts->algo->peak_merge_holds));
		hx_hand_reset(ts->algo);
	}

	if (ts->input_dev)
		himax_report_tracked_state(ts, false);
}

static int himax_hw_reinit(struct himax_ts_data *ts, bool check_crc)
{
	u32 crc_hw;
	int ret;

	himax_release_all_touches(ts);
	ts->bad_frames = 0;
	himax_idle_reset(ts);

	ret = hx83121a_chip_detect(ts);
	if (ret) {
		dev_err(ts->dev, "%s: IC detect failed\n", __func__);
		goto out_enable_irq;
	}

	if (check_crc) {
		ret = himax_mcu_check_crc(ts, 0, HIMAX_HX83121A_FLASH_SIZE, &crc_hw);
		if (ret || crc_hw) {
			if (!ret && crc_hw)
				ret = -EINVAL;
			dev_err(ts->dev, "hw crc failed, fw broken, fix it on windows\n");
			goto out_enable_irq;
		}
	}

	ret = himax_disable_fw_reload(ts);
	if (ret < 0) {
		dev_err(ts->dev, "%s: disable FW reload fail\n", __func__);
		goto out_enable_irq;
	}

	ret = himax_mcu_power_on_init(ts);
	if (ret < 0)
		dev_err(ts->dev, "%s: power-on init failed\n", __func__);
	else if (himax_cmd_clear(ts))
		dev_warn(ts->dev, "%s: clearing the command mailbox failed\n", __func__);

out_enable_irq:
	if (!ret)
		himax_int_enable(ts, true);
	return ret;
}

static int himax_hw_reinit_retry(struct himax_ts_data *ts, bool check_crc,
				 int retries, unsigned int delay_ms,
				 const char *reason)
{
	int ret;
	int attempt;

	for (attempt = 1; attempt <= retries; attempt++) {
		ret = himax_hw_reinit(ts, check_crc);
		if (!ret)
			return 0;

		if (attempt < retries) {
			dev_warn(ts->dev,
				 "%s reinit attempt %d/%d failed, retrying in %u ms\n",
				 reason, attempt, retries, delay_ms);
			msleep(delay_ms);
		}
	}

	dev_err(ts->dev, "%s reinit failed after %d attempts\n", reason, retries);
	return ret;
}

static void himax_power_down(struct himax_ts_data *ts)
{
	himax_release_all_touches(ts);
	himax_idle_reset(ts);
	gpiod_set_value_cansleep(ts->gpiod_rst, 1);
}

static int himax_panel_prepared(struct drm_panel_follower *follower)
{
	struct himax_ts_data *ts = container_of(follower, struct himax_ts_data,
						panel_follower);

	himax_lock(ts);
	if (ts->shutting_down) {
		himax_unlock(ts);
		return 0;
	}

	ts->panel_prepared = true;
	himax_unlock(ts);

	return 0;
}

static void himax_panel_reinit_work(struct work_struct *work)
{
	struct himax_ts_data *ts = container_of(to_delayed_work(work),
						struct himax_ts_data,
						panel_reinit_work);
	int ret;

	himax_lock(ts);
	if (ts->shutting_down || !ts->panel_prepared || !ts->panel_enabled) {
		himax_unlock(ts);
		return;
	}

	ret = himax_hw_reinit_retry(ts, false,
				    HIMAX_PANEL_REINIT_RETRIES,
				    HIMAX_PANEL_REINIT_DELAY_MS,
				    "panel");
	if (ret)
		himax_power_down(ts);
	himax_unlock(ts);
}

static int himax_panel_enabled(struct drm_panel_follower *follower)
{
	struct himax_ts_data *ts = container_of(follower, struct himax_ts_data,
						panel_follower);

	himax_lock(ts);
	if (ts->shutting_down) {
		himax_unlock(ts);
		return 0;
	}

	ts->panel_enabled = true;
	himax_unlock(ts);

	mod_delayed_work(system_wq, &ts->panel_reinit_work,
			 msecs_to_jiffies(HIMAX_PANEL_ENABLE_SETTLE_MS));
	return 0;
}

/*
 * Clear panel_enabled before cancelling the re-init work, so that a re-init
 * the interrupt thread queues while the panel goes off leaves the IC alone.
 */
static void himax_panel_going_off(struct himax_ts_data *ts)
{
	mutex_lock(&ts->op_lock);
	ts->panel_enabled = false;
	mutex_unlock(&ts->op_lock);
	cancel_delayed_work_sync(&ts->panel_reinit_work);
}

static int himax_panel_disabling(struct drm_panel_follower *follower)
{
	struct himax_ts_data *ts = container_of(follower, struct himax_ts_data,
						panel_follower);

	himax_panel_going_off(ts);

	himax_lock(ts);
	ts->panel_enabled = false;
	if (ts->panel_prepared)
		himax_power_down(ts);
	himax_unlock(ts);

	return 0;
}

static int himax_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct himax_ts_data *ts = container_of(follower, struct himax_ts_data,
						panel_follower);

	himax_panel_going_off(ts);

	himax_lock(ts);
	ts->panel_enabled = false;
	ts->panel_prepared = false;
	himax_power_down(ts);
	himax_unlock(ts);

	return 0;
}

static ssize_t inplace_reset_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct himax_ts_data *ts = dev_get_drvdata(dev);
	bool do_reset;
	int ret;

	ret = kstrtobool(buf, &do_reset);
	if (ret)
		return ret;

	if (!do_reset)
		return count;

	cancel_delayed_work_sync(&ts->panel_reinit_work);

	himax_lock(ts);
	if (ts->shutting_down) {
		ret = -ENODEV;
		goto out_unlock;
	}

	if (!ts->panel_prepared || !ts->panel_enabled) {
		ret = -EHOSTDOWN;
		goto out_unlock;
	}

	ret = himax_hw_reinit_retry(ts, false,
				    HIMAX_PANEL_REINIT_RETRIES,
				    HIMAX_PANEL_REINIT_DELAY_MS,
				    "manual");
out_unlock:
	himax_unlock(ts);
	if (ret)
		return ret;

	return count;
}

static DEVICE_ATTR_WO(inplace_reset);

/* ---- sysfs: algo parameter group ---- */

#define HX_ALGO_ATTR_BOOL_RW(_name)					\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	return sysfs_emit(buf, "%d\n", ts->algo->_name ? 1 : 0);	\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	bool val;							\
	int ret = kstrtobool(buf, &val);				\
	if (ret)							\
		return ret;						\
	ts->algo->_name = val;						\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

#define HX_ALGO_ATTR_S16_RW(_name)					\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	return sysfs_emit(buf, "%d\n", (int)ts->algo->_name);		\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	s16 val;							\
	int ret = kstrtos16(buf, 0, &val);				\
	if (ret)							\
		return ret;						\
	ts->algo->_name = val;						\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

#define HX_ALGO_ATTR_U16_RW(_name)					\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	return sysfs_emit(buf, "%u\n", (unsigned)ts->algo->_name);	\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	u16 val;							\
	int ret = kstrtou16(buf, 0, &val);				\
	if (ret)							\
		return ret;						\
	ts->algo->_name = val;						\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

#define HX_ALGO_ATTR_U8_RW(_name)					\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	return sysfs_emit(buf, "%u\n", (unsigned)ts->algo->_name);	\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	u8 val;							\
	int ret = kstrtou8(buf, 0, &val);				\
	if (ret)							\
		return ret;						\
	ts->algo->_name = val;						\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

/* u8 tunable with an upper limit; larger values are rejected */
#define HX_ALGO_ATTR_U8_MAX_RW(_name, _max)				\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	return sysfs_emit(buf, "%u\n", (unsigned int)ts->algo->_name);	\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	u8 val;								\
	int ret = kstrtou8(buf, 0, &val);				\
	if (ret)							\
		return ret;						\
	if (val > (_max))						\
		return -EINVAL;						\
	ts->algo->_name = val;						\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

#define HX_ALGO_ATTR_S32_RW(_name)					\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	return sysfs_emit(buf, "%d\n", ts->algo->_name);		\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct himax_ts_data *ts = dev_get_drvdata(dev);		\
	s32 val;							\
	int ret = kstrtos32(buf, 0, &val);				\
	if (ret)							\
		return ret;						\
	ts->algo->_name = val;						\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

/* Preprocessing */
HX_ALGO_ATTR_U8_MAX_RW(baseline_mode, 2);
HX_ALGO_ATTR_BOOL_RW(baseline_fw_finger);
HX_ALGO_ATTR_S16_RW(baseline_gate);
HX_ALGO_ATTR_BOOL_RW(cmf_enabled);
HX_ALGO_ATTR_U8_MAX_RW(cmf_mode, 3);
HX_ALGO_ATTR_S16_RW(cmf_exclusion);
HX_ALGO_ATTR_S16_RW(cmf_max_correction);
HX_ALGO_ATTR_BOOL_RW(iir_enabled);
HX_ALGO_ATTR_U16_RW(iir_decay_weight);
HX_ALGO_ATTR_U16_RW(iir_decay_step);
HX_ALGO_ATTR_S16_RW(iir_noise_floor);
HX_ALGO_ATTR_S16_RW(iir_gate_floor);
HX_ALGO_ATTR_U8_RW(iir_gate_ratio_q8);
/* Detection */
HX_ALGO_ATTR_S16_RW(macro_threshold);
HX_ALGO_ATTR_S16_RW(peak_edge_threshold);
HX_ALGO_ATTR_S16_RW(peak_drift_limit);
HX_ALGO_ATTR_U8_MAX_RW(peak_merge_radius, 5);
HX_ALGO_ATTR_U8_RW(min_area);
HX_ALGO_ATTR_S16_RW(peak_threshold);
HX_ALGO_ATTR_U16_RW(iso_nbr_ratio_q8);
HX_ALGO_ATTR_U8_RW(edge_min_area);
HX_ALGO_ATTR_BOOL_RW(palm_enabled);
HX_ALGO_ATTR_BOOL_RW(palm_zone_scan);
HX_ALGO_ATTR_U16_RW(palm_contact_area);
HX_ALGO_ATTR_U8_RW(palm_area_threshold);
HX_ALGO_ATTR_S32_RW(palm_signal_threshold);
HX_ALGO_ATTR_S16_RW(palm_density_low);
/* Hand map */
HX_ALGO_ATTR_BOOL_RW(hand_enabled);
HX_ALGO_ATTR_U8_MAX_RW(hand_margin, HX_HAND_MARGIN_MAX);
HX_ALGO_ATTR_U8_MAX_RW(hand_hold_frames, HX_HAND_HOLD_MAX);
HX_ALGO_ATTR_U8_MAX_RW(hand_land_frames, HX_HAND_LAND_FRAMES_MAX);
HX_ALGO_ATTR_U8_MAX_RW(hand_land_dist, HX_HAND_LAND_DIST_MAX);
/* Pressure / touch-major reporting */
HX_ALGO_ATTR_BOOL_RW(pressure_enabled);
/* Edge compensation */
HX_ALGO_ATTR_BOOL_RW(edge_comp_enabled);
HX_ALGO_ATTR_S16_RW(edge_boost_pct);
HX_ALGO_ATTR_S16_RW(edge_push_q8);
HX_ALGO_ATTR_S16_RW(edge_blend_q8);
HX_ALGO_ATTR_U8_MAX_RW(edge_comp_mode, 1);
HX_ALGO_ATTR_U8_MAX_RW(edge_peak_mode, 1);
HX_ALGO_ATTR_BOOL_RW(zone_split);
/* Tracking */
HX_ALGO_ATTR_S32_RW(track_dist2_max);
HX_ALGO_ATTR_S32_RW(track_tap_radius);
HX_ALGO_ATTR_S32_RW(track_tap_speed);
HX_ALGO_ATTR_S32_RW(track_tap_hard);
HX_ALGO_ATTR_S32_RW(track_tap_fall);
HX_ALGO_ATTR_S32_RW(track_tap_floor);
HX_ALGO_ATTR_BOOL_RW(track_tap_snap);
HX_ALGO_ATTR_S32_RW(track_filter_mincutoff);
HX_ALGO_ATTR_S32_RW(track_filter_beta);
HX_ALGO_ATTR_S32_RW(track_filter_dcutoff);
/* IC */
HX_ALGO_ATTR_S32_RW(idle_ms);
HX_ALGO_ATTR_U8_RW(track_lost_frames);
HX_ALGO_ATTR_U8_RW(track_fw_lost_frames);
HX_ALGO_ATTR_U8_RW(debounce_base);
HX_ALGO_ATTR_BOOL_RW(ghost_row_filter);
HX_ALGO_ATTR_S32_RW(debounce_strong);
HX_ALGO_ATTR_S32_RW(track_min_signal);
HX_ALGO_ATTR_BOOL_RW(track_smoothing);
HX_ALGO_ATTR_BOOL_RW(track_active_guard);
HX_ALGO_ATTR_U8_RW(track_start_debounce);
HX_ALGO_ATTR_S32_RW(track_jump_dist2);

static ssize_t coord_scale_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct himax_ts_data *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", ts->algo->coord_scale);
}
static DEVICE_ATTR_RO(coord_scale);

/*
 * Per-stage counters.  Read unlocked on purpose: the only writer is the
 * IRQ thread, a snapshot torn across fields costs nothing for diagnostics,
 * and taking op_lock here would let a wedged touch path block the one read
 * that would explain why it is wedged.
 */
static ssize_t stats_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct himax_ts_data *ts = dev_get_drvdata(dev);
	struct hx_stats *st = &ts->algo->stats;
	int n = 0;

	n += sysfs_emit_at(buf, n, "frames_read_err   %u\n", st->frames_read_err);
	n += sysfs_emit_at(buf, n, "frames_bad        %u\n", st->frames_bad);
	n += sysfs_emit_at(buf, n, "fw_resets         %u\n", st->fw_resets);
	n += sysfs_emit_at(buf, n, "recoveries        %u\n", st->recoveries);
	n += sysfs_emit_at(buf, n, "frame_checks      %u\n", ts->frame_checks);
	n += sysfs_emit_at(buf, n, "idle_cmds         %u\n", st->idle_cmds);
	n += sysfs_emit_at(buf, n, "idle_frames       %u\n", st->idle_frames);
	n += sysfs_emit_at(buf, n, "ic_idle           %u\n", ts->ic_idle);
	n += sysfs_emit_at(buf, n, "idle_state        %s\n", himax_idle_names[ts->idle_state]);
	n += sysfs_emit_at(buf, n, "frames            %u\n", st->frames);
	n += sysfs_emit_at(buf, n, "frames_reported   %u\n", st->frames_reported);
	n += sysfs_emit_at(buf, n, "zones             %u\n", st->zones);
	n += sysfs_emit_at(buf, n, "zones_evicted     %u\n", st->zones_evicted);
	n += sysfs_emit_at(buf, n, "zones_overflow    %u\n", st->zones_overflow);
	n += sysfs_emit_at(buf, n, "palm_area         %u\n", st->palm_rule[1]);
	n += sysfs_emit_at(buf, n, "palm_signal       %u\n", st->palm_rule[2]);
	n += sysfs_emit_at(buf, n, "palm_density      %u\n", st->palm_rule[3]);
	n += sysfs_emit_at(buf, n, "palm_aspect       %u\n", st->palm_rule[4]);
	n += sysfs_emit_at(buf, n, "peaks_raw         %u\n", st->peaks_raw);
	n += sysfs_emit_at(buf, n, "rej_drift         %u\n", st->rej_drift);
	n += sysfs_emit_at(buf, n, "rej_isolated      %u\n", st->rej_isolated);
	n += sysfs_emit_at(buf, n, "rej_minarea       %u\n", st->rej_minarea);
	n += sysfs_emit_at(buf, n, "rej_edgeweak      %u\n", st->rej_edgeweak);
	n += sysfs_emit_at(buf, n, "rej_merged        %u\n", st->rej_merged);
	n += sysfs_emit_at(buf, n, "rej_row_ghost     %u\n", st->rej_row_ghost);
	n += sysfs_emit_at(buf, n, "rej_weak_start    %u\n", st->rej_weak_start);
	n += sysfs_emit_at(buf, n, "fw_finger_frames  %u\n", st->fw_finger_frames);
	n += sysfs_emit_at(buf, n, "contacts          %u\n", st->contacts);
	n += sysfs_emit_at(buf, n, "rej_contact_area  %u\n", st->rej_contact_area);
	n += sysfs_emit_at(buf, n, "tracks_new        %u\n", st->tracks_new);
	n += sysfs_emit_at(buf, n, "tracks_new_edge   %u\n", st->tracks_new_edge);
	n += sysfs_emit_at(buf, n, "tracks_jump       %u\n", st->tracks_jump);
	n += sysfs_emit_at(buf, n, "tracks_guard_kill %u\n", st->tracks_guard_kill);
	n += sysfs_emit_at(buf, n, "tracks_lost       %u\n", st->tracks_lost);
	n += sysfs_emit_at(buf, n, "hand_lands        %u\n", st->hand_lands);
	n += sysfs_emit_at(buf, n, "hand_peaks        %u\n", st->hand_peaks);
	n += sysfs_emit_at(buf, n, "hand_cancel_map   %u\n", st->hand_cancel_map);
	n += sysfs_emit_at(buf, n, "hand_cancel_land  %u\n", st->hand_cancel_land);
	n += sysfs_emit_at(buf, n, "max_contacts      %u\n", st->max_contacts);
	return n;
}

static ssize_t stats_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct himax_ts_data *ts = dev_get_drvdata(dev);

	memset(&ts->algo->stats, 0, sizeof(ts->algo->stats));
	memset(ts->algo->newlog, 0, sizeof(ts->algo->newlog));
	ts->algo->newlog_head = 0;
	ts->algo->newlog_seq = 0;
	return count;
}
static DEVICE_ATTR_RW(stats);

/* The last HX_NEWLOG contact births, oldest first. */
static ssize_t contacts_log_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct hx_algo *algo = ((struct himax_ts_data *)dev_get_drvdata(dev))->algo;
	int n = 0, k;

	n += sysfs_emit_at(buf, n, "  seq      x      y  area  zone   signal edge\n");
	for (k = 0; k < HX_NEWLOG; k++) {
		struct hx_newlog *lg =
			&algo->newlog[(algo->newlog_head + k) % HX_NEWLOG];

		if (!lg->seq)
			continue;
		n += sysfs_emit_at(buf, n, "%5u %6d %6d %5u %5u %8d %4u\n",
					   lg->seq, lg->x, lg->y, lg->area,
					   lg->zone_area, lg->signal_sum,
					   lg->is_edge ? 1 : 0);
	}
	return n;
}
static DEVICE_ATTR_RO(contacts_log);

static struct attribute *hx_algo_attrs[] = {
	&dev_attr_baseline_mode.attr,
	&dev_attr_baseline_fw_finger.attr,
	&dev_attr_baseline_gate.attr,
	&dev_attr_cmf_enabled.attr,
	&dev_attr_cmf_mode.attr,
	&dev_attr_cmf_exclusion.attr,
	&dev_attr_cmf_max_correction.attr,
	&dev_attr_iir_enabled.attr,
	&dev_attr_iir_decay_weight.attr,
	&dev_attr_iir_decay_step.attr,
	&dev_attr_iir_noise_floor.attr,
	&dev_attr_iir_gate_floor.attr,
	&dev_attr_iir_gate_ratio_q8.attr,
	&dev_attr_macro_threshold.attr,
	&dev_attr_peak_edge_threshold.attr,
	&dev_attr_peak_drift_limit.attr,
	&dev_attr_peak_merge_radius.attr,
	&dev_attr_min_area.attr,
	&dev_attr_peak_threshold.attr,
	&dev_attr_iso_nbr_ratio_q8.attr,
	&dev_attr_edge_min_area.attr,
	&dev_attr_palm_enabled.attr,
	&dev_attr_palm_zone_scan.attr,
	&dev_attr_palm_contact_area.attr,
	&dev_attr_palm_area_threshold.attr,
	&dev_attr_palm_signal_threshold.attr,
	&dev_attr_palm_density_low.attr,
	&dev_attr_hand_enabled.attr,
	&dev_attr_hand_margin.attr,
	&dev_attr_hand_hold_frames.attr,
	&dev_attr_hand_land_frames.attr,
	&dev_attr_hand_land_dist.attr,
	&dev_attr_pressure_enabled.attr,
	&dev_attr_edge_comp_enabled.attr,
	&dev_attr_edge_boost_pct.attr,
	&dev_attr_edge_push_q8.attr,
	&dev_attr_edge_blend_q8.attr,
	&dev_attr_edge_comp_mode.attr,
	&dev_attr_edge_peak_mode.attr,
	&dev_attr_zone_split.attr,
	&dev_attr_track_dist2_max.attr,
	&dev_attr_track_lost_frames.attr,
	&dev_attr_track_fw_lost_frames.attr,
	&dev_attr_debounce_base.attr,
	&dev_attr_ghost_row_filter.attr,
	&dev_attr_debounce_strong.attr,
	&dev_attr_track_min_signal.attr,
	&dev_attr_track_smoothing.attr,
	&dev_attr_track_active_guard.attr,
	&dev_attr_track_start_debounce.attr,
	&dev_attr_track_jump_dist2.attr,
	&dev_attr_track_tap_radius.attr,
	&dev_attr_track_tap_speed.attr,
	&dev_attr_track_tap_hard.attr,
	&dev_attr_track_tap_fall.attr,
	&dev_attr_track_tap_floor.attr,
	&dev_attr_track_tap_snap.attr,
	&dev_attr_track_filter_mincutoff.attr,
	&dev_attr_track_filter_beta.attr,
	&dev_attr_track_filter_dcutoff.attr,
	&dev_attr_idle_ms.attr,
	&dev_attr_coord_scale.attr,
	&dev_attr_stats.attr,
	&dev_attr_contacts_log.attr,
	NULL,
};

static const struct attribute_group hx_algo_attr_group = {
	.name = "algo",
	.attrs = hx_algo_attrs,
};

/*
 * Raw grid dumps.  40x60 s16, little-endian, 4800 bytes -- too big for a
 * sysfs attribute (PAGE_SIZE), hence debugfs.  frame_raw is what the panel
 * produced; frame is what the pipeline decided.  Comparing the two is the
 * only way to tell a signal problem from an algorithm problem, and reading
 * frame_raw with nothing touching the panel is the only way to answer
 * whether the firmware tracks a per-pixel baseline at all.
 */
static ssize_t himax_dbg_grid(struct himax_ts_data *ts, bool raw,
				char __user *ubuf, size_t count, loff_t *ppos)
{
	size_t sz;
	void *snap;
	ssize_t ret;

	if (!ts || !ts->algo)
		return -ENODEV;

	sz = sizeof(ts->algo->frame);
	snap = kmalloc(sz, GFP_KERNEL);
	if (!snap)
		return -ENOMEM;

	/*
		 * op_lock is taken directly and deliberately: himax_lock() also
		 * quiesces the interrupt, and himax_unlock() does not bring it back,
		 * so borrowing that helper here would leave touch dead after a
		 * diagnostic read.
		 */
	mutex_lock(&ts->op_lock);
	memcpy(snap, raw ? (void *)ts->algo->raw_frame
			     : (void *)ts->algo->frame, sz);
	mutex_unlock(&ts->op_lock);

	ret = simple_read_from_buffer(ubuf, count, ppos, snap, sz);
	kfree(snap);
	return ret;
}

static ssize_t himax_dbg_raw_read(struct file *f, char __user *u,
				  size_t c, loff_t *p)
{
	return himax_dbg_grid(f->private_data, true, u, c, p);
}

static ssize_t himax_dbg_out_read(struct file *f, char __user *u,
				  size_t c, loff_t *p)
{
	return himax_dbg_grid(f->private_data, false, u, c, p);
}

static const struct file_operations himax_dbg_raw_fops = {
	.owner  = THIS_MODULE,
	.open   = simple_open,
	.read   = himax_dbg_raw_read,
	.llseek = default_llseek,
};

static void himax_debugfs_release(void *dir)
{
	debugfs_remove_recursive(dir);
}

static const struct file_operations himax_dbg_out_fops = {
	.owner  = THIS_MODULE,
	.open   = simple_open,
	.read   = himax_dbg_out_read,
	.llseek = default_llseek,
};

static const struct drm_panel_follower_funcs himax_panel_follower_funcs = {
	.panel_prepared = himax_panel_prepared,
	.panel_unpreparing = himax_panel_unpreparing,
	.panel_enabled = himax_panel_enabled,
	.panel_disabling = himax_panel_disabling,
};

/* -------------------------------------------------------------------------- */
/* interrupt handling */

static int hx83121a_gaokun_read_event_stack(struct himax_ts_data *ts)
{
	u32 i;
	int ret;
	const u32 max_trunk_sz = ts->spi_xfer_max_sz - HIMAX_BUS_R_HLEN;
	u8 *buf = ts->event_buf;

	memset(ts->event_buf, 0x00, ts->event_buf_sz);
	size_t length = HIMAX_HX83121A_FULL_STACK_SZ; /* FIXME: use actual size. */

	for (i = 0; i < length; i += max_trunk_sz) {
		ret = himax_spi_read(ts, HIMAX_AHB_ADDR_EVENT_STACK, buf + i,
				 min(length - i, max_trunk_sz));
		if (ret) {
			dev_err(ts->dev, "%s: read event stack error!\n", __func__);
			return ret;
		}
	}

	return 0;
}

/*
 * A master frame is the 5A A5 header, one 16-bit check word, the 2400 cells
 * and 128 status words, 5060 bytes in all.  The check word makes the 16-bit
 * little-endian sum of everything from itself to the end of the frame zero;
 * an empty (all-zero) frame sums to zero as well and is not a frame either.
 * Status word 6 turns non-zero once the firmware has restarted on its own;
 * the vendor's Windows driver initialises the IC again then, and so does
 * this one.
 */
#define HIMAX_FRAME_CHECK_OFFSET	2
#define HIMAX_FRAME_GRID_OFFSET		4
#define HIMAX_FRAME_STATUS_WORDS	128
#define HIMAX_FRAME_SZ			(HIMAX_FRAME_GRID_OFFSET + HX_PIXELS * 2 + \
					 HIMAX_FRAME_STATUS_WORDS * 2)
#define HIMAX_STATUS_FW_RESET		6
/* Failed reads or bad frames in a row before the IC is initialised again. */
#define HIMAX_BAD_FRAME_LIMIT		5
/* Re-inits for bad frames, with no good frame between, before the checks stop. */
#define HIMAX_CHECK_RECOVERY_LIMIT	3

static bool himax_frame_valid(const u8 *frame)
{
	u32 sum = 0;
	int i;

	for (i = HIMAX_FRAME_CHECK_OFFSET; i < HIMAX_FRAME_SZ; i += 2)
		sum += get_unaligned_le16(frame + i);

	return sum && !(sum & 0xffff);
}

static u16 himax_frame_status(const u8 *frame, int word)
{
	return get_unaligned_le16(frame + HIMAX_FRAME_GRID_OFFSET + HX_PIXELS * 2 + word * 2);
}

/*
 * Start a full re-init from the interrupt thread (op_lock held): release the
 * touches now, keep the interrupt off and let panel_reinit_work do the rest,
 * as after a panel power-up.
 */
static void himax_frame_recover(struct himax_ts_data *ts, const char *why)
{
	ts->bad_frames = 0;
	ts->algo->stats.recoveries++;
	dev_warn(ts->dev, "%s, initialising the touch IC again\n", why);
	himax_release_all_touches(ts);
	himax_int_enable(ts, false);
	mod_delayed_work(system_wq, &ts->panel_reinit_work, 0);
}

/*
 * A frame failed the checksum or flagged a firmware restart.  If that keeps
 * happening right after re-inits, the frame format is taken to differ from
 * the one these checks expect, and frames are used unchecked from then on,
 * as before the checks existed.
 */
static void himax_frame_rejected(struct himax_ts_data *ts, bool now, const char *why)
{
	if (!now && ++ts->bad_frames < HIMAX_BAD_FRAME_LIMIT)
		return;

	if (++ts->check_recoveries > HIMAX_CHECK_RECOVERY_LIMIT) {
		dev_err(ts->dev, "%s after %d re-inits, frame checks disabled\n",
			why, HIMAX_CHECK_RECOVERY_LIMIT);
		ts->bad_frames = 0;
		ts->frame_checks = false;
		return;
	}
	himax_frame_recover(ts, why);
}

/* One HX83121A cascade per machine: this state is not per device. */
static atomic_t himax_cascade_idle = ATOMIC_INIT(0);
static atomic_long_t himax_cascade_pen_seen = ATOMIC_LONG_INIT(0);	/* jiffies, 0 = never */

bool himax_hx83121a_ic_idle(void)
{
	return atomic_read(&himax_cascade_idle);
}
EXPORT_SYMBOL_GPL(himax_hx83121a_ic_idle);

void himax_hx83121a_pen_active(void)
{
	atomic_long_set(&himax_cascade_pen_seen, jiffies | 1);
}
EXPORT_SYMBOL_GPL(himax_hx83121a_pen_active);

/*
 * For the slave: the cells of the newest frame that reach the touch
 * threshold (the one touch zones grow from), and status word 24, which the
 * vendor's Windows driver compares against 3000 to drop the pen data of the
 * frame ("Pen F0 noise > %d, reject pen!").
 */
#define HIMAX_STATUS_PEN_NOISE		24

static DEFINE_SPINLOCK(himax_cascade_lock);
static struct {
	u32 seq;
	ktime_t t;
	u16 pen_noise;
	u64 touched[HX_ROWS];		/* bit c of word r: cell (r, c) */
} himax_cascade_frame;

static void himax_cascade_frame_update(struct himax_ts_data *ts)
{
	struct hx_algo *algo = ts->algo;
	u64 touched[HX_ROWS];
	int r, c;

	for (r = 0; r < HX_ROWS; r++) {
		u64 bits = 0;

		for (c = 0; c < HX_COLS; c++)
			if (algo->frame[r][c] >= algo->macro_threshold)
				bits |= BIT_ULL(c);
		touched[r] = bits;
	}

	spin_lock(&himax_cascade_lock);
	memcpy(himax_cascade_frame.touched, touched, sizeof(touched));
	himax_cascade_frame.pen_noise =
		himax_frame_status(ts->event_buf, HIMAX_STATUS_PEN_NOISE);
	himax_cascade_frame.t = ktime_get();
	if (!++himax_cascade_frame.seq)
		himax_cascade_frame.seq = 1;
	spin_unlock(&himax_cascade_lock);
}

void himax_hx83121a_frame_info(int row, int col, int radius,
			       struct himax_hx83121a_frame_info *info)
{
	int r0 = max(row - radius, 0), r1 = min(row + radius, HX_ROWS - 1);
	int c0 = max(col - radius, 0), c1 = min(col + radius, HX_COLS - 1);
	u64 mask = c0 <= c1 ? GENMASK_ULL(c1, c0) : 0;
	int r;

	spin_lock(&himax_cascade_lock);
	info->seq = himax_cascade_frame.seq;
	info->t = himax_cascade_frame.t;
	info->pen_noise = himax_cascade_frame.pen_noise;
	info->touch = false;
	for (r = r0; r <= r1 && mask && !info->touch; r++)
		info->touch = himax_cascade_frame.touched[r] & mask;
	spin_unlock(&himax_cascade_lock);
}
EXPORT_SYMBOL_GPL(himax_hx83121a_frame_info);

/*
 * The firmware takes commands through a mailbox of five 16-byte slots, used in
 * turn: A8 8A, the command, 00, its parameter, and in the last word the 16-bit
 * value that makes the eight little-endian words sum to zero.  The slot is
 * written with its first two bytes zeroed, then the four-byte header, which
 * hands it over, and read back; only then is the next slot used.  The
 * vendor's Windows driver clears the slots and the write pointer at every
 * start, before its reset; here it is done once the firmware runs again.
 */
#define HIMAX_CMD_SLOT_ADDR		0x10007550
#define HIMAX_CMD_SLOTS			5
#define HIMAX_CMD_PTR_ADDR		0x1000753c
#define HIMAX_CMD_ENTER_IDLE		0x0a
/* Status word 0 is 1 while the IC scans in IDLE. */
#define HIMAX_STATUS_IDLE		0

static int himax_cmd_clear(struct himax_ts_data *ts)
{
	u8 zero[HIMAX_CMD_SLOTS * 16] = { 0 };
	int ret;

	ret = himax_mcu_register_write(ts, HIMAX_CMD_SLOT_ADDR, zero, sizeof(zero));
	if (!ret)
		ret = himax_mcu_register_write(ts, HIMAX_CMD_PTR_ADDR, zero, HIMAX_REG_SZ);
	return ret;
}

static int himax_send_command(struct himax_ts_data *ts, u8 cmd, u8 param)
{
	u32 addr = HIMAX_CMD_SLOT_ADDR + 16 * ts->cmd_slot;
	u8 pkt[16] = { 0xa8, 0x8a, cmd, 0, param };
	u8 back[16];
	u32 sum = 0;
	int i, ret;

	for (i = 0; i < 14; i += 2)
		sum += get_unaligned_le16(pkt + i);
	put_unaligned_le16(-sum, pkt + 14);
	pkt[0] = 0;
	pkt[1] = 0;
	ret = himax_mcu_register_write(ts, addr, pkt, sizeof(pkt));
	if (!ret) {
		pkt[0] = 0xa8;
		pkt[1] = 0x8a;
		ret = himax_mcu_register_write(ts, addr, pkt, HIMAX_REG_SZ);
	}
	if (!ret)
		ret = himax_mcu_register_read(ts, addr, back, sizeof(back));
	if (ret) {
		dev_warn_ratelimited(ts->dev, "command %#x failed: %d\n", cmd, ret);
		return ret;
	}
	ts->cmd_slot = (ts->cmd_slot + 1) % HIMAX_CMD_SLOTS;
	return 0;
}

/*
 * IDLE: with nothing on the panel for idle_ms the IC is asked to drop to its
 * slow IDLE scan, in which it sends a frame every three seconds or so and
 * wakes up by itself when a finger or the pen comes.  A frame is quiet
 * without a zone, a track or the firmware's finger flag.  The pen leaves no
 * trace in the master's frames, so the slave's driver reports pen use, and
 * for HIMAX_PEN_IDLE_HOLD_MS after it IDLE is not requested, as by the
 * vendor's Windows software.
 *
 * While the IC keeps scanning, enter-IDLE is sent again every
 * HIMAX_IDLE_RETRY_MS, HIMAX_IDLE_MAX_REQUESTS times in all.  If the IC still
 * scans HIMAX_IDLE_GIVE_UP_MS after the last one, or wakes up again with
 * nothing on the panel, the wait starts over and it is asked again idle_ms
 * later.  Times rather than frame counts, so this holds at any scan rate.
 *
 * The pen driver is told IDLE while the frames say so, and from the first
 * enter-IDLE on (the slave slows down at once, while the master can send a
 * few more frames as before) until the panel is touched, the IC wakes up or
 * the wait starts over.
 */
#define HIMAX_PEN_IDLE_HOLD_MS		3000
#define HIMAX_IDLE_RETRY_MS		100
#define HIMAX_IDLE_MAX_REQUESTS		8
#define HIMAX_IDLE_GIVE_UP_MS		1000

static void himax_idle_set(struct himax_ts_data *ts, u8 state)
{
	ts->idle_state = state;
	atomic_set(&himax_cascade_idle, ts->ic_idle || state >= HIMAX_IDLE_ASKED);
}

/* Every init resets the IC: it scans again, and commands start at slot 0. */
static void himax_idle_reset(struct himax_ts_data *ts)
{
	ts->cmd_slot = 0;
	ts->idle_requests = 0;
	ts->ic_idle = false;
	himax_idle_set(ts, HIMAX_IDLE_BUSY);
}

/* Restart the wait for idle_ms of quiet frames from now. */
static void himax_idle_wait(struct himax_ts_data *ts, s32 ms)
{
	ts->idle_requests = 0;
	ts->idle_at = jiffies + msecs_to_jiffies(ms);
	himax_idle_set(ts, HIMAX_IDLE_WAIT);
}

static void himax_idle_update(struct himax_ts_data *ts, bool idle, bool quiet)
{
	struct hx_algo *algo = ts->algo;
	unsigned long pen = atomic_long_read(&himax_cascade_pen_seen);
	s32 ms = algo->idle_ms;
	unsigned int next;

	ts->ic_idle = idle;
	if (idle)
		algo->stats.idle_frames++;
	if (pen && time_before(jiffies, pen + msecs_to_jiffies(HIMAX_PEN_IDLE_HOLD_MS)))
		quiet = false;
	if (!quiet) {
		himax_idle_set(ts, HIMAX_IDLE_BUSY);
		return;
	}
	if (idle) {
		himax_idle_set(ts, HIMAX_IDLE_ON);
		return;
	}
	if (ms <= 0) {
		himax_idle_set(ts, HIMAX_IDLE_BUSY);
		return;
	}
	/* quiet and scanning: just quiet, or awake again by itself */
	if (ts->idle_state == HIMAX_IDLE_BUSY || ts->idle_state == HIMAX_IDLE_ON) {
		himax_idle_wait(ts, ms);
		return;
	}
	if (time_before(jiffies, ts->idle_at))
		return;
	if (ts->idle_requests >= HIMAX_IDLE_MAX_REQUESTS) {
		himax_idle_wait(ts, ms);
		return;
	}
	ts->idle_requests++;
	next = ts->idle_requests < HIMAX_IDLE_MAX_REQUESTS ?
	       HIMAX_IDLE_RETRY_MS : HIMAX_IDLE_GIVE_UP_MS;
	ts->idle_at = jiffies + msecs_to_jiffies(next);
	if (himax_send_command(ts, HIMAX_CMD_ENTER_IDLE, 0))
		return;
	algo->stats.idle_cmds++;
	himax_idle_set(ts, HIMAX_IDLE_ASKED);
}

static void himax_report_tracked_state(struct himax_ts_data *ts, bool report_on)
{
	s32 x, y;
	int i;

	if (!ts->algo || !ts->input_dev)
		return;

	for (i = 0; i < HIMAX_MAX_TOUCH; i++) {
		bool on = report_on && ts->algo->tracks[i].active &&
			  ts->algo->tracks[i].debounce == 0;

		input_mt_slot(ts->input_dev, i);
		input_mt_report_slot_state(ts->input_dev,
					   ts->algo->tracks[i].palm ?
					   MT_TOOL_PALM : MT_TOOL_FINGER, on);
		if (!on)
			continue;

		hx_track_report_pos(ts->algo, &ts->algo->tracks[i], &x, &y);
		touchscreen_report_pos(ts->input_dev, &ts->props, x, y, true);
		if (!disable_pressure) {
			s32 scale = ts->algo->coord_scale ?: 1;

			if (ts->algo->pressure_enabled) {
				u32 sig = ts->algo->tracks[i].signal_sum;
				s32 major = min_t(s32, int_sqrt(sig >> 4) * 4,
						  255);

				input_report_abs(ts->input_dev,
						 ABS_MT_TOUCH_MAJOR,
						 major * scale);
				input_report_abs(ts->input_dev, ABS_MT_PRESSURE,
						 clamp_t(s32, ts->algo->tracks[i].signal_sum >> 2, 0, 4095));
			} else {
				input_report_abs(ts->input_dev,
						 ABS_MT_TOUCH_MAJOR, scale);
				input_report_abs(ts->input_dev, ABS_MT_PRESSURE, 4095);
			}
		}
	}

	/*
	 * Also emit single-touch pointer emulation so compositors that still
	 * key parts of their touchscreen handling off ABS_X/ABS_Y or BTN_TOUCH
	 * observe a coherent state across suspend/resume.
	 */
	input_mt_report_pointer_emulation(ts->input_dev, true);
	input_mt_sync_frame(ts->input_dev);
	input_sync(ts->input_dev);
}

/* Byte offset into the SPI event buffer where the raw capacitance grid starts. */
#define OFST 4

static irqreturn_t himax_ts_thread(int irq, void *data)
{
	struct himax_ts_data *ts = data;
	u16 *ptr = (u16 *)(ts->event_buf + OFST);
	struct hx_algo *algo = ts->algo;
	struct input_mt_pos pos[HIMAX_MAX_TOUCH];
	int cnt;
	int stable_cnt;
	bool report_on = true;
	irqreturn_t irq_ret = IRQ_HANDLED;

	mutex_lock(&ts->op_lock);
	if (!algo) {
		irq_ret = IRQ_NONE;
		goto out_unlock;
	}

	if (hx83121a_gaokun_read_event_stack(ts)) {
		dev_err_ratelimited(ts->dev, "failed to get touch data!\n");
		algo->stats.frames_read_err++;
		if (++ts->bad_frames >= HIMAX_BAD_FRAME_LIMIT)
			himax_frame_recover(ts, "event stack reads keep failing");
		goto out_unlock;
	}

	/*
	 * A frame that fails the checks is dropped whole: no baseline update,
	 * the touches stay as they were, nothing is reported.
	 */
	if (ts->frame_checks) {
		if (!himax_frame_valid(ts->event_buf)) {
			algo->stats.frames_bad++;
			himax_frame_rejected(ts, false, "frames keep failing the checksum");
			goto out_unlock;
		}
		if (himax_frame_status(ts->event_buf, HIMAX_STATUS_FW_RESET)) {
			algo->stats.fw_resets++;
			himax_frame_rejected(ts, true, "the touch firmware restarted");
			goto out_unlock;
		}
		ts->check_recoveries = 0;
	}
	ts->bad_frames = 0;

	// dump_frame((void *)ptr - OFST, true);

	/*
	 * The firmware's own touch report follows the grid: in the 128 words
	 * after it, words 54 and 55 (the EGoTouchRev service's touchX/touchY)
	 * read 0xff in their low bytes while it sees no finger.  The adaptive
	 * baseline can use that (baseline_fw_finger).
	 */
	{
		const u8 *fw = ts->event_buf + OFST + HX_PIXELS * 2;

		algo->fw_finger =
			(get_unaligned_le16(fw + 54 * 2) & 0xff) != 0xff ||
			(get_unaligned_le16(fw + 55 * 2) & 0xff) != 0xff;
		if (algo->fw_finger)
			algo->stats.fw_finger_frames++;
	}

	hx_preprocess_frame(algo, ptr);
	himax_cascade_frame_update(ts);
	/* dump_frame(algo); */

	hx_detect_macro_zones(algo);
	hx_reject_palms(algo);
	hx_hand_update(algo);
	hx_detect_peaks(algo);
	hx_hand_filter(algo);
	hx_expand_and_resolve(algo, pos, &cnt);
	hx_track_contacts(algo, pos, cnt);
	stable_cnt = hx_count_stable_tracks(algo);
	if (stable_cnt > 0) {
		algo->stats.frames_reported++;
		if (stable_cnt > algo->stats.max_contacts)
			algo->stats.max_contacts = stable_cnt;
	}

	/* Not final results, touchscreen_report_pos will handle this (x-y swap, y invert) */
	for (int i = 0; i < HIMAX_MAX_TOUCH; ++i) {
		if (!(algo->tracks[i].active && algo->tracks[i].debounce == 0))
			continue;
		dev_dbg(ts->dev, "slot %d x-y: %d, %d\n", i,
			algo->tracks[i].x, algo->tracks[i].y);
	}

	if (stable_cnt > 0 && !algo->touch_active) {
		algo->touch_start_frames++;
		if (algo->touch_start_frames < algo->track_start_debounce)
			report_on = false;
		else
			algo->touch_active = true;
	} else if (stable_cnt == 0) {
		algo->touch_start_frames = 0;
		algo->touch_active = false;
	}

	/* the coordinates reported here can be inspected with evtest */
	himax_report_tracked_state(ts, report_on);

	{
		bool idle = himax_frame_status(ts->event_buf, HIMAX_STATUS_IDLE) == 1;
		bool quiet = !algo->fw_finger && !algo->zone_count;

		for (int i = 0; i < HIMAX_MAX_TOUCH && quiet; i++)
			quiet = !algo->tracks[i].active;
		himax_idle_update(ts, idle, quiet);
	}

out_unlock:
	mutex_unlock(&ts->op_lock);
	return irq_ret;
}

static int himax_mcu_assign_sorting_mode(struct himax_ts_data *ts, u8 *tmp_data_in)
{
	int ret;
	u8 rdata[4];
	u32 retry_cnt;
	const u32 retry_limit = 3;

	for (retry_cnt = 0; retry_cnt < retry_limit; retry_cnt++) {
		ret = himax_mcu_register_write(ts, HIMAX_DSRAM_ADDR_SORTING_MODE_EN,
					       tmp_data_in, HIMAX_REG_SZ);
		if (ret < 0) {
			dev_err(ts->dev, "%s: write sorting mode fail\n", __func__);
			return ret;
		}
		usleep_range(1000, 1100);
		ret = himax_mcu_register_read(ts, HIMAX_DSRAM_ADDR_SORTING_MODE_EN,
					      rdata, HIMAX_REG_SZ);
		if (ret < 0) {
			dev_err(ts->dev, "%s: read sorting mode fail\n", __func__);
			return ret;
		}

		if (!memcmp(tmp_data_in, rdata, HIMAX_REG_SZ))
			return 0;
	}
	dev_err(ts->dev, "%s: fail to write sorting mode\n", __func__);

	return -EINVAL;
}

/*
 * Tell FW not to reload data from flash. It needs to be
 * set before FW start running.
 */
static int himax_disable_fw_reload(struct himax_ts_data *ts)
{
	union himax_dword_data data = {
		/*
		 * HIMAX_DSRAM_ADDR_FLASH_RELOAD: 0x10007f00
		 * 0x10007f00 <= 0x9aa9, let FW know there's no flash
		 *            <= 0x5aa5, there has flash, but not reload
		 *            <= 0x0000, there has flash, and reload
		 */
		.dword = cpu_to_le32(0x5aa5) // TODO: handle it for zf
	};

	return himax_mcu_register_write(ts, HIMAX_DSRAM_ADDR_FLASH_RELOAD, data.byte, 4);
}

static int himax_mcu_power_on_init(struct himax_ts_data *ts)
{
	int ret;
	u32 retry_cnt;
	const u32 retry_limit = 30;
	union himax_dword_data data;

	data.dword = cpu_to_le32(HIMAX_DATA_CLEAR);
	/* Initial sorting mode password to normal mode */
	ret = himax_mcu_assign_sorting_mode(ts, data.byte); // not needed on gaokun3
	if (ret < 0) {
		dev_err(ts->dev, "%s: assign sorting mode fail\n", __func__);
		return ret;
	}

	/* N frame initial */ // not needed on gaokun3
	/* reset N frame back to default value 1 for normal mode */
	data.dword = cpu_to_le32(1);
	ret = himax_mcu_register_write(ts, HIMAX_DSRAM_ADDR_SET_NFRAME, data.byte, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: set N frame fail\n", __func__);
		return ret;
	}

	/* Initial FW reload status */ // required
	data.dword = cpu_to_le32(HIMAX_DATA_CLEAR);
	ret = himax_mcu_register_write(ts, HIMAX_DSRAM_ADDR_2ND_FLASH_RELOAD, data.byte, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: initial FW reload status fail\n", __func__);
		return ret;
	}

	ret = himax_sense_on(ts, false); // required
	if (ret < 0) {
		dev_err(ts->dev, "%s: sense on fail\n", __func__);
		return ret;
	}

	dev_info(ts->dev, "%s: waiting for FW reload data\n", __func__);
	for (retry_cnt = 0; retry_cnt < retry_limit; retry_cnt++) {
		ret = himax_mcu_register_read(ts, HIMAX_DSRAM_ADDR_2ND_FLASH_RELOAD, data.byte, 4);
		if (ret < 0) {
			dev_err(ts->dev, "%s: read FW reload status fail\n", __func__);
			return ret;
		}

		// use all 4 bytes to compare
		if (le32_to_cpu(data.dword) == HIMAX_DSRAM_DATA_FW_RELOAD_DONE) {
			dev_info(ts->dev, "%s: FW reload done\n", __func__);
			break;
		}
		dev_info(ts->dev, "%s: wait FW reload %u times\n", __func__, retry_cnt + 1);

		usleep_range(10000, 11000);
	}

	if (retry_cnt == retry_limit) {
		dev_err(ts->dev, "%s: FW reload fail!\n", __func__);
		return -EINVAL;
	}

	/* RawOut select for this panel configuration. */
	data.dword = cpu_to_le32(0xf6);
	ret = himax_mcu_register_write(ts, HIMAX_HX83121A_DSRAM_ADDR_RAW_OUT_SEL, data.byte, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: set RawOut select fail\n", __func__);
		return ret;
	}

	return 0;
}

static int himax_mcu_check_crc(struct himax_ts_data *ts, u32 start_addr,
			       int reload_length, u32 *crc_result)
{
	int ret;
	int length = reload_length / HIMAX_REG_SZ;
	u32 retry_cnt;
	const u32 retry_limit = 100;
	union himax_dword_data data, addr;

	addr.dword = cpu_to_le32(start_addr);
	ret = himax_mcu_register_write(ts, HIMAX_REG_ADDR_RELOAD_ADDR_FROM, addr.byte, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: write reload start address fail\n", __func__);
		return ret;
	}

	data.word[1] = cpu_to_le16(HIMAX_REG_DATA_RELOAD_PASSWORD);
	data.word[0] = cpu_to_le16(length);
	ret = himax_mcu_register_write(ts, HIMAX_REG_ADDR_RELOAD_ADDR_CMD_BEAT, data.byte, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: write reload length and password fail!\n", __func__);
		return ret;
	}

	ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_RELOAD_ADDR_CMD_BEAT, data.byte, 4);
	if (ret < 0) {
		dev_err(ts->dev, "%s: read reload length and password fail!\n", __func__);
		return ret;
	}

	if (le16_to_cpu(data.word[0]) != length) {
		dev_err(ts->dev, "%s: length verify failed!\n", __func__);
		return -EINVAL;
	}

	for (retry_cnt = 0; retry_cnt < retry_limit; retry_cnt++) {
		ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_RELOAD_STATUS, data.byte, 4);
		if (ret < 0) {
			dev_err(ts->dev, "%s: read reload status fail!\n", __func__);
			return ret;
		}

		data.dword = le32_to_cpu(data.dword);
		if ((data.byte[0] & HIMAX_REG_DATA_RELOAD_DONE) != HIMAX_REG_DATA_RELOAD_DONE) {
			ret = himax_mcu_register_read(ts, HIMAX_REG_ADDR_RELOAD_CRC32_RESULT,
						      data.byte, HIMAX_REG_SZ);
			if (ret < 0) {
				dev_err(ts->dev, "%s: read crc32 result fail!\n", __func__);
				return ret;
			}
			*crc_result = le32_to_cpu(data.dword);
			return 0;
		}

		dev_info(ts->dev, "%s: Waiting for HW ready!\n", __func__);
		usleep_range(1000, 1100);
	}

	dev_err(ts->dev, "%s: read FW status fail\n", __func__);
	return -EINVAL;
}

/* -------------------------------------------------------------------------- */
static void himax_algo_free(void *algo)
{
	kvfree(algo);
}

static int himax_spi_probe(struct spi_device *spi)
{
	int ret;
	struct himax_ts_data *ts;

	ts = devm_kzalloc(&spi->dev, sizeof(struct himax_ts_data), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->dev = &spi->dev;

	ts->gpiod_rst = devm_gpiod_get_optional(ts->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->gpiod_rst)) {
		dev_err(ts->dev, "%s: gpio-rst value is not valid\n", __func__);
		return -EIO;
	}

	spi->bits_per_word = 8;
	spi->mode = SPI_MODE_3;
	spi->cs_setup.value = HIMAX_SPI_CS_SETUP_TIME;

	ts->spi = spi;
	ts->frame_checks = true;
	/*
	 * spi_xfer_max_sz is the largest *total* SPI transfer, header
	 * included, so max_trunk_sz (which subtracts the header) came out
	 * three bytes short of one event stack.  Every frame was therefore
	 * fetched as two transfers: 5129 bytes plus a 3-byte tail that
	 * lands past the capacitance grid and is never read.  Give the
	 * buffer room for the header so one transfer covers the stack.
	 */
	ts->spi_xfer_max_sz = HIMAX_HX83121A_FULL_STACK_SZ + HIMAX_BUS_R_HLEN;
	ts->xfer_buf_sz = ts->spi_xfer_max_sz;
	ts->event_buf_sz = HIMAX_HX83121A_FULL_STACK_SZ;
	ts->xfer_buf = devm_kzalloc(ts->dev, ts->xfer_buf_sz, GFP_KERNEL);
	if (!ts->xfer_buf)
		return -ENOMEM;

	ts->event_buf = devm_kzalloc(ts->dev, ts->event_buf_sz, GFP_KERNEL);
	if (!ts->event_buf)
		return -ENOMEM;

	/* ~95 KB: too large to ask kmalloc for in one piece. */
	ts->algo = kvzalloc(sizeof(*ts->algo), GFP_KERNEL);
	if (!ts->algo)
		return -ENOMEM;
	ret = devm_add_action_or_reset(ts->dev, himax_algo_free, ts->algo);
	if (ret)
		return ret;
	hx_algo_init_defaults(ts->algo);
	/*
	 * With the TOUCH_MAJOR/PRESSURE axes registered, reporting the constants
	 * (1 and 4095) that pressure_enabled=false selects is never what anyone
	 * wants -- every contact becomes a needle point.  Follow the axes: report
	 * real values whenever the axes exist.  Still writable through sysfs.
	 */
	ts->algo->pressure_enabled = !disable_pressure;

	spin_lock_init(&ts->irq_lock);
	mutex_init(&ts->op_lock);
	INIT_DELAYED_WORK(&ts->panel_reinit_work, himax_panel_reinit_work);
	dev_set_drvdata(&spi->dev, ts);
	spi_set_drvdata(spi, ts);

	ret = himax_input_dev_config(ts);
	if (ret) {
		dev_err(ts->dev, "input device set failed\n");
		return ret;
	}

	ret = devm_request_threaded_irq(ts->dev, ts->spi->irq, NULL,
					himax_ts_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"himax-spi-ts", ts);
	if (ret) {
		dev_err(ts->dev, "request irq failed. ret=%d\n", ret);
		return ret;
	}

	ret = device_create_file(ts->dev, &dev_attr_inplace_reset);
	if (ret) {
		dev_err(ts->dev, "failed to create inplace_reset sysfs attribute\n");
		return ret;
	}

	ret = devm_device_add_group(ts->dev, &hx_algo_attr_group);
	if (ret) {
		dev_err(ts->dev, "failed to create algo sysfs group\n");
		device_remove_file(ts->dev, &dev_attr_inplace_reset);
		return ret;
	}

	/*
	 * Tie the debugfs tree to the device with devm rather than unwinding it
	 * by hand.  devm_drm_panel_add_follower() below can return -EPROBE_DEFER
	 * (that is why the existing error path uses dev_err_probe()), and a
	 * hand-rolled create-here / remove-in-.remove() pair leaks the dentry on
	 * that path.  Worse, the retry then finds the directory name already
	 * taken: debugfs_create_dir() returns -EEXIST, debugfs_create_file()
	 * quietly does nothing with that error pointer, and the driver comes up
	 * with no diagnostic interface at all and nothing said so.
	 */
	ts->dbg_dir = debugfs_create_dir("himax-hx83121a", NULL);
	ret = devm_add_action_or_reset(ts->dev, himax_debugfs_release,
				      ts->dbg_dir);
	if (ret) {
		device_remove_file(ts->dev, &dev_attr_inplace_reset);
		return ret;
	}
	debugfs_create_file("frame_raw", 0400, ts->dbg_dir, ts,
			    &himax_dbg_raw_fops);
	debugfs_create_file("frame", 0400, ts->dbg_dir, ts,
			    &himax_dbg_out_fops);

	ts->panel_follower.funcs = &himax_panel_follower_funcs;
	ret = devm_drm_panel_add_follower(ts->dev, &ts->panel_follower);
	if (ret) {
		device_remove_file(ts->dev, &dev_attr_inplace_reset);
		return dev_err_probe(ts->dev, ret,
				     "failed to register panel follower\n");
	}

	return 0;
}

static void himax_spi_remove(struct spi_device *spi)
{
	struct himax_ts_data *ts = spi_get_drvdata(spi);

	cancel_delayed_work_sync(&ts->panel_reinit_work);

	himax_lock(ts);
	ts->shutting_down = true;
	ts->panel_enabled = false;
	ts->panel_prepared = false;
	device_remove_file(ts->dev, &dev_attr_inplace_reset);
	himax_power_down(ts);
	himax_unlock(ts);
}

static const struct spi_device_id himax_spi_ids[] = {
	{ .name = "hx83121a-ts" },
	{ .name = "hx83121a" },
	{ },
};
MODULE_DEVICE_TABLE(spi, himax_spi_ids);

static const struct of_device_id himax_spi_of_match[] = {
	{ .compatible = "himax,hx83121a-ts" },
	{ .compatible = "himax,hx83121a" },
	{ }
};
MODULE_DEVICE_TABLE(of, himax_spi_of_match);

static struct spi_driver himax_spi_driver = {
	.driver = {
		.name = "himax-spi",
		.of_match_table = himax_spi_of_match,
	},
	.probe = himax_spi_probe,
	.remove = himax_spi_remove,
	.id_table = himax_spi_ids,
};
module_spi_driver(himax_spi_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Pengyu Luo <mitltlatltl@gmail.com>");
MODULE_DESCRIPTION("Himax HX83121A SPI touchscreen driver");
