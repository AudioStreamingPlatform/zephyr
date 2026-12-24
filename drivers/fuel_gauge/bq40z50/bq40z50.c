/**
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT ti_bq40z50

#include "bq40z50.h"

#include <zephyr/kernel.h>
#include <zephyr/drivers/fuel_gauge.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/fuel_gauge/bq40z50.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <errno.h>

LOG_MODULE_REGISTER(BQ40Z50);

/* MAC commands */
#define BQ40Z50_MAC_CMD_DEVICE_TYPE  0X0001
#define BQ40Z50_MAC_CMD_FIRMWARE_VER 0X0002
#define BQ40Z50_MAC_CMD_SHUTDOWNMODE 0X0010
#define BQ40Z50_MAC_CMD_SLEEPMODE    0X0011
#define BQ40Z50_MAC_CMD_GAUGING      0X0021
#define BQ40Z50_MAC_CMD_DEVICE_RESET 0X0041

/* first byte is the length of the data received from the block access and the next two bytes are
 * the cmd.
 */
#define BQ40Z50_MAC_META_DATA_LEN    3
#define BQ40Z50_FIRMWARE_VERSION_LEN 11

#define BQ40Z50_LEN_BYTE      1
#define BQ40Z50_LEN_HALF_WORD 2
#define BQ40Z50_LEN_WORD      4

/* Bit 14 of Operational status (0x54) is XCHG (charging disabled) */
#define BQ40Z50_OPERATION_STATUS_XCHG_BIT 14

struct bq40z50_config {
	struct i2c_dt_spec i2c;
	uint8_t retry_count;
	bool exit_shutdown_on_init;
};

struct bq40z50_data {
	uint8_t major_version;
	uint8_t minor_version;
};

static int bq40z50_transfer(const struct device *dev, struct i2c_msg *msgs, uint8_t num_msgs)
{
	const struct bq40z50_config *cfg = dev->config;
	int ret = i2c_transfer_dt(&cfg->i2c, msgs, num_msgs);

	for (uint8_t retry = 0; ret != 0 && retry < cfg->retry_count; retry++) {
		LOG_DBG("transfer failed: %d, retrying", ret);
		ret = i2c_transfer_dt(&cfg->i2c, msgs, num_msgs);
	}
	return ret;
}

static int bq40z50_i2c_read(const struct device *dev, uint8_t reg_addr, uint8_t *value, size_t len)
{
	struct i2c_msg msgs[] = {
		{.buf = &reg_addr, .len = sizeof(reg_addr), .flags = I2C_MSG_WRITE},
		{.buf = value, .len = len, .flags = I2C_MSG_RESTART | I2C_MSG_READ | I2C_MSG_STOP},
	};
	int ret = bq40z50_transfer(dev, msgs, ARRAY_SIZE(msgs));

	if (ret) {
		LOG_ERR("read failed for address %d: %d", reg_addr, ret);
	}
	return ret;
}

static int bq40z50_i2c_write(const struct device *dev, uint8_t reg_addr, uint8_t *value, size_t len)
{
	struct i2c_msg msgs[] = {
		{.buf = &reg_addr, .len = sizeof(reg_addr), .flags = I2C_MSG_WRITE},
		{.buf = value, .len = len, .flags = I2C_MSG_WRITE | I2C_MSG_STOP},
	};
	int ret = bq40z50_transfer(dev, msgs, ARRAY_SIZE(msgs));

	if (ret) {
		LOG_ERR("write failed for address %d: %d", reg_addr, ret);
	}
	return ret;
}

/* Read an SMBus string block, as in the sbs_gauge_* structs: its length, then the characters */
static int bq40z50_read_string(const struct device *dev, uint8_t reg_addr, uint8_t *block,
			       size_t size)
{
	const size_t max_len = size - BQ40Z50_LEN_BYTE;
	int ret = bq40z50_i2c_read(dev, reg_addr, block, size);

	if (ret) {
		return ret;
	}

	block[0] = MIN(block[0], max_len);
	/* A string that fills the block has no terminator, only its length */
	if (block[0] < max_len) {
		block[BQ40Z50_LEN_BYTE + block[0]] = '\0';
	}
	return 0;
}

static int bq40z50_i2c_write_mfr_blk_access(const struct device *dev, uint16_t cmd, uint8_t *value,
					    size_t len)
{
	/* Manufacturer Block Access (0x44) is standard for bq40zxy family.*/
	uint8_t mac_cmd = BQ40Z50_MANUFACTURERBLOCKACCESS;
	struct i2c_msg msg[4];
	uint8_t total_len = sizeof(cmd) + len;

	/* As per Datasheet, use SMBus block protocol to write/read using
	 * Manufacturer Block Access (0x44).
	 * SMBus block write requires writing command followed by number of
	 * bytes that will follow and then actual bytes to write.
	 */
	msg[0].buf = &mac_cmd;
	msg[0].len = 1U;
	msg[0].flags = I2C_MSG_WRITE;

	msg[1].buf = &total_len;
	msg[1].len = 1U;
	msg[1].flags = I2C_MSG_WRITE;

	msg[2].buf = (uint8_t *)&cmd;
	msg[2].len = sizeof(cmd);
	msg[2].flags = I2C_MSG_WRITE;

	msg[3].buf = value;
	msg[3].len = len;
	msg[3].flags = I2C_MSG_WRITE | I2C_MSG_STOP;

	/* For battery cutoff, we only need to send the command. */
	int ret = bq40z50_transfer(dev, msg, ((value == NULL) ? 3 : 4));

	if (ret) {
		LOG_ERR("block access write failed: %d", ret);
	}
	return ret;
}

static int bq40z50_battery_cutoff(const struct device *dev)
{
	int ret = 0;

	/*
	 * As per TRM (RevB.) (section 14.1.10), in order to enter shutdown mode
	 * we need to send BQ40Z50_MAC_CMD_SHUTDOWNMODE command twice irrespective of access mode.
	 * The first command will arm the shutdown sequence and second command will confirm it.
	 */

	ret = bq40z50_i2c_write_mfr_blk_access(dev, (uint16_t)BQ40Z50_MAC_CMD_SHUTDOWNMODE, NULL,
					       0);

	ret |= bq40z50_i2c_write_mfr_blk_access(dev, (uint16_t)BQ40Z50_MAC_CMD_SHUTDOWNMODE, NULL,
						0);
	return ret;
}

static int bq40z50_get_buffer_prop(const struct device *dev, fuel_gauge_prop_t prop_type, void *dst,
				   size_t dst_len)
{
	int ret = 0;

	if (dst == NULL) {
		return -EINVAL;
	}

	switch (prop_type) {
	case FUEL_GAUGE_MANUFACTURER_NAME:
		if (dst_len == sizeof(struct sbs_gauge_manufacturer_name)) {
			ret = bq40z50_read_string(dev, BQ40Z50_MANUFACTURERNAME, dst, dst_len);
		} else {
			ret = -EINVAL;
		}
		break;

	case FUEL_GAUGE_DEVICE_NAME:
		if (dst_len == sizeof(struct sbs_gauge_device_name)) {
			ret = bq40z50_read_string(dev, BQ40Z50_DEVICENAME, dst, dst_len);
		} else {
			ret = -EINVAL;
		}
		break;

	case FUEL_GAUGE_DEVICE_CHEMISTRY:
		if (dst_len == sizeof(struct sbs_gauge_device_chemistry)) {
			ret = bq40z50_read_string(dev, BQ40Z50_DEVICECHEMISTRY, dst, dst_len);
		} else {
			ret = -EINVAL;
		}
		break;

	case FUEL_GAUGE_BQ40Z50_MANUFACTURE_DATE: {
		uint8_t date[BQ40Z50_LEN_HALF_WORD];

		if (dst_len != sizeof(uint16_t)) {
			ret = -EINVAL;
			break;
		}
		ret = bq40z50_i2c_read(dev, BQ40Z50_MANUFACTURERDATE, date, sizeof(date));
		if (ret == 0) {
			*(uint16_t *)dst = sys_get_le16(date);
		}
		break;
	}

	case FUEL_GAUGE_BQ40Z50_OPERATION_STATUS: {
		/* Block: the byte count, then the flags */
		uint8_t status[BQ40Z50_LEN_BYTE + BQ40Z50_LEN_WORD];

		if (dst_len != sizeof(uint32_t)) {
			ret = -EINVAL;
			break;
		}
		ret = bq40z50_i2c_read(dev, BQ40Z50_OPERATIONSTATUS, status, sizeof(status));
		if (ret == 0 && status[0] != BQ40Z50_LEN_WORD) {
			ret = -EIO;
		}
		if (ret == 0) {
			*(uint32_t *)dst = sys_get_le32(&status[1]);
		}
		break;
	}

	default:
		ret = -ENOTSUP;
		break;
	}
	return ret;
}

static int bq40z50_set_prop(const struct device *dev, fuel_gauge_prop_t prop,
			    union fuel_gauge_prop_val val)
{
	int ret = 0;

	switch (prop) {
	case FUEL_GAUGE_SBS_REMAINING_CAPACITY_ALARM:
		ret = bq40z50_i2c_write(dev, BQ40Z50_REMAININGCAPACITYALARM,
					(uint8_t *)&val.sbs_remaining_capacity_alarm,
					sizeof(val.sbs_remaining_capacity_alarm));
		break;

	case FUEL_GAUGE_SBS_REMAINING_TIME_ALARM_MINS:
		ret = bq40z50_i2c_write(dev, BQ40Z50_REMAININGTIMEALARM,
					(uint8_t *)&val.sbs_remaining_time_alarm_mins,
					sizeof(val.sbs_remaining_time_alarm_mins));
		break;

	case FUEL_GAUGE_SBS_MODE:
		ret = bq40z50_i2c_write(dev, BQ40Z50_BATTERYMODE, (uint8_t *)&val.sbs_mode,
					sizeof(val.sbs_mode));
		break;

	case FUEL_GAUGE_SBS_ATRATE:
		ret = bq40z50_i2c_write(dev, BQ40Z50_ATRATE, (uint8_t *)&val.sbs_at_rate,
					sizeof(val.sbs_at_rate));
		break;

	case FUEL_GAUGE_SBS_MFR_ACCESS:
		ret = bq40z50_i2c_write(dev, BQ40Z50_MANUFACTURERACCESS,
					(uint8_t *)&val.sbs_mfr_access_word,
					sizeof(val.sbs_mfr_access_word));
		break;
	default:
		ret = -ENOTSUP;
		break;
	}

	return ret;
}

static int bq40z50_get_prop(const struct device *dev, fuel_gauge_prop_t prop,
			    union fuel_gauge_prop_val *val)
{
	int ret = 0;
	uint16_t tmp_val = 0;

	switch (prop) {
	case FUEL_GAUGE_AVG_CURRENT_UA:
		ret = bq40z50_i2c_read(dev, BQ40Z50_AVERAGECURRENT, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		/* convert mA to uA */
		val->avg_current_ua = (int16_t)tmp_val * 1000;
		break;

	case FUEL_GAUGE_CURRENT_UA:
		ret = bq40z50_i2c_read(dev, BQ40Z50_CURRENT, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		/* convert mA to uA */
		val->current_ua = (int16_t)tmp_val * 1000;
		break;

	case FUEL_GAUGE_CHARGE_CUTOFF:
		ret = bq40z50_i2c_read(dev, BQ40Z50_MANUFACTURERACCESS, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->cutoff = IS_BIT_SET(tmp_val, BQ40Z50_OPERATION_STATUS_XCHG_BIT);
		break;

	case FUEL_GAUGE_CYCLE_COUNT:
		ret = bq40z50_i2c_read(dev, BQ40Z50_CYCLECOUNT, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->cycle_count = tmp_val;
		break;

	case FUEL_GAUGE_FULL_CHARGE_CAPACITY_UAH:
		ret = bq40z50_i2c_read(dev, BQ40Z50_FULLCHARGECAPACITY, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		/* convert mAh to uAh */
		val->full_charge_capacity_uah = tmp_val * 1000;
		break;

	case FUEL_GAUGE_REMAINING_CAPACITY_UAH:
		ret = bq40z50_i2c_read(dev, BQ40Z50_REMAININGCAPACITY, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		/* convert mAh to uAh */
		val->remaining_capacity_uah = tmp_val * 1000;
		break;

	case FUEL_GAUGE_RUNTIME_TO_EMPTY_MINS:
		ret = bq40z50_i2c_read(dev, BQ40Z50_RUNTIMETOEMPTY, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->runtime_to_empty_mins = tmp_val;
		break;

	case FUEL_GAUGE_PRESENT_STATE: {
		const struct bq40z50_config *cfg = dev->config;

		/* The pack ACKs its address while it is connected. No retries: a NACK is
		 * the answer when it is not.
		 */
		val->present_state = i2c_write_dt(&cfg->i2c, NULL, 0) == 0;
		break;
	}

	case FUEL_GAUGE_RUNTIME_TO_FULL_MINS:
		ret = bq40z50_i2c_read(dev, BQ40Z50_AVERAGETIMETOFULL, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->runtime_to_full_mins = tmp_val;
		break;

	case FUEL_GAUGE_SBS_MFR_ACCESS:
		ret = bq40z50_i2c_read(dev, BQ40Z50_MANUFACTURERACCESS, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->sbs_mfr_access_word = tmp_val;
		break;

	case FUEL_GAUGE_ABSOLUTE_STATE_OF_CHARGE_PCT:
		ret = bq40z50_i2c_read(dev, BQ40Z50_ABSOLUTESTATEOFCHARGE, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_BYTE);
		val->absolute_state_of_charge_pct = tmp_val;
		break;

	case FUEL_GAUGE_RELATIVE_STATE_OF_CHARGE_PCT:
		ret = bq40z50_i2c_read(dev, BQ40Z50_RELATIVESTATEOFCHARGE, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_BYTE);
		val->relative_state_of_charge_pct = tmp_val;
		break;

	case FUEL_GAUGE_TEMPERATURE_DK:
		ret = bq40z50_i2c_read(dev, BQ40Z50_TEMPERATURE, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->temperature_dk = tmp_val;
		break;

	case FUEL_GAUGE_VOLTAGE_UV:
		ret = bq40z50_i2c_read(dev, BQ40Z50_VOLTAGE, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		/* change mV to uV */
		val->voltage_uv = tmp_val * 1000;
		break;

	case FUEL_GAUGE_SBS_MODE:
		ret = bq40z50_i2c_read(dev, BQ40Z50_BATTERYMODE, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->sbs_mode = tmp_val;
		break;

	case FUEL_GAUGE_CHARGE_CURRENT_UA:
		ret = bq40z50_i2c_read(dev, BQ40Z50_CHARGINGCURRENT, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		/* change mA to uA */
		val->chg_current_ua = (int16_t)tmp_val * 1000;
		break;

	case FUEL_GAUGE_CHARGE_VOLTAGE_UV:
		ret = bq40z50_i2c_read(dev, BQ40Z50_CHARGINGVOLTAGE, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		/* change mV to uV */
		val->chg_voltage_uv = tmp_val * 1000;
		break;

	case FUEL_GAUGE_STATUS:
		ret = bq40z50_i2c_read(dev, BQ40Z50_BATTERYSTATUS, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->fg_status = tmp_val;
		break;

	case FUEL_GAUGE_DESIGN_CAPACITY:
		ret = bq40z50_i2c_read(dev, BQ40Z50_DESIGNCAPACITY, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		/* return in mAh unit */
		val->design_cap = tmp_val;
		break;

	case FUEL_GAUGE_DESIGN_VOLTAGE_MV:
		ret = bq40z50_i2c_read(dev, BQ40Z50_DESIGNVOLTAGE, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->design_volt_mv = tmp_val;
		break;

	case FUEL_GAUGE_SBS_ATRATE:
		ret = bq40z50_i2c_read(dev, BQ40Z50_ATRATE, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->sbs_at_rate = (int16_t)tmp_val;
		break;

	case FUEL_GAUGE_SBS_ATRATE_TIME_TO_FULL_MINS:
		ret = bq40z50_i2c_read(dev, BQ40Z50_ATRATETIMETOFULL, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->sbs_at_rate_time_to_full_mins = tmp_val;
		break;

	case FUEL_GAUGE_SBS_ATRATE_TIME_TO_EMPTY_MINS:
		ret = bq40z50_i2c_read(dev, BQ40Z50_ATRATETIMETOEMPTY, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->sbs_at_rate_time_to_empty_mins = tmp_val;
		break;

	case FUEL_GAUGE_SBS_ATRATE_OK:
		ret = bq40z50_i2c_read(dev, BQ40Z50_ATRATEOK, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->sbs_at_rate_ok = tmp_val;
		break;

	case FUEL_GAUGE_SBS_REMAINING_CAPACITY_ALARM:
		ret = bq40z50_i2c_read(dev, BQ40Z50_REMAININGCAPACITYALARM, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->sbs_remaining_capacity_alarm = tmp_val;
		break;

	case FUEL_GAUGE_SBS_REMAINING_TIME_ALARM_MINS:
		ret = bq40z50_i2c_read(dev, BQ40Z50_REMAININGTIMEALARM, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_HALF_WORD);
		val->sbs_remaining_time_alarm_mins = tmp_val;
		break;

	case FUEL_GAUGE_STATE_OF_HEALTH:
		ret = bq40z50_i2c_read(dev, BQ40Z50_STATEOFHEALTH, (uint8_t *)&tmp_val,
				       BQ40Z50_LEN_BYTE);
		val->state_of_health = tmp_val;
		break;

	default:
		ret = -ENOTSUP;
		break;
	}

	return ret;
}

/* A gauge put in shutdown by command can stay in it, a reset brings it back */
static void bq40z50_exit_shutdown(const struct device *dev)
{
	union fuel_gauge_prop_val val;
	uint32_t status;

	/* A pack that is not connected is not an error */
	if (bq40z50_get_prop(dev, FUEL_GAUGE_PRESENT_STATE, &val) != 0 || !val.present_state) {
		return;
	}

	if (bq40z50_get_buffer_prop(dev, FUEL_GAUGE_BQ40Z50_OPERATION_STATUS, &status,
				    sizeof(status)) != 0 ||
	    (status & BQ40Z50_OPERATION_STATUS_SDM) == 0) {
		return;
	}

	LOG_INF("Resetting gauge to exit shutdown");
	val.sbs_mfr_access_word = BQ40Z50_MAC_CMD_DEVICE_RESET;
	(void)bq40z50_set_prop(dev, FUEL_GAUGE_SBS_MFR_ACCESS, val);
}

static int bq40z50_init(const struct device *dev)
{
	const struct bq40z50_config *cfg = (const struct bq40z50_config *)dev->config;

	if (!device_is_ready(cfg->i2c.bus)) {
		LOG_ERR("Bus device is not ready");
		return -ENODEV;
	}

	if (cfg->exit_shutdown_on_init) {
		bq40z50_exit_shutdown(dev);
	}

	return 0;
}

static DEVICE_API(fuel_gauge,
		  bq40z50_driver_api) = {.get_property = &bq40z50_get_prop,
					 .get_buffer_property = &bq40z50_get_buffer_prop,
					 .set_property = &bq40z50_set_prop,
					 .battery_cutoff = &bq40z50_battery_cutoff};

#define BQ40Z50_INIT(inst)                                                                         \
	struct bq40z50_config bq40z50_config_##inst = {                                            \
		.i2c = I2C_DT_SPEC_INST_GET(inst),                                                 \
		.retry_count = DT_INST_PROP(inst, i2c_retry_count),                                \
		.exit_shutdown_on_init = DT_INST_PROP(inst, exit_shutdown_on_init),                \
	};                                                                                         \
	struct bq40z50_data bq40z50_data_##inst = {.major_version = 0x00, .minor_version = 0x00};  \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, &bq40z50_init, NULL, &bq40z50_data_##inst,                     \
			      &bq40z50_config_##inst, POST_KERNEL,                                 \
			      CONFIG_FUEL_GAUGE_INIT_PRIORITY, &bq40z50_driver_api);

DT_INST_FOREACH_STATUS_OKAY(BQ40Z50_INIT)
