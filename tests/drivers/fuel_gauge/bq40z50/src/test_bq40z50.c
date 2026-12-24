/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/fuel_gauge.h>
#include <zephyr/drivers/fuel_gauge/bq40z50.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/i2c_emul.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>
#include <zephyr/ztest_assert.h>

struct bq40z50_fixture {
	const struct device *dev;
	const struct fuel_gauge_driver_api *api;
};

static void *bq40z50_setup(void)
{
	static ZTEST_DMEM struct bq40z50_fixture fixture;

	fixture.dev = DEVICE_DT_GET(DT_NODELABEL(bq40z50));
	k_object_access_all_grant(fixture.dev);

	zassert_true(device_is_ready(fixture.dev), "Fuel Gauge not found");

	return &fixture;
}

ZTEST_USER_F(bq40z50, test_get_some_props_failed_returns_bad_status)
{
	fuel_gauge_prop_t props[] = {
		/* First invalid property */
		FUEL_GAUGE_PROP_MAX,
		/* Second invalid property */
		FUEL_GAUGE_PROP_MAX,
		/* Valid property */
		FUEL_GAUGE_VOLTAGE_UV,
	};
	union fuel_gauge_prop_val vals[ARRAY_SIZE(props)];

	int ret = fuel_gauge_get_props(fixture->dev, props, vals, ARRAY_SIZE(props));

	zassert_equal(ret, -ENOTSUP, "Getting bad property has a good status.");
}

ZTEST_USER_F(bq40z50, test_get_buffer_prop)
{
	int ret;

	{
		struct sbs_gauge_manufacturer_name mfg_name;

		ret = fuel_gauge_get_buffer_prop(fixture->dev, FUEL_GAUGE_MANUFACTURER_NAME,
						 &mfg_name, sizeof(mfg_name));
		zassert_ok(ret);
#if CONFIG_EMUL
		/* Only test for fixed values in emulation since the real device might be */
		/* reprogrammed and respond with different values */
		zassert_equal(sizeof("Texas Inst.") - 1, mfg_name.manufacturer_name_length);
		zassert_mem_equal(mfg_name.manufacturer_name, "Texas Inst.",
				  mfg_name.manufacturer_name_length,
				  "mfg_name.manufacturer_name='%s'", mfg_name.manufacturer_name);
#endif
	}
	{
		struct sbs_gauge_device_name dev_name;

		ret = fuel_gauge_get_buffer_prop(fixture->dev, FUEL_GAUGE_DEVICE_NAME, &dev_name,
						 sizeof(dev_name));
		zassert_ok(ret);
#if CONFIG_EMUL
		/* Only test for fixed values in emulation since the real device might be */
		/* reprogrammed and respond with different values */
		zassert_equal(sizeof("bq40z50") - 1, dev_name.device_name_length);
		zassert_mem_equal(dev_name.device_name, "bq40z50", dev_name.device_name_length);
#endif
	}
	{
		struct sbs_gauge_device_chemistry device_chemistry;

		ret = fuel_gauge_get_buffer_prop(fixture->dev, FUEL_GAUGE_DEVICE_CHEMISTRY,
						 &device_chemistry, sizeof(device_chemistry));
		zassert_ok(ret);
#if CONFIG_EMUL
		/* Only test for fixed values in emulation since the real device might be */
		/* reprogrammed and respond with different values */
		zassert_equal(sizeof("LION") - 1, device_chemistry.device_chemistry_length);
		zassert_mem_equal(device_chemistry.device_chemistry, "LION",
				  device_chemistry.device_chemistry_length);
#endif
	}
}

ZTEST_USER_F(bq40z50, test_get_custom_buffer_props)
{
	uint16_t date;
	uint32_t status;

	zassert_ok(fuel_gauge_get_buffer_prop(fixture->dev, FUEL_GAUGE_BQ40Z50_MANUFACTURE_DATE,
					      &date, sizeof(date)));
	zassert_ok(fuel_gauge_get_buffer_prop(fixture->dev, FUEL_GAUGE_BQ40Z50_OPERATION_STATUS,
					      &status, sizeof(status)));
#if CONFIG_EMUL
	zassert_equal(date, (2023 - 1980) * 512 + 5 * 32 + 17);
	zassert_equal(status, BQ40Z50_OPERATION_STATUS_SDM | BQ40Z50_OPERATION_STATUS_XCHG);
#endif

	zassert_equal(fuel_gauge_get_buffer_prop(fixture->dev, FUEL_GAUGE_BQ40Z50_MANUFACTURE_DATE,
						 &status, sizeof(status)),
		      -EINVAL);
}

ZTEST_USER_F(bq40z50, test_get_props__returns_ok)
{
	/* Validate what props are supported by the driver */

	fuel_gauge_prop_t props[] = {
		FUEL_GAUGE_AVG_CURRENT_UA,
		FUEL_GAUGE_CURRENT_UA,
		FUEL_GAUGE_CHARGE_CUTOFF,
		FUEL_GAUGE_CYCLE_COUNT,
		FUEL_GAUGE_FULL_CHARGE_CAPACITY_UAH,
		FUEL_GAUGE_REMAINING_CAPACITY_UAH,
		FUEL_GAUGE_RUNTIME_TO_EMPTY_MINS,
		FUEL_GAUGE_SBS_MFR_ACCESS,
		FUEL_GAUGE_ABSOLUTE_STATE_OF_CHARGE_PCT,
		FUEL_GAUGE_RELATIVE_STATE_OF_CHARGE_PCT,
		FUEL_GAUGE_TEMPERATURE_DK,
		FUEL_GAUGE_VOLTAGE_UV,
		FUEL_GAUGE_SBS_MODE,
		FUEL_GAUGE_CHARGE_CURRENT_UA,
		FUEL_GAUGE_CHARGE_VOLTAGE_UV,
		FUEL_GAUGE_STATUS,
		FUEL_GAUGE_DESIGN_CAPACITY,
		FUEL_GAUGE_DESIGN_VOLTAGE_MV,
		FUEL_GAUGE_SBS_ATRATE,
		FUEL_GAUGE_SBS_ATRATE_TIME_TO_FULL_MINS,
		FUEL_GAUGE_SBS_ATRATE_TIME_TO_EMPTY_MINS,
		FUEL_GAUGE_SBS_ATRATE_OK,
		FUEL_GAUGE_SBS_REMAINING_CAPACITY_ALARM,
		FUEL_GAUGE_SBS_REMAINING_TIME_ALARM_MINS,
		FUEL_GAUGE_STATE_OF_HEALTH,
		FUEL_GAUGE_RUNTIME_TO_FULL_MINS,
		FUEL_GAUGE_PRESENT_STATE,
	};

	union fuel_gauge_prop_val vals[ARRAY_SIZE(props)];

	zassert_ok(fuel_gauge_get_props(fixture->dev, props, vals, ARRAY_SIZE(props)));
	/* Check properties for valid ranges */
#if CONFIG_EMUL
	zassert_equal(vals[0].avg_current_ua, 1 * 1000);
	zassert_equal(vals[1].current_ua, 1 * 1000);
	/* Not testing props[2]. This is the charger cutoff and has a boolean.*/
	zassert_equal(vals[3].cycle_count, 1);
	zassert_equal(vals[4].full_charge_capacity_uah, 1 * 1000);
	zassert_equal(vals[5].remaining_capacity_uah, 1 * 1000);
	zassert_equal(vals[6].runtime_to_empty_mins, 65535);
	/* Not testing props[7]. This is the manufacturer access and has only status bits */
	zassert_equal(vals[8].absolute_state_of_charge_pct, 100);
	zassert_equal(vals[9].relative_state_of_charge_pct, 100);
	zassert_equal(vals[10].temperature_dk, 2980);
	zassert_equal(vals[11].voltage_uv, 1 * 1000);
	zassert_equal(vals[12].sbs_mode, 0);
	zassert_equal(vals[13].chg_current_ua, 1 * 1000);
	zassert_equal(vals[14].chg_voltage_uv, 1 * 1000);
	/* Not testing props[15]. This property is the status and only has only status bits */
	zassert_equal(vals[16].design_cap, 1);
	zassert_equal(vals[17].design_volt_mv, 14400);
	zassert_equal(vals[18].sbs_at_rate, 0);
	zassert_equal(vals[19].sbs_at_rate_time_to_full_mins, 65535);
	zassert_equal(vals[20].sbs_at_rate_time_to_empty_mins, 65535);
	zassert_equal(vals[21].sbs_at_rate_ok, 0);
	zassert_equal(vals[22].sbs_remaining_capacity_alarm, 300);
	zassert_equal(vals[23].sbs_remaining_time_alarm_mins, 10);
	zassert_equal(vals[24].state_of_health, 100);
	zassert_equal(vals[25].runtime_to_full_mins, 65535);
	zassert_true(vals[26].present_state);
#else
	/* When having a real device, check for the valid ranges */
	zassert_between_inclusive(vals[0].avg_current_ua, -32767 * 1000, 32768 * 1000);
	zassert_between_inclusive(vals[1].current_ua, -32767 * 1000, 32768 * 1000);
	/* Not testing props[2]. This is the charger cutoff and has a boolean.*/
	zassert_between_inclusive(vals[3].cycle_count, 0, 65535);
	zassert_between_inclusive(vals[4].full_charge_capacity_uah, 0, 65535 * 1000);
	zassert_between_inclusive(vals[5].remaining_capacity_uah, 0, 65535 * 1000);
	zassert_between_inclusive(vals[6].runtime_to_empty_mins, 0, 65535);
	/* Not testing props[7]. This is the manufacturer access and has only status bits */
	zassert_between_inclusive(vals[8].absolute_state_of_charge_pct, 0, 100);
	zassert_between_inclusive(vals[9].relative_state_of_charge_pct, 0, 100);
	zassert_between_inclusive(vals[10].temperature_dk, 0, 65535);
	zassert_between_inclusive(vals[11].voltage_uv, 0, 65535 * 1000);
	zassert_between_inclusive(vals[12].sbs_mode, 0, 65535 * 1000);
	zassert_between_inclusive(vals[13].chg_current_ua, 0, 65535 * 1000);
	zassert_between_inclusive(vals[14].chg_voltage_uv, 0, 65535 * 1000);
	/* Not testing props[15]. This property is the status and only has only status bits */
	zassert_between_inclusive(vals[16].design_cap, 0, 65535);
	zassert_between_inclusive(vals[17].design_volt_mv, 0, 18000);
	zassert_between_inclusive(vals[18].sbs_at_rate, -32768, 32767);
	zassert_between_inclusive(vals[19].sbs_at_rate_time_to_full_mins, 0, 65535);
	zassert_between_inclusive(vals[20].sbs_at_rate_time_to_empty_mins, 0, 65535);
	/* Not testing props[21]. This is the sbs_at_rate_ok property and has a boolean.*/
	zassert_between_inclusive(vals[22].sbs_remaining_capacity_alarm, 0, 1000);
	zassert_between_inclusive(vals[23].sbs_remaining_time_alarm_mins, 0, 30);
	zassert_between_inclusive(vals[24].state_of_health, 0, 100);
	zassert_between_inclusive(vals[25].runtime_to_full_mins, 0, 65535);
#endif
}

#if CONFIG_EMUL
static uint8_t string_length;

/* A string register reporting string_length, filled with 'x' */
static int string_transfer(const struct emul *target, struct i2c_msg *msgs, int num_msgs, int addr)
{
	ARG_UNUSED(target);
	ARG_UNUSED(addr);

	zassert_equal(num_msgs, 2);
	memset(msgs[1].buf, 'x', msgs[1].len);
	msgs[1].buf[0] = string_length;
	return 0;
}

ZTEST_F(bq40z50, test_string_stays_in_buffer)
{
	static struct i2c_emul_api mock = {.transfer = string_transfer};
	struct {
		struct sbs_gauge_device_name name;
		uint8_t guard[UINT8_MAX];
	} __packed dst;
	const struct {
		uint8_t reported;
		uint8_t length;
	} cases[] = {
		{0, 0},
		{SBS_GAUGE_DEVICE_NAME_MAX_SIZE - 1, SBS_GAUGE_DEVICE_NAME_MAX_SIZE - 1},
		{SBS_GAUGE_DEVICE_NAME_MAX_SIZE, SBS_GAUGE_DEVICE_NAME_MAX_SIZE},
		{SBS_GAUGE_DEVICE_NAME_MAX_SIZE + 1, SBS_GAUGE_DEVICE_NAME_MAX_SIZE},
		{UINT8_MAX, SBS_GAUGE_DEVICE_NAME_MAX_SIZE},
	};

	EMUL_DT_GET(DT_NODELABEL(bq40z50))->bus.i2c->mock_api = &mock;

	ARRAY_FOR_EACH_PTR(cases, c) {
		string_length = c->reported;
		memset(&dst, 0xa5, sizeof(dst));

		zassert_ok(fuel_gauge_get_buffer_prop(fixture->dev, FUEL_GAUGE_DEVICE_NAME,
						      &dst.name, sizeof(dst.name)));
		zassert_equal(dst.name.device_name_length, c->length);
		if (c->length < SBS_GAUGE_DEVICE_NAME_MAX_SIZE) {
			zassert_equal(dst.name.device_name[c->length], '\0');
		}
		ARRAY_FOR_EACH(dst.guard, i) {
			zassert_equal(dst.guard[i], 0xa5, "written past the buffer");
		}
	}
}

static int failures;
static int transfers;

/* NACK the first transfers, then leave it to the emulator */
static int nack_transfer(const struct emul *target, struct i2c_msg *msgs, int num_msgs, int addr)
{
	ARG_UNUSED(target);
	ARG_UNUSED(msgs);
	ARG_UNUSED(num_msgs);
	ARG_UNUSED(addr);

	return transfers++ < failures ? -EIO : -ENOSYS;
}

static struct i2c_emul_api nack_mock = {.transfer = nack_transfer};

static void nack_next(const struct emul *target, int count)
{
	target->bus.i2c->mock_api = &nack_mock;
	failures = count;
	transfers = 0;
}

ZTEST_F(bq40z50, test_no_retry_by_default)
{
	union fuel_gauge_prop_val val;

	nack_next(EMUL_DT_GET(DT_NODELABEL(bq40z50)), 1);
	zassert_equal(fuel_gauge_get_prop(fixture->dev, FUEL_GAUGE_VOLTAGE_UV, &val), -EIO);
	zassert_equal(transfers, 1);
}

ZTEST(bq40z50, test_retry)
{
	const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(bq40z50_retry));
	const struct emul *target = EMUL_DT_GET(DT_NODELABEL(bq40z50_retry));
	union fuel_gauge_prop_val val;

	nack_next(target, 2);
	zassert_ok(fuel_gauge_get_prop(dev, FUEL_GAUGE_DESIGN_VOLTAGE_MV, &val));
	zassert_equal(val.design_volt_mv, 14400);
	zassert_equal(transfers, 3);

	nack_next(target, 3);
	zassert_equal(fuel_gauge_get_prop(dev, FUEL_GAUGE_DESIGN_VOLTAGE_MV, &val), -EIO);
	zassert_equal(transfers, 3);

	/* A write */
	nack_next(target, 3);
	val.sbs_mode = 0;
	zassert_equal(fuel_gauge_set_prop(dev, FUEL_GAUGE_SBS_MODE, val), -EIO);
	zassert_equal(transfers, 3);
}

ZTEST(bq40z50, test_present_state_is_not_retried)
{
	const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(bq40z50_retry));
	union fuel_gauge_prop_val val;

	nack_next(EMUL_DT_GET(DT_NODELABEL(bq40z50_retry)), 1);
	zassert_ok(fuel_gauge_get_prop(dev, FUEL_GAUGE_PRESENT_STATE, &val));
	zassert_false(val.present_state);
	zassert_equal(transfers, 1);
}

static bool present;
static uint32_t operation_status;
static int status_reads;
static int resets;

/* A gauge with only presence, OperationStatus() and the device reset command */
static int init_transfer(const struct emul *target, struct i2c_msg *msgs, int num_msgs, int addr)
{
	ARG_UNUSED(target);
	ARG_UNUSED(addr);

	if (!present) {
		return -EIO;
	}
	if (num_msgs == 1 && msgs[0].len == 0) {
		return 0;
	}

	zassert_equal(num_msgs, 2);
	if (msgs[1].flags & I2C_MSG_READ) {
		zassert_equal(msgs[0].buf[0], 0x54, "OperationStatus()");
		zassert_equal(msgs[1].len, 5);
		msgs[1].buf[0] = 4;
		sys_put_le32(operation_status, &msgs[1].buf[1]);
		status_reads++;
	} else {
		zassert_equal(msgs[0].buf[0], 0x00, "ManufacturerAccess()");
		zassert_equal(msgs[1].len, 2);
		zassert_equal(sys_get_le16(msgs[1].buf), 0x0041, "device reset");
		resets++;
	}
	return 0;
}

static struct i2c_emul_api init_mock = {.transfer = init_transfer};

static void init_gauge(const struct device *dev, const struct emul *target, bool is_present,
		       uint32_t status)
{
	present = is_present;
	operation_status = status;
	status_reads = 0;
	resets = 0;

	target->bus.i2c->mock_api = &init_mock;
	zassert_ok(device_init(dev));
	target->bus.i2c->mock_api = NULL;
	zassert_true(device_is_ready(dev));
}

#define INIT_GAUGE(label, present, status)                                                         \
	init_gauge(DEVICE_DT_GET(DT_NODELABEL(label)), EMUL_DT_GET(DT_NODELABEL(label)), present,  \
		   status)

ZTEST(bq40z50, test_init_resets_gauge_in_shutdown)
{
	INIT_GAUGE(bq40z50_shutdown, true, BQ40Z50_OPERATION_STATUS_SDM);
	zassert_equal(resets, 1);
}

ZTEST(bq40z50, test_init_leaves_running_gauge)
{
	INIT_GAUGE(bq40z50_running, true, (uint32_t)~BQ40Z50_OPERATION_STATUS_SDM);
	zassert_equal(status_reads, 1);
	zassert_equal(resets, 0);
}

ZTEST(bq40z50, test_init_without_gauge)
{
	INIT_GAUGE(bq40z50_missing, false, 0);
	zassert_equal(resets, 0);
}

ZTEST(bq40z50, test_init_does_not_reset_by_default)
{
	INIT_GAUGE(bq40z50_default, true, BQ40Z50_OPERATION_STATUS_SDM);
	zassert_equal(status_reads, 0);
	zassert_equal(resets, 0);
}

static void bq40z50_after(void *fixture)
{
	ARG_UNUSED(fixture);

	EMUL_DT_GET(DT_NODELABEL(bq40z50))->bus.i2c->mock_api = NULL;
	EMUL_DT_GET(DT_NODELABEL(bq40z50_retry))->bus.i2c->mock_api = NULL;
}
#else
#define bq40z50_after NULL
#endif /* CONFIG_EMUL */

ZTEST_SUITE(bq40z50, NULL, bq40z50_setup, NULL, bq40z50_after, NULL);
