/*
 * Copyright (c) 2026 Bang & Olufsen a/s
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#define SCL_PIN DT_GPIO_PIN(DT_NODELABEL(i2c_gpio), scl_gpios)
#define SDA_PIN DT_GPIO_PIN(DT_NODELABEL(i2c_gpio), sda_gpios)

#define TRANSFERS 100

static const struct device *const i2c = DEVICE_DT_GET(DT_NODELABEL(i2c_gpio));
static const struct device *const gpio =
	DEVICE_DT_GET(DT_GPIO_CTLR(DT_NODELABEL(i2c_gpio), scl_gpios));

static int wakeups;
static int wakeups_in_transfer;

uint32_t __real_sys_clock_cycle_get_32(void);

uint32_t __wrap_sys_clock_cycle_get_32(void)
{
	if (!k_is_pre_kernel() && !k_is_in_isr()) {
		k_busy_wait(1);
	}
	return __real_sys_clock_cycle_get_32();
}

static void preempt(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_sleep(K_TICKS(1));
		wakeups++;
		if (!gpio_emul_output_get(gpio, SCL_PIN) || !gpio_emul_output_get(gpio, SDA_PIN)) {
			wakeups_in_transfer++;
		}
	}
}

K_THREAD_DEFINE(preempt_thread, 1024, preempt, NULL, NULL, NULL, K_HIGHEST_APPLICATION_THREAD_PRIO,
		0, SYS_FOREVER_MS);

ZTEST(i2c_gpio, test_preemption)
{
	uint8_t data = 0;

	zassert_true(device_is_ready(i2c));
	k_thread_start(preempt_thread);

	for (int i = 0; i < TRANSFERS; i++) {
		/* No target ACKs the address, the bus is still driven for 9 clocks */
		zassert_equal(i2c_write(i2c, &data, sizeof(data), 0), -EIO);
	}
	k_thread_abort(preempt_thread);

	zassert_true(wakeups > 0);
	if (IS_ENABLED(CONFIG_I2C_GPIO_LOCK_SCHED)) {
		zassert_equal(wakeups_in_transfer, 0);
	} else {
		zassert_true(wakeups_in_transfer > 0);
	}
}

ZTEST_SUITE(i2c_gpio, NULL, NULL, NULL, NULL, NULL);
