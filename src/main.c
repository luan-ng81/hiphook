/*
 * Copyright (c) 2016 Intel Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/gpio.h>

#include "ble.h"
#include "sensors.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define SENSORS_STACK_SIZE 4096

#define SENSORS_THREAD_PRIORITY 5

K_THREAD_STACK_DEFINE(sensors_thread_stack, SENSORS_STACK_SIZE);

struct k_thread sensors_thread_data;

static const struct gpio_dt_spec tp7 = GPIO_DT_SPEC_GET(DT_NODELABEL(tp7), gpios);
static const struct gpio_dt_spec tp8 = GPIO_DT_SPEC_GET(DT_NODELABEL(tp8), gpios);
static const struct gpio_dt_spec ble_led = GPIO_DT_SPEC_GET(DT_NODELABEL(ble_led), gpios);
static const struct gpio_dt_spec p0_30 = GPIO_DT_SPEC_GET(DT_NODELABEL(p0_30), gpios);
static const struct gpio_dt_spec sens_en = GPIO_DT_SPEC_GET(DT_NODELABEL(sens_en), gpios);

static int initialize_gpios(void)
{
	int ret;

	if (!gpio_is_ready_dt(&tp7)) {
		goto err;
	}
	if (!gpio_is_ready_dt(&tp8)) {
		goto err;
	}
	if (!gpio_is_ready_dt(&ble_led)) {
		goto err;
	}
	if (!gpio_is_ready_dt(&p0_30)) {
		goto err;
	}
	if (!gpio_is_ready_dt(&sens_en)) {
		goto err;
	}
	ret = gpio_pin_configure_dt(&tp7, GPIO_OUTPUT_INACTIVE);
	if (ret) {
		LOG_ERR("Failed to configure tp7: %d", ret);
		goto err;
	}
	ret = gpio_pin_configure_dt(&tp8, GPIO_OUTPUT_INACTIVE);
	if (ret) {
		LOG_ERR("Failed to configure tp8: %d", ret);
		goto err;
	}
	ret = gpio_pin_configure_dt(&ble_led, GPIO_OUTPUT_INACTIVE);
	if (ret) {
		LOG_ERR("Failed to configure ble_led: %d", ret);
		goto err;
	}
	ret = gpio_pin_configure_dt(&p0_30, GPIO_OUTPUT_INACTIVE);
	if (ret) {
		LOG_ERR("Failed to configure p0_30: %d", ret);
		goto err;
	}
	ret = gpio_pin_configure_dt(&sens_en, GPIO_OUTPUT_INACTIVE);
	if (ret) {
		LOG_ERR("Failed to configure sens_en: %d", ret);
		goto err;
	}

	return 0;

err:
	k_oops();
	return -1;
}

int main(void)
{
	// TODO: Change main logic to something that can be done while sleeping
	// todo: improve settle time on the load cells
	initialize_gpios();
	initialize_ble();
	initialize_sensors();

	LOG_INF("MAC Address: %s", get_mac_address());
	LOG_INF("Battery voltage: %f", (double)sensors_read_battery());

	ble_start_advertising(500, 0, true);

	k_tid_t sensors_tid = k_thread_create(&sensors_thread_data, sensors_thread_stack,
										  K_THREAD_STACK_SIZEOF(sensors_thread_stack),
										  sensors_thread,
										  NULL, NULL, NULL,
										  SENSORS_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(sensors_tid, "Sensors");

	return 0;
}
