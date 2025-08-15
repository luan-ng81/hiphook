/*
 * Copyright (c) 2019 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/haptics.h>
#include <zephyr/drivers/haptics/drv2605.h>
#include <sensor/hx711/hx711.h>

#include "battery.h"
#include "sensors.h"

LOG_MODULE_REGISTER(sensors, LOG_LEVEL_INF);

#define SENSORS_READ_PERIOD_MS 1500

static const struct device *const hx711 = DEVICE_DT_GET_ANY(avia_hx711);
static const struct device *const lis3dh = DEVICE_DT_GET_ANY(st_lis2dh);
static const struct device *const drv2605 = DEVICE_DT_GET_ANY(ti_drv2605);
static const struct gpio_dt_spec ble_led = GPIO_DT_SPEC_GET(DT_NODELABEL(ble_led), gpios);

static const float invalid_val = -255.0f;
static const float weight_threshold = 500.0f;
static const uint32_t vibration_run_delay_sec = 90u;
static const uint16_t lis3_odr_hz = 10u;
static const uint32_t motion_threshold_mg = 500u;
static const uint32_t motion_duration_ms = 100u;

static struct drv2605_rom_data rom_data = {
	.library = DRV2605_LIBRARY_LRA,
	.brake_time = 0,
	.overdrive_time = 0,
	.sustain_neg_time = 0,
	.sustain_pos_time = 0,
	.trigger = DRV2605_MODE_INTERNAL_TRIGGER,
	.seq_regs[0] = 1,
	.seq_regs[1] = 10 | 0x80,
	.seq_regs[2] = 2,
	.seq_regs[3] = 10 | 0x80,
	.seq_regs[4] = 3,
	.seq_regs[5] = 10 | 0x80,
	.seq_regs[6] = 4,
};
static sensors_t sensors = {0};

static bool vibration_scheduled = false;
static bool vibration_required = false;

static void vibration_worker(struct k_work *work)
{
	LOG_INF("Vibration delay timed out, running!");
	vibration_required = true;
}

K_WORK_DELAYABLE_DEFINE(vibration_wk, vibration_worker);

static void fetch_and_display(const struct device *sensor)
{
	static unsigned int count;
	struct sensor_value accel[3];
	struct sensor_value temperature;
	const char *overrun = "";
	int rc = sensor_sample_fetch(sensor);

	++count;
	if (rc == -EBADMSG) {
		/* Sample overrun.  Ignore in polled mode. */
		if (IS_ENABLED(CONFIG_LIS2DH_TRIGGER)) {
			overrun = "[OVERRUN] ";
		}
		rc = 0;
	}
	if (rc == 0) {
		rc = sensor_channel_get(sensor,
								SENSOR_CHAN_ACCEL_XYZ,
								accel);
	}
	if (rc < 0) {
		LOG_ERR("ERROR: Update failed: %d", rc);
	} else {
		double dx = sensor_value_to_double(&accel[0]);
		double dy = sensor_value_to_double(&accel[1]);
		double dz = sensor_value_to_double(&accel[2]);
		double mag = sqrt((dx * dx) + (dy * dy) + (dz * dz));

		LOG_INF("Motion #%u, Mag: %f x: %f, y: %f, z: %f",
				count, mag, dx, dy, dz);
	}

	if (IS_ENABLED(CONFIG_LIS2DH_MEASURE_TEMPERATURE)) {
		if (rc == 0) {
			rc = sensor_channel_get(sensor, SENSOR_CHAN_DIE_TEMP, &temperature);
			if (rc < 0) {
				LOG_ERR("ERROR: Unable to read temperature:%d", rc);
			} else {
				LOG_INF(", t %f", sensor_value_to_double(&temperature));
			}
		}

	} else {
		// do nothing
	}
}

static void trigger_handler(const struct device *dev,
							const struct sensor_trigger *trig)
{
	fetch_and_display(dev);
}

static float hx711_measure(void)
{
	static struct sensor_value weight;
	int ret;

	ret = sensor_sample_fetch(hx711);
	if (ret != 0) {
		LOG_ERR("Cannot take measurement: %d", ret);
		return invalid_val;
	}

	sensor_channel_get(hx711, HX711_SENSOR_CHAN_WEIGHT, &weight);
	double weight_dbl = sensor_value_to_double(&weight);

	return (float)weight_dbl;
}

static int set_motion_detection(uint32_t threshold_mg, uint32_t duration_ms)
{
	/* motion filtering threshold is required by zephyr as SI units (m/s^2), so
	 * we'll convert it properly. Also worth noting we only accept positive values
	 * since the sensor works on an acceleration "Delta". This function merely
	 * sets the magnitude of the filter (steepness of the slope) */
	struct sensor_value th = {0};

	sensor_ug_to_ms2(threshold_mg * 1000, &th); // input value is micro-G, so scale
	int rc = sensor_attr_set(lis3dh, SENSOR_CHAN_ACCEL_XYZ,
							 SENSOR_ATTR_SLOPE_TH, &th);
	if (rc) {
		LOG_ERR("Failed to set motion threshold: %d", rc);
		return -1;
	}

	/* motion filtering duration is given as a function of the used ODR, where
	 * duration = N / ODR. For example, at 10 hz, a filter duration of 300ms would be:
	 * 0.3s = N / 10hz; solving for N =>
	 * N = 0.3s * 10hz => N = 0.3sec * 10 samples/sec =>
	 * N = 3 samples, which is the value we pass the stack */
	int32_t duration_sec = duration_ms * 0.001; 
	int32_t samples = (duration_sec * lis3_odr_hz);

	struct sensor_value dur = {.val1 = samples, .val2 = 0};
	rc = sensor_attr_set(lis3dh, SENSOR_CHAN_ACCEL_XYZ,
						 SENSOR_ATTR_SLOPE_DUR, &dur);
	if (rc) {
		LOG_ERR("Failed to set motion duration: %d", rc);
		return -1;
	}

	struct sensor_value hp_filt = {.val1 = 0x09, .val2 = 0};
	rc = sensor_attr_set(lis3dh, SENSOR_CHAN_ACCEL_XYZ,
						 SENSOR_ATTR_CONFIGURATION, &hp_filt);
	if (rc) {
		LOG_ERR("Failed to set HP filters: %d", rc);
		return -1;
	}

	struct sensor_trigger trig;
	trig.type = SENSOR_TRIG_DELTA;
	trig.chan = SENSOR_CHAN_ACCEL_XYZ;

	rc = sensor_trigger_set(lis3dh, &trig, trigger_handler);
	if (rc) {
		LOG_ERR("Failed to set trigger: %d", rc);
		return -1;
	}

	LOG_INF("Motion thresholds set: %dmg for %d ms", threshold_mg, duration_ms);
	return 0;
}

static int set_motion_sampling_frequency(int32_t freq_hz)
{
	struct sensor_value odr = {.val1 = freq_hz, .val2 = 0};

	int rc = sensor_attr_set(lis3dh, SENSOR_CHAN_ACCEL_XYZ,
							 SENSOR_ATTR_SAMPLING_FREQUENCY,
							 &odr);
	if (rc) {
		LOG_ERR("Failed to set odr: %d", rc);
		return -1;
	}

	LOG_INF("Motion sampling at %u Hz", odr.val1);
	return 0;
}

static int initialize_motion_sensor(void)
{
	if (!lis3dh) {
		LOG_ERR("LIS3 not found");
		return -ENODEV;
	}
	if (!device_is_ready(lis3dh)) {
		LOG_ERR("Device %s is not ready", lis3dh->name);
		return -EIO;
	}

	if (set_motion_sampling_frequency(lis3_odr_hz)) {
		return -1;
	}
	if (set_motion_detection(motion_threshold_mg, motion_duration_ms)) {
		return -1;
	}

	LOG_INF("LIS3DH succesfully initialized");
	return 0;
}

static int initialize_load_cell(void)
{
	if (!hx711) {
		LOG_ERR("HX711 not found");
		return -ENODEV;
	}
	if (!device_is_ready(hx711)) {
		LOG_ERR("HX711 device %s is not ready", hx711->name);
		return -EIO;
	}

	k_msleep(500); // wait for startup stabilization

	LOG_DBG("Device is %p, name is %s", hx711, hx711->name);
	LOG_INF("HX711: Calculating tare...");
	avia_hx711_tare(hx711, 10);

	LOG_INF("HX711 succesfully initialized");
	return 0;
}

static int initialize_vibration_driver(void)
{
	int ret;

	if (!drv2605) {
		LOG_ERR("DRV2605 device not found");
		return -ENODEV;
	}
	if (!device_is_ready(drv2605)) {
		LOG_ERR("DRV2605 device %s is not ready", drv2605->name);
		return -EIO;
	}

	LOG_DBG("Found DRV2605 device %s", drv2605->name);

	union drv2605_config_data config_data = {};
	config_data.rom_data = &rom_data;

	ret = drv2605_haptic_config(drv2605, DRV2605_HAPTICS_SOURCE_ROM, &config_data);
	if (ret < 0) {
		LOG_ERR("Failed to configure ROM event: %d", ret);
		return ret;
	}

	LOG_INF("DRV2605 succesfully initialized");
	return 0;
}

static void led_control(bool enable)
{
	if (!gpio_is_ready_dt(&ble_led)) {
		return;
	}

	int ret = gpio_pin_configure_dt(&ble_led, GPIO_OUTPUT_INACTIVE);
	if (ret) {
		return;
	}

	ret = gpio_pin_set_dt(&ble_led, enable);
	if (ret) {
		LOG_ERR("Failed to drive LED: %d", ret);
	}
}

int initialize_sensors(void)
{
	int ret = initialize_motion_sensor();
	if (ret) {
		LOG_ERR("Failed to initialize motion sensor");
		goto err;
	}

	ret = initialize_load_cell();
	if (ret) {
		LOG_ERR("Failed to initialize load cell");
		goto err;
	}

	ret = initialize_vibration_driver();
	if (ret) {
		LOG_ERR("Failed to initialize vibration driver");
		goto err;
	}

	return 0;

err:
	k_oops();
	return -1;
}

sensors_t *get_sensors_ptr(void)
{
	return &sensors;
}

void sensors_read_load_cell(void)
{
	sensors.weight = hx711_measure();
}

void sensors_read_motion(void)
{
	fetch_and_display(lis3dh);
}

void sensors_run_vibration()
{
	int ret = haptics_start_output(drv2605);
	if (ret < 0) {
		LOG_ERR("Failed to start ROM event: %d", ret);
		return;
	}
}

void sensors_stop_vibration(void)
{
	int ret = haptics_stop_output(drv2605);
	if (ret < 0) {
		LOG_ERR("Failed to stop ROM event: %d", ret);
		return;
	}
}

float sensors_read_battery(void)
{
	int total_mV = 0;
	size_t num_valid_reads = 0;

	int rc = battery_measure_enable(true);
	if (rc) {
		LOG_ERR("Failed initialize battery measurement: %d", rc);
		return -1;
	}

	// wait for switch to settle
	k_msleep(20);

	for (size_t i = 0; i < 5; i++) {
		int batt_mV = battery_sample();
		if (batt_mV < 0) {
			LOG_ERR("Failed to read battery voltage: %d", batt_mV);
			return -1;
		}

		if (batt_mV > 1500 && batt_mV < 5500) {
			total_mV += batt_mV;
			num_valid_reads++;
		}

		// small delay between samples
		k_msleep(5);
	}

	battery_measure_enable(false);

	if (num_valid_reads) {
		sensors.battery = ((total_mV / num_valid_reads) * 0.001);
	} else {
		sensors.battery = -1;
		LOG_ERR("Failed to read battery voltage");
	}

	return sensors.battery;
}

void sensors_thread(void *p1, void *p2, void *p3)
{
	LOG_INF("Sensors thread sucessfully started");

	while (1) {
		// on every event, read sensor data
		sensors_read_load_cell();

		if (sensors.weight >= weight_threshold) {
			if (vibration_scheduled == false){
				// start a timer that, IF expired, will make vibration run
				LOG_INF("Weight exceeded limit (%fg), starting timer for %u seconds", (double)weight_threshold, vibration_run_delay_sec);
				k_work_schedule(&vibration_wk, K_SECONDS(vibration_run_delay_sec));
				vibration_scheduled = true;
			}

			// if timer expired, run vibration
			if (vibration_required) {
				LOG_WRN("Vibration active!");
				led_control(true);
				sensors_run_vibration();
			}

			// print weight only if we're over the limit
			LOG_INF("Weight: %fg", (double)sensors.weight);
		} else {
			// weight came back down; stop the timer, stop vibration if it had started
			if (vibration_required || vibration_scheduled) {
				LOG_INF("Weight recovered (%fg), stopping", (double)sensors.weight);
				led_control(false);
				vibration_scheduled = false;
				sensors_stop_vibration();
				k_work_cancel_delayable(&vibration_wk);
				vibration_required = false;
			}
		}

		k_msleep(SENSORS_READ_PERIOD_MS);
	}
}