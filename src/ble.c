/*
 * Copyright (c) 2023 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#include <stdint.h>
#include <sys/cdefs.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/addr.h>

#include "ble.h"

LOG_MODULE_REGISTER(ble, LOG_LEVEL_INF);

#define DEVICE_NAME             CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN         (sizeof(DEVICE_NAME) - 1)
#define ADV_INTERVAL_MS_TO_UNITS(ms) ((uint16_t)(((ms) * 8) / 5))

typedef struct __packed {
	uint16_t company_code;
	uint8_t mac_addr[6];
} adv_mfg_data_t;

static bool mac_initialized = false;
static char mac_address_string[BT_ADDR_STR_LEN] = {0};
static uint8_t mac_address[BT_ADDR_SIZE] = {0};
static adv_mfg_data_t mfg_data = {0};

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
	BT_DATA(BT_DATA_MANUFACTURER_DATA, (uint8_t*)&mfg_data, sizeof(mfg_data)),
};

static void connected(struct bt_conn *conn, uint8_t err)
{
	if (err) {
		LOG_ERR("Connection failed: 0x%02x (%s)", err, bt_hci_err_to_str(err));
		return;
	}

	LOG_INF("Connected");
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	LOG_INF("Disconnected, reason 0x%02x (%s)", reason, bt_hci_err_to_str(reason));
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected        = connected,
	.disconnected     = disconnected
};

static void ble_adv_worker(struct k_work *work)
{
	ble_stop_advertising();
}

K_WORK_DELAYABLE_DEFINE(ble_adv_wk, ble_adv_worker);

static void initialize_mac_address(void)
{
	if (!mac_initialized) {
		size_t count = CONFIG_BT_ID_MAX;
		static bt_addr_le_t addrs[CONFIG_BT_ID_MAX];
		bt_id_get(addrs, &count);

		sys_memcpy_swap(mac_address, &addrs[0].a.val[0], BT_ADDR_SIZE);
		snprintf(mac_address_string, sizeof(mac_address_string), "%02X:%02X:%02X:%02X:%02X:%02X",
				 addrs[0].a.val[5],
				 addrs[0].a.val[4],
				 addrs[0].a.val[3],
				 addrs[0].a.val[2],
				 addrs[0].a.val[1],
				 addrs[0].a.val[0]);
		mac_initialized = true;
	}
}

int initialize_ble(void)
{
    int err = bt_enable(NULL);
	if (err) {
		LOG_ERR("Bluetooth init failed: %d", err);
		k_oops();
		return -1;
	}

	mfg_data.company_code = sys_cpu_to_le16(CONFIG_BT_COMPANY_ID_NORDIC);
	get_mac_address_hex(mfg_data.mac_addr, BT_ADDR_SIZE);

    LOG_INF("Bluetooth initialized");
    return 0;
}

char *get_mac_address(void)
{
	initialize_mac_address();

	return mac_address_string;
}

void get_mac_address_hex(uint8_t *buf, size_t len)
{
	initialize_mac_address();

	if (buf && len >= BT_ADDR_SIZE) {
		memcpy(buf, mac_address, BT_ADDR_SIZE);
	}
}

int ble_start_advertising(uint32_t adv_period_ms, uint32_t adv_duration_ms, bool connectable)
{
	struct bt_le_adv_param param = *BT_LE_ADV_CONN;

	param.interval_min = ADV_INTERVAL_MS_TO_UNITS(adv_period_ms) - 1;
	param.interval_max = ADV_INTERVAL_MS_TO_UNITS(adv_period_ms) + 1;

	param.options |= BT_LE_ADV_OPT_USE_IDENTITY;
	param.options = connectable ? BT_LE_ADV_OPT_CONNECTABLE : BT_LE_ADV_OPT_NONE;

    int err = bt_le_adv_start(&param, ad, ARRAY_SIZE(ad), NULL, 0);
	if (err) {
		LOG_ERR("Advertising failed to start: %d", err);
		return -1;
	}

	if (adv_duration_ms) {
		k_work_schedule(&ble_adv_wk, K_MSEC(adv_duration_ms));
	}

	LOG_INF("Advertising successfully started");
    return 0;
}

int ble_stop_advertising(void)
{
    int err = bt_le_adv_stop();
    if (err) {
		LOG_ERR("Advertising failed to stop: %d", err);
		return -1;
	}

    LOG_INF("Advertising successfully stopped");
    return 0;
}
