#ifndef BLE_H_
#define BLE_H_

#include <stdint.h>
#include <stddef.h>

int initialize_ble(void);
char *get_mac_address(void);
void get_mac_address_hex(uint8_t *buf, size_t len);
int ble_start_advertising(uint32_t adv_period_ms, uint32_t adv_duration_ms, bool connectable);
int ble_stop_advertising(void);

#endif // BLE_H_
