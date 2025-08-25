#pragma once
#include "esp_err.h"
#include <stdint.h>

/**
 * Initialize NVS, BT controller, Bluedroid, GATT server, and start advertising.
 */
esp_err_t ble_env_service_init(void);

/**
 * Update the temperature and humidity characteristic values (in centi-units).
 * If notifications are enabled by the client, this will send them.
 */
void ble_env_update_values(int16_t temp_centi, uint16_t humi_centi);
