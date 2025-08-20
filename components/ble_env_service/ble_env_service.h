#pragma once
#include <stdint.h>
#include "esp_err.h"

// Initialize BLE stack, GAP, GATT server, start advertising
esp_err_t ble_env_service_init(void);

// Update characteristic values (in centi-units) and send notifications if client subscribed
void ble_env_set_values(int16_t temp_centi, uint16_t hum_centi);
