#pragma once
#include <stdint.h>

// Initialize simulator (starts a FreeRTOS task to update values)
void sensor_sim_init(void);

// Read current simulated values (centi-units)
int16_t  sensor_sim_get_temperature_centi(void); // int16, 0.01°C
uint16_t sensor_sim_get_humidity_centi(void);    // uint16, 0.01%
