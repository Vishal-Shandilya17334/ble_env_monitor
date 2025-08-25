#pragma once
#include <stdint.h>

/**
 * Returns a pseudo-random temperature in 0.01 °C units.
 * Example: 2500 = 25.00°C
 */
int16_t sensor_sim_get_temperature_centi(void);

/**
 * Returns a pseudo-random humidity in 0.01 % units.
 * Example: 6000 = 60.00%
 */
uint16_t sensor_sim_get_humidity_centi(void);
