#include "sensor_sim.h"
#include "esp_random.h"

// Baseline values; we add small noise each call
static int16_t base_temp = 2500;   // 25.00 °C
static uint16_t base_rh = 6000;    // 60.00 %

int16_t sensor_sim_get_temperature_centi(void)
{
    // noise: -50..+50 (±0.50°C)
    int16_t noise = (int16_t)(esp_random() % 101) - 50;
    return base_temp + noise;
}

uint16_t sensor_sim_get_humidity_centi(void)
{
    // noise: -200..+200 (±2.00%)
    int noise = (int)(esp_random() % 401) - 200;
    int val = (int)base_rh + noise;
    if (val < 0) val = 0;
    if (val > 10000) val = 10000;
    return (uint16_t)val;
}
