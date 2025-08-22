#include "sensor_sim.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_random.h"


static const char *TAG = "SENSOR_SIM";

// Start around 25°C and 55% RH
static int16_t  g_temp_centi = 2500;
static uint16_t g_hum_centi  = 5500;

static void sim_task(void *arg)
{
    (void)arg;
    while (1) {
        // Simple bounded random-walk-ish movement
        // Temperature: +/- 5 centi-deg
        int t = g_temp_centi + ((esp_random() % 11) - 5);
        if (t < -4000) t = -4000; // -40.00°C
        if (t >  8500) t =  8500; // 85.00°C
        g_temp_centi = (int16_t)t;

        // Humidity: +/- 10 centi-%
        int h = (int)g_hum_centi + ((esp_random() % 21) - 10);
        if (h < 0)     h = 0;
        if (h > 10000) h = 10000; // 100.00%
        g_hum_centi = (uint16_t)h;

        vTaskDelay(pdMS_TO_TICKS(1500));
    }
}

void sensor_sim_init(void)
{
    xTaskCreate(sim_task, "sensor_sim_task", 3072, NULL, 4, NULL);
}

int16_t sensor_sim_get_temperature_centi(void)
{
    return g_temp_centi;
}

uint16_t sensor_sim_get_humidity_centi(void)
{
    return g_hum_centi;
}
