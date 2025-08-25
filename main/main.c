#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "ble_env_service.h"
#include "sensor_sim.h"

static const char *TAG = "APP_MAIN";

void app_main(void)
{
    ESP_ERROR_CHECK(ble_env_service_init());
    ESP_LOGI(TAG, "Started BLE service, advertising Environmental Sensing");

    // Periodically simulate new measurements and push to BLE
    while (1) {
        int16_t t = sensor_sim_get_temperature_centi();  // e.g., 2500 = 25.00°C
        uint16_t h = sensor_sim_get_humidity_centi();    // e.g., 6000 = 60.00%

        ble_env_update_values(t, h);

        // Log for debugging
        ESP_LOGI(TAG, "Temp=%d.%02d C, Humi=%d.%02d %%", t/100, abs(t%100), h/100, h%100);

        vTaskDelay(pdMS_TO_TICKS(2000)); // every 2 seconds
    }
}
