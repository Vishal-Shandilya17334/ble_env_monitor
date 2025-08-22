#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "sensor_sim.h"
#include "ble_env_service.h"

static const char *TAG = "APP";

static void publisher_task(void *arg)
{
    while (1) {
        // Read simulated values (centi-units)
        int16_t temp_centi = sensor_sim_get_temperature_centi();   // e.g., 2500 = 25.00°C
        uint16_t hum_centi = sensor_sim_get_humidity_centi();      // e.g., 6000 = 60.00%

        // Push to BLE service (updates attribute value + notify if subscribed)
        ble_env_set_values(temp_centi, hum_centi);

        ESP_LOGI(TAG, "Updated: Temp=%d (%.2f °C), Hum=%u (%.2f %%)",
                 temp_centi, temp_centi / 100.0f,
                 hum_centi, hum_centi / 100.0f);

        vTaskDelay(pdMS_TO_TICKS(2000)); // every 2 seconds
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Project BLE_ENV_MONITOR started!");

    // Start sensor simulator
    sensor_sim_init();

    // Start BLE GATT server (Environmental Sensing Service)
    esp_err_t err = ble_env_service_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BLE init failed: %s", esp_err_to_name(err));
        return;
    }

    // Periodically publish values
    xTaskCreate(publisher_task, "publisher_task", 4096, NULL, 5, NULL);
}
