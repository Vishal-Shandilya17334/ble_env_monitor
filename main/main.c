#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"

static const char *TAG = "BLE_ENV_MONITOR";

void app_main(void)
{
    ESP_LOGI(TAG, "Project BLE_ENV_MONITOR started!");

    while (1) {
        ESP_LOGI(TAG, "Heartbeat - system running...");
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
