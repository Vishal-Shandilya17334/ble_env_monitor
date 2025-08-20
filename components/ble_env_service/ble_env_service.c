#include <string.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_gatt_common_api.h"
#include "ble_env_service.h"

static const char *TAG = "BLE_ENV_SVC";

// UUIDs (16-bit)
#define ENV_SVC_UUID16          0x181A
#define TEMP_CHAR_UUID16        0x2A6E
#define HUM_CHAR_UUID16         0x2A6F

// GATT Profile/App
#define GATTS_APP_ID            0x55
#define PROFILE_NUM             1
#define PROFILE_IDX             0

// Handles from attribute table
enum {
    IDX_SVC,

    // Temperature char
    IDX_CHAR_TEMP,
    IDX_CHAR_VAL_TEMP,
    IDX_CHAR_CFG_TEMP,   // CCCD

    // Humidity char
    IDX_CHAR_HUM,
    IDX_CHAR_VAL_HUM,
    IDX_CHAR_CFG_HUM,    // CCCD

    HRS_IDX_NB,
};

static uint16_t g_gatts_if = ESP_GATT_IF_NONE;
static uint16_t g_conn_id  = 0xFFFF;
static bool     g_is_connected = false;
static bool     g_temp_notify_enabled = false;
static bool     g_hum_notify_enabled  = false;

// Little-endian values (as per GATT default)
static int16_t  g_temp_centi = 2500;   // 25.00°C default
static uint16_t g_hum_centi  = 6000;   // 60.00% default

// Attribute values (storage)
static uint8_t temp_val[2];
static uint8_t hum_val[2];

static uint16_t g_attr_handle_table[HRS_IDX_NB];

// ----------------------------- Attribute Table -----------------------------

// Primary Service Declaration
static const uint16_t primary_service_uuid = ESP_GATT_UUID_PRI_SERVICE;

// Characteristic Declaration UUID and properties
static const uint16_t character_declaration_uuid = ESP_GATT_UUID_CHAR_DECLARE;
static const uint8_t  char_prop_read_notify      = ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY;

// Client Characteristic Configuration Descriptor (CCCD)
static const uint16_t character_client_config_uuid = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static uint8_t cccd_default[2] = {0x00, 0x00}; // notifications disabled

// 16-bit UUID wrappers
static const esp_gatts_attr_db_t gatt_db[HRS_IDX_NB] = {

    // Service: Environmental Sensing (0x181A)
    [IDX_SVC] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t*)&primary_service_uuid, ESP_GATT_PERM_READ,
         sizeof(uint16_t), sizeof(uint16_t), (uint8_t*)&(uint16_t){ENV_SVC_UUID16}}
    },

    // ----- Temperature Characteristic -----
    // Char declaration
    [IDX_CHAR_TEMP] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t*)&character_declaration_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t*)&(uint8_t){char_prop_read_notify}}
    },
    // Char value
    [IDX_CHAR_VAL_TEMP] = {
        {ESP_GATT_AUTO_RSP},
        {(uint16_t)ESP_GATT_UUID_16_BIT, (uint8_t*)&(uint16_t){TEMP_CHAR_UUID16}, ESP_GATT_PERM_READ,
         sizeof(temp_val), sizeof(temp_val), (uint8_t*)temp_val}
    },
    // CCCD
    [IDX_CHAR_CFG_TEMP] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t*)&character_client_config_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
         sizeof(cccd_default), sizeof(cccd_default), (uint8_t*)cccd_default}
    },

    // ----- Humidity Characteristic -----
    // Char declaration
    [IDX_CHAR_HUM] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t*)&character_declaration_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t*)&(uint8_t){char_prop_read_notify}}
    },
    // Char value
    [IDX_CHAR_VAL_HUM] = {
        {ESP_GATT_AUTO_RSP},
        {(uint16_t)ESP_GATT_UUID_16_BIT, (uint8_t*)&(uint16_t){HUM_CHAR_UUID16}, ESP_GATT_PERM_READ,
         sizeof(hum_val), sizeof(hum_val), (uint8_t*)hum_val}
    },
    // CCCD
    [IDX_CHAR_CFG_HUM] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t*)&character_client_config_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
         sizeof(cccd_default), sizeof(cccd_default), (uint8_t*)cccd_default}
    },
};

// ----------------------------- GAP (Advertising) -----------------------------

static uint16_t service_uuid_16 = ENV_SVC_UUID16;

static esp_ble_adv_data_t adv_data = {
    .set_scan_rsp = false,
    .include_name = true,
    .include_txpower = false,
    .min_interval = 0x00,    // not used here
    .max_interval = 0x00,
    .appearance = 0x0000,
    .manufacturer_len = 0,
    .p_manufacturer_data = NULL,
    .service_data_len = 0,
    .p_service_data = NULL,
    .service_uuid_len = sizeof(service_uuid_16),
    .p_service_uuid = (uint8_t *)&service_uuid_16,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

static esp_ble_adv_params_t adv_params = {
    .adv_int_min        = 0x20,
    .adv_int_max        = 0x40,
    .adv_type           = ADV_TYPE_IND,
    .own_addr_type      = BLE_ADDR_TYPE_PUBLIC,
    .channel_map        = ADV_CHNL_ALL,
    .adv_filter_policy  = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

// ----------------------------- Helpers -----------------------------

static void pack_values_le(void)
{
    // int16 temperature
    temp_val[0] = (uint8_t)(g_temp_centi & 0xFF);
    temp_val[1] = (uint8_t)((g_temp_centi >> 8) & 0xFF);

    // uint16 humidity
    hum_val[0] = (uint8_t)(g_hum_centi & 0xFF);
    hum_val[1] = (uint8_t)((g_hum_centi >> 8) & 0xFF);
}

// ----------------------------- GATTS Events -----------------------------

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
        esp_ble_gap_start_advertising(&adv_params);
        break;
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        if (param->adv_start_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGE(TAG, "Advertising start failed");
        }
        break;
    default:
        break;
    }
}

static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param)
{
    switch (event) {
    case ESP_GATTS_REG_EVT: {
        ESP_LOGI(TAG, "GATTS register app_id=%d status=%d", param->reg.app_id, param->reg.status);

        // Set device name (appears in nRF Connect)
        esp_ble_gap_set_device_name("ESP32 EnvMon");

        // Configure advertising payload
        esp_ble_gap_config_adv_data(&adv_data);

        // Create attribute table
        esp_err_t ret = esp_ble_gatts_create_attr_tab(gatt_db, gatts_if, HRS_IDX_NB, 0);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Create attr table failed: %s", esp_err_to_name(ret));
        }
        break;
    }
    case ESP_GATTS_CREAT_ATTR_TAB_EVT: {
        if (param->add_attr_tab.status != ESP_GATT_OK) {
            ESP_LOGE(TAG, "Attr table create failed, error code=0x%x", param->add_attr_tab.status);
            break;
        }
        if (param->add_attr_tab.num_handle != HRS_IDX_NB) {
            ESP_LOGE(TAG, "Attr table num handle mismatch (%d != %d)", param->add_attr_tab.num_handle, HRS_IDX_NB);
            break;
        }
        memcpy(g_attr_handle_table, param->add_attr_tab.handles, sizeof(g_attr_handle_table));

        // Start the service
        esp_ble_gatts_start_service(g_attr_handle_table[IDX_SVC]);
        break;
    }
    case ESP_GATTS_CONNECT_EVT:
        g_is_connected = true;
        g_conn_id = param->connect.conn_id;
        ESP_LOGI(TAG, "Client connected, conn_id=%d", g_conn_id);
        break;

    case ESP_GATTS_DISCONNECT_EVT:
        g_is_connected = false;
        g_temp_notify_enabled = false;
        g_hum_notify_enabled  = false;
        ESP_LOGI(TAG, "Client disconnected, restarting advertising");
        esp_ble_gap_start_advertising(&adv_params);
        break;

    case ESP_GATTS_WRITE_EVT: {
        // Handle CCCD writes for notifications
        uint16_t handle = param->write.handle;
        if (handle == g_attr_handle_table[IDX_CHAR_CFG_TEMP] && param->write.len == 2) {
            uint16_t cfg = param->write.value[0] | (param->write.value[1] << 8);
            g_temp_notify_enabled = (cfg & 0x0001) ? true : false;
            ESP_LOGI(TAG, "Temp notify %s", g_temp_notify_enabled ? "ENABLED" : "DISABLED");
        } else if (handle == g_attr_handle_table[IDX_CHAR_CFG_HUM] && param->write.len == 2) {
            uint16_t cfg = param->write.value[0] | (param->write.value[1] << 8);
            g_hum_notify_enabled = (cfg & 0x0001) ? true : false;
            ESP_LOGI(TAG, "Hum  notify %s", g_hum_notify_enabled ? "ENABLED" : "DISABLED");
        }
        break;
    }

    default:
        break;
    }
}

// ----------------------------- Public API -----------------------------

esp_err_t ble_env_service_init(void)
{
    // NVS is required by BT stack
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Release classic BT memory, keep BLE only (optional but saves RAM)
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret) {
        ESP_LOGE(TAG, "BT Controller init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret) {
        ESP_LOGE(TAG, "BT Controller enable failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bluedroid_init();
    if (ret) {
        ESP_LOGE(TAG, "Bluedroid init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bluedroid_enable();
    if (ret) {
        ESP_LOGE(TAG, "Bluedroid enable failed: %s", esp_err_to_name(ret));
        return ret;
    }

    // Register callbacks
    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_event_handler));
    ESP_ERROR_CHECK(esp_ble_gatts_register_callback(gatts_event_handler));
    ESP_ERROR_CHECK(esp_ble_gatts_app_register(GATTS_APP_ID));

    // Prepare initial packed values
    pack_values_le();

    return ESP_OK;
}

void ble_env_set_values(int16_t temp_centi, uint16_t hum_centi)
{
    g_temp_centi = temp_centi;
    g_hum_centi  = hum_centi;
    pack_values_le();

    // Update attribute values
    esp_ble_gatts_set_attr_value(g_attr_handle_table[IDX_CHAR_VAL_TEMP], sizeof(temp_val), temp_val);
    esp_ble_gatts_set_attr_value(g_attr_handle_table[IDX_CHAR_VAL_HUM],  sizeof(hum_val),  hum_val);

    // Notify if connected and subscribed
    if (g_is_connected && g_temp_notify_enabled) {
        esp_ble_gatts_send_indicate(g_gatts_if, g_conn_id, g_attr_handle_table[IDX_CHAR_VAL_TEMP],
                                    sizeof(temp_val), temp_val, false);
    }
    if (g_is_connected && g_hum_notify_enabled) {
        esp_ble_gatts_send_indicate(g_gatts_if, g_conn_id, g_attr_handle_table[IDX_CHAR_VAL_HUM],
                                    sizeof(hum_val), hum_val, false);
    }
}
