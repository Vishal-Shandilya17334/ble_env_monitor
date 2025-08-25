#include <string.h>
#include "esp_log.h"
#include "nvs_flash.h"

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_controller.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_device.h"

#define DEVICE_NAME            "ESP32-ENV"
#define ENV_SVC_UUID16         0x181A     // Environmental Sensing Service
#define TEMP_CHAR_UUID16       0x2A6E     // Temperature (int16, 0.01°C)
#define HUMI_CHAR_UUID16       0x2A6F     // Humidity   (uint16, 0.01%)

static const char *TAG = "BLE_ENV_SVC";

/* Attribute indexes in the table */
enum {
    IDX_SVC,

    IDX_TEMP_CHAR,
    IDX_TEMP_VAL,
    IDX_TEMP_CCCD,

    IDX_HUMI_CHAR,
    IDX_HUMI_VAL,
    IDX_HUMI_CCCD,

    HRS_IDX_NB,
};

/* GATT handles populated after create_attr_tab */
static uint16_t gatt_if_handle = 0;
static uint16_t conn_id = 0xFFFF;
static bool     is_connected = false;
static bool     notify_temp_enabled = false;
static bool     notify_humi_enabled = false;

/* Values (little-endian) */
static int16_t  temp_centi = 2500;
static uint16_t humi_centi = 6000;

/* GATT interface from register event */
static esp_gatt_if_t g_gatts_if = ESP_GATT_IF_NONE;

/* Advertisement: include service UUID 0x181A */
static uint8_t adv_service_uuid16[2] = { ENV_SVC_UUID16 & 0xFF, (ENV_SVC_UUID16 >> 8) & 0xFF };

static esp_ble_adv_data_t adv_data = {
    .set_scan_rsp = false,
    .include_name = true,
    .include_txpower = false,
    .min_interval = 0x20,
    .max_interval = 0x40,
    .appearance = 0x00,
    .manufacturer_len = 0,
    .p_manufacturer_data = NULL,
    .service_data_len = 0,
    .p_service_data = NULL,
    .service_uuid_len = sizeof(adv_service_uuid16),
    .p_service_uuid = adv_service_uuid16,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

static esp_ble_adv_params_t adv_params = {
    .adv_int_min       = 0x40,
    .adv_int_max       = 0x60,
    .adv_type          = ADV_TYPE_IND,
    .own_addr_type     = BLE_ADDR_TYPE_PUBLIC,
    .channel_map       = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

/* Attribute Table (Primary Service + Char Decls + Values + CCCDs) */
static const uint16_t primary_service_uuid      = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t character_declaration_uuid= ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t client_char_cfg_uuid      = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;

static const uint8_t char_prop_read_notify = ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY;

/* Initial values */
static uint8_t temp_val_le[2] = { 0xC4, 0x09 };  // 2500 = 0x09C4
static uint8_t humi_val_le[2] = { 0x70, 0x17 };  // 6000 = 0x1770
static uint8_t cccd_disabled[2] = { 0x00, 0x00 };

static esp_gatts_attr_db_t gatt_db[HRS_IDX_NB] = {
    // Primary Service: Environmental Sensing (0x181A)
    [IDX_SVC] =
    {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&primary_service_uuid, ESP_GATT_PERM_READ,
                           sizeof(uint16_t), sizeof(uint16_t), (uint8_t *)&(uint16_t){ENV_SVC_UUID16}}},

    // Temperature Characteristic Declaration
    [IDX_TEMP_CHAR] =
    {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
                           sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&(uint8_t){char_prop_read_notify}}},
    // Temperature Characteristic Value
    [IDX_TEMP_VAL] =
    {{ESP_GATT_AUTO_RSP}, {(uint16_t)ESP_UUID_LEN_16, (uint8_t *)&(uint16_t){TEMP_CHAR_UUID16},
                           ESP_GATT_PERM_READ, sizeof(temp_val_le), sizeof(temp_val_le), temp_val_le}},
    // Temperature CCCD
    [IDX_TEMP_CCCD] =
    {{ESP_GATT_AUTO_RSP}, {(uint16_t)ESP_UUID_LEN_16, (uint8_t *)&client_char_cfg_uuid,
                           ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
                           sizeof(cccd_disabled), sizeof(cccd_disabled), cccd_disabled}},

    // Humidity Characteristic Declaration
    [IDX_HUMI_CHAR] =
    {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
                           sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&(uint8_t){char_prop_read_notify}}},
    // Humidity Characteristic Value
    [IDX_HUMI_VAL] =
    {{ESP_GATT_AUTO_RSP}, {(uint16_t)ESP_UUID_LEN_16, (uint8_t *)&(uint16_t){HUMI_CHAR_UUID16},
                           ESP_GATT_PERM_READ, sizeof(humi_val_le), sizeof(humi_val_le), humi_val_le}},
    // Humidity CCCD
    [IDX_HUMI_CCCD] =
    {{ESP_GATT_AUTO_RSP}, {(uint16_t)ESP_UUID_LEN_16, (uint8_t *)&client_char_cfg_uuid,
                           ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
                           sizeof(cccd_disabled), sizeof(cccd_disabled), cccd_disabled}},
};

static uint16_t handle_table[HRS_IDX_NB];

/* Forward declarations */
static void gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param);
static void gatts_cb(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param);

static void start_advertising(void)
{
    esp_ble_gap_start_advertising(&adv_params);
}

/* ==== GAP callback ==== */
static void gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
        start_advertising();
        break;
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        ESP_LOGI(TAG, "Advertising start: %s", (param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS) ? "OK" : "FAILED");
        break;
    case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
        ESP_LOGI(TAG, "Conn params updated: min_int=%d max_int=%d conn_int=%d",
                 param->update_conn_params.min_int, param->update_conn_params.max_int, param->update_conn_params.conn_int);
        break;
    default:
        break;
    }
}

/* ==== GATTS callback ==== */
static void gatts_cb(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param)
{
    switch (event) {
    case ESP_GATTS_REG_EVT:
        g_gatts_if = gatts_if;
        ESP_ERROR_CHECK(esp_ble_gap_set_device_name(DEVICE_NAME));
        ESP_ERROR_CHECK(esp_ble_gap_config_adv_data(&adv_data));

        ESP_ERROR_CHECK(esp_ble_gatts_create_attr_tab(gatt_db, gatts_if, HRS_IDX_NB, 0));
        break;

    case ESP_GATTS_CREAT_ATTR_TAB_EVT:
        if (param->add_attr_tab.status == ESP_GATT_OK && param->add_attr_tab.num_handle == HRS_IDX_NB) {
            memcpy(handle_table, param->add_attr_tab.handles, sizeof(handle_table));
            ESP_LOGI(TAG, "Attribute table created, start service");
            ESP_ERROR_CHECK(esp_ble_gatts_start_service(handle_table[IDX_SVC]));
        } else {
            ESP_LOGE(TAG, "Create attr table failed, status 0x%x", param->add_attr_tab.status);
        }
        break;

    case ESP_GATTS_CONNECT_EVT:
        is_connected = true;
        conn_id = param->connect.conn_id;
        ESP_LOGI(TAG, "Client connected, conn_id=%d", conn_id);
        break;

    case ESP_GATTS_DISCONNECT_EVT:
        is_connected = false;
        conn_id = 0xFFFF;
        notify_temp_enabled = false;
        notify_humi_enabled = false;
        ESP_LOGI(TAG, "Client disconnected, restart advertising");
        start_advertising();
        break;

    case ESP_GATTS_WRITE_EVT:
        if (!param->write.is_prep) {
            uint16_t handle = param->write.handle;

            if (handle == handle_table[IDX_TEMP_CCCD] && param->write.len == 2) {
                notify_temp_enabled = (param->write.value[0] & 0x01);
                ESP_LOGI(TAG, "Temp notify: %s", notify_temp_enabled ? "ENABLED" : "DISABLED");
            } else if (handle == handle_table[IDX_HUMI_CCCD] && param->write.len == 2) {
                notify_humi_enabled = (param->write.value[0] & 0x01);
                ESP_LOGI(TAG, "Humi notify: %s", notify_humi_enabled ? "ENABLED" : "DISABLED");
            }
        }
        break;

    default:
        break;
    }
}

/* ==== Public API ==== */
esp_err_t ble_env_service_init(void)
{
    esp_err_t ret;

    // NVS (required by BT stack)
    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    // Only BLE, release Classic BT memory
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    esp_bt_controller_config_t bt_cfg = ESP_BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));

    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_cb));
    ESP_ERROR_CHECK(esp_ble_gatts_register_callback(gatts_cb));
    ESP_ERROR_CHECK(esp_ble_gatts_app_register(0x55)); // arbitrary app id

    ESP_LOGI(TAG, "BLE Environmental Service initialized");
    return ESP_OK;
}

static inline void le16_encode(uint8_t out[2], uint16_t v)
{
    out[0] = (uint8_t)(v & 0xFF);
    out[1] = (uint8_t)((v >> 8) & 0xFF);
}

void ble_env_update_values(int16_t t_centi, uint16_t h_centi)
{
    temp_centi = t_centi;
    humi_centi = h_centi;

    uint8_t t_le[2]; le16_encode(t_le, (uint16_t)temp_centi);
    uint8_t h_le[2]; le16_encode(h_le, humi_centi);

    // Update database values
    if (handle_table[IDX_TEMP_VAL]) {
        esp_ble_gatts_set_attr_value(handle_table[IDX_TEMP_VAL], sizeof(t_le), t_le);
    }
    if (handle_table[IDX_HUMI_VAL]) {
        esp_ble_gatts_set_attr_value(handle_table[IDX_HUMI_VAL], sizeof(h_le), h_le);
    }

    // Send notifications if enabled & connected
    if (is_connected && conn_id != 0xFFFF) {
        if (notify_temp_enabled) {
            esp_ble_gatts_send_indicate(g_gatts_if, conn_id, handle_table[IDX_TEMP_VAL],
                                        sizeof(t_le), t_le, false);
        }
        if (notify_humi_enabled) {
            esp_ble_gatts_send_indicate(g_gatts_if, conn_id, handle_table[IDX_HUMI_VAL],
                                        sizeof(h_le), h_le, false);
        }
    }
}
