/*
 * BLE GATT Server - DHT22 Temperature & Humidity Sensor
 * * FINAL STABLE VERSION:
 * 1. Safe Task Critical Sections for DHT22 timing.
 * 2. Relaxed BLE connection parameters to prevent Error 133/22.
 * 3. Proper CCCD write acknowledgment for notifications.
 * 4. Switched to GPIO 4 (safer than GPIO 5).
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_main.h"
#include "esp_gatt_common_api.h"
#include "driver/gpio.h"
#include "rom/ets_sys.h"

// ─────────────────────────────────────────────
//  CONFIG
// ─────────────────────────────────────────────
#define DEVICE_NAME         "DHT22_Sensor"
#define DHT22_GPIO          GPIO_NUM_4 // Changed to GPIO 4 for better stability

#define GATTS_SERVICE_UUID  0xFF01
#define GATTS_CHAR_UUID     0xFF02
#define GATTS_DESCR_UUID    0x2902
#define GATTS_HANDLE_NUM    8
#define APP_ID              0

static const char *TAG = "BLE_DHT22";

// ─────────────────────────────────────────────
//  GLOBAL STATE
// ─────────────────────────────────────────────
static uint16_t gatts_if_global    = ESP_GATT_IF_NONE;
static uint16_t conn_id_global     = 0xFFFF;
static uint16_t char_handle        = 0;
static bool     notify_enabled     = false;
static bool     ble_connected      = false;
static char     last_payload[20]   = "Waiting...";

// Mux to protect DHT22 timing
static portMUX_TYPE dht_mux = portMUX_INITIALIZER_UNLOCKED;

// ─────────────────────────────────────────────
//  DHT22 DRIVER
// ─────────────────────────────────────────────

static bool dht22_read(float *temp_c, float *humidity)
{
    uint8_t data[5] = {0};
    int timeout;

    // Start signal
    gpio_set_direction(DHT22_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(DHT22_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(20));

    gpio_set_level(DHT22_GPIO, 1);
    ets_delay_us(40);
    gpio_set_direction(DHT22_GPIO, GPIO_MODE_INPUT);

    // Timing Critical Section
    portENTER_CRITICAL(&dht_mux);

    timeout = 200;
    while (gpio_get_level(DHT22_GPIO) == 1) { if (--timeout == 0) { portEXIT_CRITICAL(&dht_mux); return false; } ets_delay_us(1); }

    timeout = 200;
    while (gpio_get_level(DHT22_GPIO) == 0) { if (--timeout == 0) { portEXIT_CRITICAL(&dht_mux); return false; } ets_delay_us(1); }

    timeout = 200;
    while (gpio_get_level(DHT22_GPIO) == 1) { if (--timeout == 0) { portEXIT_CRITICAL(&dht_mux); return false; } ets_delay_us(1); }

    for (int i = 0; i < 40; i++) {
        timeout = 200;
        while (gpio_get_level(DHT22_GPIO) == 0) { if (--timeout == 0) { portEXIT_CRITICAL(&dht_mux); return false; } ets_delay_us(1); }

        ets_delay_us(35);
        if (gpio_get_level(DHT22_GPIO) == 1) {
            data[i / 8] |= (1 << (7 - (i % 8)));
        }

        timeout = 200;
        while (gpio_get_level(DHT22_GPIO) == 1) { if (--timeout == 0) { portEXIT_CRITICAL(&dht_mux); return false; } ets_delay_us(1); }
    }

    portEXIT_CRITICAL(&dht_mux);

    uint8_t checksum = (data[0] + data[1] + data[2] + data[3]) & 0xFF;
    if (checksum != data[4]) return false;

    uint16_t raw_hum  = (data[0] << 8) | data[1];
    uint16_t raw_temp = (data[2] << 8) | data[3];
    float sign = (raw_temp & 0x8000) ? -1.0f : 1.0f;
    raw_temp &= 0x7FFF;

    *humidity = raw_hum  / 10.0f;
    *temp_c   = sign * raw_temp / 10.0f;

    return true;
}

// ─────────────────────────────────────────────
//  BLE ADVERTISING & PARAMS
// ─────────────────────────────────────────────

static esp_ble_adv_data_t adv_data = {
    .set_scan_rsp        = false,
    .include_name        = true,
    .include_txpower     = true,
    .min_interval        = 0x0006,
    .max_interval        = 0x0010,
    .appearance          = 0x00,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

static esp_ble_adv_params_t adv_params = {
    .adv_int_min       = 0x20,
    .adv_int_max       = 0x40,
    .adv_type          = ADV_TYPE_IND,
    .own_addr_type     = BLE_ADDR_TYPE_PUBLIC,
    .channel_map       = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

// ─────────────────────────────────────────────
//  GAP EVENT HANDLER
// ─────────────────────────────────────────────

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    if (event == ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT) {
        esp_ble_gap_start_advertising(&adv_params);
    }
}

// ─────────────────────────────────────────────
//  GATTS EVENT HANDLER
// ─────────────────────────────────────────────

static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param)
{
    switch (event) {
    case ESP_GATTS_REG_EVT: {
        gatts_if_global = gatts_if;
        esp_ble_gap_set_device_name(DEVICE_NAME);
        esp_ble_gap_config_adv_data(&adv_data);

        esp_gatt_srvc_id_t service_id = {
            .is_primary = true,
            .id = { .inst_id = 0, .uuid = { .len = ESP_UUID_LEN_16, .uuid = { .uuid16 = GATTS_SERVICE_UUID } } }
        };
        esp_ble_gatts_create_service(gatts_if, &service_id, GATTS_HANDLE_NUM);
        break;
    }
    case ESP_GATTS_CREATE_EVT: {
        uint16_t svc_handle = param->create.service_handle;
        esp_ble_gatts_start_service(svc_handle);

        esp_bt_uuid_t char_uuid = { .len = ESP_UUID_LEN_16, .uuid = { .uuid16 = GATTS_CHAR_UUID } };
        esp_ble_gatts_add_char(svc_handle, &char_uuid,
                               ESP_GATT_PERM_READ,
                               ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY,
                               NULL, NULL);
        break;
    }
    case ESP_GATTS_ADD_CHAR_EVT: {
        char_handle = param->add_char.attr_handle;
        esp_bt_uuid_t descr_uuid = { .len = ESP_UUID_LEN_16, .uuid = { .uuid16 = GATTS_DESCR_UUID } };
        esp_ble_gatts_add_char_descr(param->add_char.service_handle, &descr_uuid,
                                     ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
                                     NULL, NULL);
        break;
    }
    case ESP_GATTS_CONNECT_EVT: {
        ESP_LOGI(TAG, "Phone connected!");
        conn_id_global = param->connect.conn_id;
        ble_connected  = true;

        // THE FIX FOR ERROR 22/133: More relaxed connection parameters
        esp_ble_conn_update_params_t conn_params = {0};
        memcpy(conn_params.bda, param->connect.remote_bda, sizeof(esp_bd_addr_t));
        conn_params.latency = 0;
        conn_params.max_int = 0x50;    // ~100ms
        conn_params.min_int = 0x30;    // ~60ms
        conn_params.timeout = 1000;    // 10 Seconds timeout
        
        esp_ble_gap_update_conn_params(&conn_params);
        break;
    }
    case ESP_GATTS_DISCONNECT_EVT: {
        ESP_LOGI(TAG, "Phone disconnected");
        ble_connected  = false;
        notify_enabled = false;
        esp_ble_gap_start_advertising(&adv_params);
        break;
    }
    case ESP_GATTS_WRITE_EVT: {
        if (param->write.len == 2) {
            uint16_t desc_val = param->write.value[0] | (param->write.value[1] << 8);
            if (desc_val == 0x0001) {
                notify_enabled = true;
                ESP_LOGI(TAG, "Notifications ENABLED");
            } else {
                notify_enabled = false;
                ESP_LOGI(TAG, "Notifications DISABLED");
            }
        }
        
        // THE FIX FOR NOTIFICATIONS: Must acknowledge the write request!
        if (param->write.need_rsp) {
            esp_ble_gatts_send_response(gatts_if, param->write.conn_id, param->write.trans_id, ESP_GATT_OK, NULL);
        }
        break;
    }
    case ESP_GATTS_READ_EVT: {
        esp_gatt_rsp_t rsp;
        memset(&rsp, 0, sizeof(esp_gatt_rsp_t));
        rsp.attr_value.handle = param->read.handle;
        rsp.attr_value.len = strlen(last_payload);
        memcpy(rsp.attr_value.value, last_payload, rsp.attr_value.len);
        esp_ble_gatts_send_response(gatts_if, param->read.conn_id, param->read.trans_id, ESP_GATT_OK, &rsp);
        break;
    }
    default:
        break;
    }
}

// ─────────────────────────────────────────────
//  SENSOR TASK
// ─────────────────────────────────────────────

static void sensor_task(void *arg)
{
    float temp_c   = 0.0f;
    float humidity = 0.0f;

    vTaskDelay(pdMS_TO_TICKS(2000));
    ESP_LOGI(TAG, "Sensor Task Started...");

    while (1) {
        if (dht22_read(&temp_c, &humidity)) {
            snprintf(last_payload, sizeof(last_payload), "T:%.1f H:%.1f", temp_c, humidity);
            printf("SERIAL MONITOR -> Temp: %.1f°C, Hum: %.1f%%\n", temp_c, humidity);

            if (ble_connected && notify_enabled && gatts_if_global != ESP_GATT_IF_NONE) {
                esp_ble_gatts_send_indicate(
                    gatts_if_global,
                    conn_id_global,
                    char_handle,
                    strlen(last_payload),
                    (uint8_t *)last_payload,
                    false
                );
            }
        } else {
            printf("SERIAL MONITOR -> Sensor Read Error\n");
        }

        vTaskDelay(pdMS_TO_TICKS(2500));
    }
}

// ─────────────────────────────────────────────
//  APP MAIN
// ─────────────────────────────────────────────

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));

    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_event_handler));
    ESP_ERROR_CHECK(esp_ble_gatts_register_callback(gatts_event_handler));
    ESP_ERROR_CHECK(esp_ble_gatts_app_register(APP_ID));
    
    ESP_ERROR_CHECK(esp_ble_gatt_set_local_mtu(500));

    xTaskCreatePinnedToCore(sensor_task, "sensor_task", 4096, NULL, 5, NULL, 1);
    
    ESP_LOGI(TAG, "Setup Complete! Running on GPIO 4.");
}
