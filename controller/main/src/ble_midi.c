#include "ble_midi.h"

#include "esp_ble_conn_mgr.h"
#include "esp_ble_midi.h"
#include "esp_ble_midi_svc.h"
#include "esp_check.h"
#include "esp_log.h"
#include "led.h"
#include "midi.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

static const char *TAG = "BLE_MIDI";

static void ble_connect_event_handler(void *handler_args, esp_event_base_t base,
                                      int32_t id, void *event_data)
{
    if (base != BLE_CONN_MGR_EVENTS)
    {
        return;
    }

    switch (id)
    {
        case ESP_BLE_CONN_EVENT_CONNECTED:
            ESP_LOGI(TAG, "ESP_BLE_CONN_EVENT_CONNECTED");
            /* Reset notification and indication state on new connection */
            esp_ble_midi_set_notify_enabled(false);
            midi_performance_abort();
            /* Ask for low-latency params via conn_mgr: 7.5 ms, latency 0,
             * timeout 4 s. The central has the final say and may refuse or
             * adjust. */
            {
                uint16_t conn_handle = 0;
                if (esp_ble_conn_get_conn_handle(&conn_handle) == ESP_OK &&
                    conn_handle != 0)
                {
                    esp_ble_conn_params_t params = {
                        .itvl_min = 0x0006,
                        .itvl_max = 0x0006,
                        .latency = 0x0000,
                        .supervision_timeout = 400,
                        .min_ce_len = 0,
                        .max_ce_len = 0,
                    };
                    esp_err_t rc =
                        esp_ble_conn_update_params(conn_handle, &params);
                    if (rc != ESP_OK)
                    {
                        ESP_LOGW(TAG, "esp_ble_conn_update_params rc=%d", rc);
                    }
                }
            }
            led_blink(2, 1000);
            break;
        case ESP_BLE_CONN_EVENT_CCCD_UPDATE:
        {
            esp_ble_conn_cccd_update_t *cccd_update =
                (esp_ble_conn_cccd_update_t *)event_data;
            ESP_LOGI(TAG,
                     "CCCD updated: notify=%d, indicate=%d for char handle=%d",
                     cccd_update->notify_enable, cccd_update->indicate_enable,
                     cccd_update->char_handle);

            /* Check if this is the MIDI characteristic CCCD */
            static const uint8_t midi_char_uuid128[] = BLE_MIDI_CHAR_UUID128;
            bool is_midi_char = false;

            if (cccd_update->uuid_type == BLE_CONN_UUID_TYPE_128)
            {
                is_midi_char =
                    (memcmp(cccd_update->uuid.uuid128, midi_char_uuid128,
                            sizeof(midi_char_uuid128)) == 0);
            }

            if (is_midi_char)
            {
                /* Start MIDI task only when notification is enabled */
                if (cccd_update->notify_enable)
                {
                    /* Update MIDI notification and indication state */
                    esp_ble_midi_set_notify_enabled(true);
                    /* Clear every channel before a new performance starts */
                    midi_reset_output();
                }
                else
                {
                    esp_ble_midi_set_notify_enabled(false);
                    midi_performance_abort();
                }
            }

            break;
        }
        case ESP_BLE_CONN_EVENT_DISCONNECTED:
            ESP_LOGI(TAG, "ESP_BLE_CONN_EVENT_DISCONNECTED");
            /* Reset notification and indication state on disconnect */
            esp_ble_midi_set_notify_enabled(false);
            midi_performance_abort();
            break;
        default:
            break;
    }
}

esp_err_t ble_midi_init()
{
    ESP_LOGI(TAG, "init");

    static const uint8_t midi_service_uuid128[] = BLE_MIDI_SERVICE_UUID128;
    esp_ble_conn_config_t config = {
        .device_name = CONFIG_BLE_ADV_NAME,
        .broadcast_data = CONFIG_BLE_SUB_ADV,
        .include_service_uuid = 1,
        .adv_uuid_type = BLE_CONN_UUID_TYPE_128,
    };

    memcpy(config.adv_uuid128, midi_service_uuid128,
           sizeof(config.adv_uuid128));

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_RETURN_ON_ERROR(nvs_flash_erase(), TAG, "nvs_flash_erase()");
        ret = nvs_flash_init();
    }
    ESP_RETURN_ON_ERROR(ret, TAG, "nvs_flash_init() error");

    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG,
                        "esp_event_loop_create_default()");
    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(BLE_CONN_MGR_EVENTS, ESP_EVENT_ANY_ID,
                                   ble_connect_event_handler, NULL),
        TAG, "esp_event_handler_register()");

    ESP_RETURN_ON_ERROR(esp_ble_conn_init(&config), TAG, "esp_ble_conn_init()");
    ESP_RETURN_ON_ERROR(esp_ble_conn_set_mtu(185), TAG,
                        "esp_ble_conn_set_mtu()");
    ESP_RETURN_ON_ERROR(esp_ble_midi_svc_init(), TAG,
                        "esp_ble_midi_svc_init()");
    ESP_RETURN_ON_ERROR(esp_ble_midi_profile_init(), TAG,
                        "esp_ble_midi_profile_init()");

    if (esp_ble_conn_start() != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to start BLE connection manager");
        esp_ble_midi_profile_deinit();
        esp_ble_midi_svc_deinit();
        esp_ble_conn_deinit();
        esp_event_handler_unregister(BLE_CONN_MGR_EVENTS, ESP_EVENT_ANY_ID,
                                     ble_connect_event_handler);
        return ESP_FAIL;
    }

    return ESP_OK;
}
