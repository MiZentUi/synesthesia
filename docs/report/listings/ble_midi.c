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
            esp_ble_midi_set_notify_enabled(false);
            midi_performance_abort();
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
                if (cccd_update->notify_enable)
                {
                    esp_ble_midi_set_notify_enabled(true);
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
            esp_ble_midi_set_notify_enabled(false);
            midi_performance_abort();
            break;
        default:
            break;
    }
}
