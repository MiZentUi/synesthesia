#include <stdio.h>

#include "ble_midi.h"
#include "button.h"
#include "esp_err.h"
#include "esp_log.h"
#include "imu.h"
#include "led.h"

// static void button_hold_cb(void *arg, void *data)
// {
//     ESP_LOGI(TAG, "Button pressing!");
//     if (!esp_ble_midi_is_notify_enabled())
//     {
//         ESP_LOGW(TAG, "Notification disabled, exiting MIDI task");
//         return;
//     }

//     int channel = 0;
//     int note = 70;
//     int velocity = 100;
//     int ts = 500;
//     esp_err_t ret = esp_ble_midi_send_note_on(channel, note, velocity, ts);
//     ESP_ERROR_CHECK(ret);
// }

void app_main()
{
    ESP_ERROR_CHECK(led_init());
    ESP_ERROR_CHECK(ble_midi_init());
    ESP_ERROR_CHECK(button_init());
    ESP_ERROR_CHECK(imu_init());
}