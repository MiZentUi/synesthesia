#include "ble_midi.h"
#include "button.h"
#include "esp_err.h"
#include "imu.h"
#include "led.h"
#include "midi.h"

void app_main()
{
    ESP_ERROR_CHECK(led_init());
    ESP_ERROR_CHECK(midi_init());
    ESP_ERROR_CHECK(ble_midi_init());
    ESP_ERROR_CHECK(imu_init());
    ESP_ERROR_CHECK(button_init());
}
