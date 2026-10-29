#include "button.h"

#include "button_gpio.h"
#include "driver/gpio.h"
#include "esp_ble_midi.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "imu.h"
#include "iot_button.h"
#include "led.h"
#include "sdkconfig.h"

static const char *TAG = "BUTTON";

static bool midi_active = false;

static void on_double_click(void *arg, void *data)
{
    ESP_LOGI(TAG, "double click");
    led_blink(1, 1000);
    esp_ble_midi_send_note_on(0, 30, 100, 100);
}

static void on_triple_click(void *arg, void *data)
{
    ESP_LOGI(TAG, "triple");
    led_blink(2, 1000);
    esp_ble_midi_send_note_on(0, 50, 100, 100);
}

static void on_quintuple_click(void *arg, void *data)
{
    ESP_LOGI(TAG, "quintuple");
    led_blink(3, 1000);
    imu_calibrate();
    esp_ble_midi_send_note_on(0, 70, 100, 100);
}

static void on_long_press_start(void *arg, void *data)
{
    ESP_LOGI(TAG, "long press start");
    midi_active = true;
    ESP_LOGI(TAG, "midi on");
}

static void on_long_press_up(void *arg, void *data)
{
    ESP_LOGI(TAG, "long press end");
    if (midi_active)
    {
        midi_active = false;
        ESP_LOGI(TAG, "midi off");
    }
}

esp_err_t button_init()
{
    ESP_LOGI(TAG, "init");

    uint8_t active_level = 1;

    const button_gpio_config_t btn_gpio_cfg = {
        .gpio_num = CONFIG_BUTTON_IN_GPIO,
        .active_level = active_level,
        .disable_pull = false,
    };

    const button_config_t btn_cfg = {
        .long_press_time = 400,
        .short_press_time = 300,
    };

    ESP_RETURN_ON_ERROR(
        gpio_set_direction(CONFIG_BUTTON_POWER_GPIO, GPIO_MODE_OUTPUT), TAG,
        "gpio_set_direction(CONFIG_BUTTON_POWER_GPIO)");
    ESP_RETURN_ON_ERROR(
        gpio_set_level(CONFIG_BUTTON_POWER_GPIO, active_level), TAG,
        "gpio_set_level(CONFIG_BUTTON_POWER_GPIO, active_level)");

    button_handle_t btn;
    ESP_RETURN_ON_ERROR(
        iot_button_new_gpio_device(&btn_cfg, &btn_gpio_cfg, &btn), TAG,
        "iot_button_new_gpio_device()");

    ESP_RETURN_ON_ERROR(iot_button_register_cb(btn, BUTTON_LONG_PRESS_START,
                                               NULL, on_long_press_start, NULL),
                        TAG, "iot_button_register_cb(BUTTON_LONG_PRESS_START)");

    ESP_RETURN_ON_ERROR(iot_button_register_cb(btn, BUTTON_LONG_PRESS_UP, NULL,
                                               on_long_press_up, NULL),
                        TAG, "iot_button_register_cb(BUTTON_LONG_PRESS_UP)");

    ESP_RETURN_ON_ERROR(iot_button_register_cb(btn, BUTTON_DOUBLE_CLICK, NULL,
                                               on_double_click, NULL),
                        TAG, "iot_button_register_cb(BUTTON_DOUBLE_CLICK)");

    static button_event_args_t args = {
        .multiple_clicks.clicks = 3,
    };
    ESP_RETURN_ON_ERROR(
        iot_button_register_cb(btn, BUTTON_MULTIPLE_CLICK, &args,
                               on_triple_click, NULL),
        TAG, "iot_button_register_cb(BUTTON_MULTIPLE_CLICK) clicks=%i",
        args.multiple_clicks.clicks);

    args.multiple_clicks.clicks = 5;
    ESP_RETURN_ON_ERROR(
        iot_button_register_cb(btn, BUTTON_MULTIPLE_CLICK, &args,
                               on_quintuple_click, NULL),
        TAG, "iot_button_register_cb(BUTTON_MULTIPLE_CLICK) clicks=%i",
        args.multiple_clicks.clicks);

    return ESP_OK;
}