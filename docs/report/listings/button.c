static void on_double_click(void *arg, void *data)
{
    ESP_LOGI(TAG, "double click");
    led_blink(1, 1000);
    midi_next_channel();
}
static void on_triple_click(void *arg, void *data)
{
    ESP_LOGI(TAG, "triple");
    led_blink(2, 1000);
    midi_prev_channel();
}
static void on_quadruple_click(void *arg, void *data)
{
    ESP_LOGI(TAG, "quadruple");
    led_blink(4, 1200);
    midi_toggle_accompaniment();
}
static void on_quintuple_click(void *arg, void *data)
{
    ESP_LOGI(TAG, "quintuple");
    led_blink(3, 1000);
    imu_calibrate();
}
static void on_long_press_start(void *arg, void *data)
{
    ESP_LOGI(TAG, "long press start");
    led_steady(true);
    midi_performance_start();
}
static void on_long_press_up(void *arg, void *data)
{
    ESP_LOGI(TAG, "long press end");
    led_steady(false);
    midi_performance_stop();
}
