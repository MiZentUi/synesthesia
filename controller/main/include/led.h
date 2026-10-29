#ifndef LED_H
#define LED_H

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

enum
{
    STOP_BLINKING = 0U,
    SLOW_BLINKING = 1U,
    MEDIUM_BLINKING = 3U,
    FAST_BLINKING = 5U,
};

esp_err_t led_init();

esp_err_t led_blink(uint8_t count, uint16_t duration);
esp_err_t led_blinking(uint8_t frequency);

#endif  // LED_H
