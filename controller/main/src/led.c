#include "led.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "LED";

static QueueHandle_t blink_queue;

typedef enum
{
    BLINK,
    BLINKING,
    STEADY,
} blink_cmd_type_t;

typedef struct
{
    blink_cmd_type_t type;
    uint8_t count;
    uint16_t duration;
    uint8_t frequency;
    bool enabled;
} blink_cmd_t;

static void blink_task(void *pvParameters)
{
    gpio_reset_pin(CONFIG_LED_GPIO);
    gpio_set_direction(CONFIG_LED_GPIO, GPIO_MODE_OUTPUT);
    uint8_t active_level = 0;
    gpio_set_level(CONFIG_LED_GPIO, !active_level);

    blink_cmd_t cmd;
    blink_cmd_t next_cmd;

    uint8_t blinking_freq = 0;
    bool steady_on = false;
    TickType_t last_toggle_tick = xTaskGetTickCount();
    bool led_is_on = false;

    for (;;)
    {
        if (xQueueReceive(blink_queue, &cmd, pdMS_TO_TICKS(50)) == pdTRUE)
        {
            switch (cmd.type)
            {
                case BLINK:
                    if (steady_on)
                    {
                        break;
                    }

                    ESP_LOGI(TAG, "blink %i times with %i duration", cmd.count,
                             cmd.duration);
                    gpio_set_level(CONFIG_LED_GPIO, !active_level);
                    for (int i = 0; i < cmd.count; i++)
                    {
                        gpio_set_level(CONFIG_LED_GPIO, active_level);
                        vTaskDelay(pdMS_TO_TICKS(cmd.duration / cmd.count / 2));
                        gpio_set_level(CONFIG_LED_GPIO, !active_level);
                        vTaskDelay(pdMS_TO_TICKS(cmd.duration / cmd.count / 2));

                        if (xQueuePeek(blink_queue, &next_cmd, 0) == pdTRUE &&
                            next_cmd.type == STEADY)
                        {
                            break;
                        }
                    }
                    break;

                case BLINKING:
                    ESP_LOGI(TAG, "set blinking frequency to %d",
                             cmd.frequency);
                    if (blinking_freq != cmd.frequency)
                    {
                        blinking_freq = cmd.frequency;
                        last_toggle_tick = xTaskGetTickCount();
                    }
                    break;

                case STEADY:
                    ESP_LOGI(TAG, "steady %s", cmd.enabled ? "on" : "off");
                    steady_on = cmd.enabled;
                    break;

                default:
                    break;
            }
        }

        if (steady_on)
        {
            led_is_on = true;
            gpio_set_level(CONFIG_LED_GPIO, active_level);
        }
        else if (blinking_freq > 0)
        {
            TickType_t interval = pdMS_TO_TICKS(1000U / (2U * blinking_freq));
            if (interval == 0)
            {
                interval = 1;
            }

            TickType_t current_tick = xTaskGetTickCount();
            if (current_tick - last_toggle_tick >= interval)
            {
                led_is_on = !led_is_on;
                gpio_set_level(CONFIG_LED_GPIO,
                               led_is_on ? active_level : !active_level);
                last_toggle_tick = current_tick;
            }
        }
        else if (led_is_on)
        {
            led_is_on = !led_is_on;
            gpio_set_level(CONFIG_LED_GPIO, !active_level);
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

esp_err_t led_init()
{
    ESP_LOGI(TAG, "init");
    blink_queue = xQueueCreate(5, sizeof(blink_cmd_t));
    if (xTaskCreate(blink_task, "LED_Blink", 2048, NULL, 5, NULL) != pdPASS)
    {
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t led_blink(uint8_t count, uint16_t duration)
{
    if (count == 0 || duration == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    blink_cmd_t cmd = {
        .type = BLINK,
        .count = count,
        .duration = duration,
    };

    if (xQueueSend(blink_queue, &cmd, pdMS_TO_TICKS(50)) != pdPASS)
    {
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t led_blinking(uint8_t frequency)
{
    blink_cmd_t cmd = {
        .type = BLINKING,
        .frequency = frequency,
    };

    if (xQueueSend(blink_queue, &cmd, pdMS_TO_TICKS(50)) != pdPASS)
    {
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t led_steady(bool enabled)
{
    blink_cmd_t cmd = {
        .type = STEADY,
        .enabled = enabled,
    };

    if (xQueueSend(blink_queue, &cmd, pdMS_TO_TICKS(50)) != pdPASS)
    {
        return ESP_FAIL;
    }

    return ESP_OK;
}
