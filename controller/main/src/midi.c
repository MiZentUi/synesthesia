#include "midi.h"

#include "esp_ble_midi.h"

esp_err_t midi_init(void)
{
    return ESP_OK;
}

esp_err_t midi_note_on(uint8_t channel, uint8_t note, uint8_t velocity)
{
    if (channel > 15 || note > 127 || velocity > 127)
    {
        return ESP_ERR_INVALID_ARG;
    }

    return esp_ble_midi_send_note_on(channel, note, velocity, 0);
}

esp_err_t midi_note_off(uint8_t channel, uint8_t note, uint8_t velocity)
{
    if (channel > 15 || note > 127 || velocity > 127)
    {
        return ESP_ERR_INVALID_ARG;
    }

    return esp_ble_midi_send_note_off(channel, note, velocity, 0);
}

esp_err_t midi_cc(uint8_t channel, uint8_t controller, uint8_t value)
{
    if (channel > 15 || controller > 127 || value > 127)
    {
        return ESP_ERR_INVALID_ARG;
    }

    return esp_ble_midi_send_cc(channel, controller, value, 0);
}
