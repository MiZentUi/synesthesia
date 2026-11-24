#ifndef MIDI_H
#define MIDI_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t midi_init();

bool midi_is_ready();

esp_err_t midi_reset_output();

esp_err_t midi_performance_start();
esp_err_t midi_performance_stop();
esp_err_t midi_performance_abort();
esp_err_t midi_next_channel();
esp_err_t midi_prev_channel();
esp_err_t midi_toggle_accompaniment();
void midi_performance_update(float pitch_deg, float roll_deg, float accel_g,
                             float dt_s);

esp_err_t midi_note_on(uint8_t channel, uint8_t note, uint8_t velocity);
esp_err_t midi_note_off(uint8_t channel, uint8_t note, uint8_t velocity);
esp_err_t midi_cc(uint8_t channel, uint8_t controller, uint8_t value);
esp_err_t midi_pitch_bend(uint8_t channel, uint16_t value);

#endif  // MIDI_H
