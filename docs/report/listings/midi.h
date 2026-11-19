#ifndef MIDI_H
#define MIDI_H

#include "esp_err.h"

#include <stdint.h>

esp_err_t midi_init(void);

esp_err_t midi_note_on(uint8_t channel, uint8_t note, uint8_t velocity);
esp_err_t midi_note_off(uint8_t channel, uint8_t note, uint8_t velocity);
esp_err_t midi_cc(uint8_t channel, uint8_t controller, uint8_t value);

#endif  // MIDI_H
