#include "midi.h"

#include "esp_ble_midi.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "MIDI";

enum
{
    MIDI_CHANNEL_COUNT = 16,
    MIDI_VALUE_MAX = 127,
    MIDI_CC_MODULATION = 1,
    MIDI_CC_EXPRESSION = 11,
    MIDI_CC_RESET_ALL_CONTROLLERS = 121,
    MIDI_CC_ALL_NOTES_OFF = 123,
    MIDI_CC_NEUTRAL_MODULATION = 0,
    MIDI_PITCH_BEND_CENTER = 8192,
    MIDI_PITCH_BEND_MAX = 16383,
    MIDI_NOTE_QUEUE_LENGTH = 16,
};

enum
{
    PERFORMANCE_PITCH_OCTAVE_DEG = 25,
    PERFORMANCE_ROLL_RANGE_DEG = 60,
    PERFORMANCE_ROLL_NOTE_STEP_DEG = 25,
    PERFORMANCE_ROLL_NOTE_RANGE = 3,
    PERFORMANCE_NOTE_BASE = 60,
    PERFORMANCE_NOTE_VELOCITY = 100,
    PERFORMANCE_NOTE_COUNT = 12,

    PERFORMANCE_VOLUME_ATTACK = 100,
    PERFORMANCE_RETRIGGER_EXPRESSION = 26,
    PERFORMANCE_RETRIGGER_MS = 30,
    PERFORMANCE_SILENCE_EXPRESSION = 5,

    PERFORMANCE_VIBRATO_DEADBAND_DPS = 70,
    PERFORMANCE_VIBRATO_FULL_DPS = 180,
    PERFORMANCE_VIBRATO_DEPTH = 5632,
    PERFORMANCE_VIBRATO_INTERVAL_MS = 20,

    PERFORMANCE_TILT_RANGE_DEG = 45,
    PERFORMANCE_ACCOMPANIMENT_CC_INTERVAL_MS = 30,
    PERFORMANCE_ACCOMPANIMENT_CC_DEADBAND = 2,

    PERFORMANCE_EXPRESSION_RISE_MS = 40,
    PERFORMANCE_EXPRESSION_FALL_MS = 150,
    PERFORMANCE_RELEASE_FADE_MS = 100,
    PERFORMANCE_CC_INTERVAL_MS = 20,
    PERFORMANCE_NOTE_CHANGE_MS = 50,
    PERFORMANCE_INPUT_TIMEOUT_MS = 250,
};

static const float PERFORMANCE_ACCEL_DEADBAND_G = 0.018F;
static const float PERFORMANCE_ACCEL_FULL_G = 0.23F;
static const float PERFORMANCE_VIBRATO_TAU_S = 0.02F;

typedef enum
{
    MIDI_NOTE_EVENT_ON,
    MIDI_NOTE_EVENT_OFF,
} midi_note_event_type_t;

typedef struct
{
    bool valid;
    uint8_t channel;
    uint8_t controller;
    uint8_t value;
    uint16_t timestamp;
} midi_cc_t;

typedef struct
{
    bool valid;
    uint8_t channel;
    uint16_t value;
    uint16_t timestamp;
} midi_pitch_bend_t;

typedef struct
{
    midi_note_event_type_t type;
    uint8_t channel;
    uint8_t note;
    uint8_t velocity;
    uint16_t timestamp;
    midi_cc_t cc;
    midi_pitch_bend_t bend;
} midi_note_event_t;

static SemaphoreHandle_t midi_mutex;
static SemaphoreHandle_t midi_output_mutex;
static QueueHandle_t midi_note_queue;
static TaskHandle_t midi_sender_task_handle;

static midi_cc_t pending_cc;
static midi_pitch_bend_t pending_pitch_bend;
static bool reset_pending;

static uint8_t current_channel;

static bool accompaniment_mode;
static bool performance_active;
static bool note_active;
static bool performance_start_pending;

static uint8_t current_note;
static uint8_t performance_base_note;
static float performance_roll_origin_deg;

static uint8_t pending_note;
static bool pending_note_valid;
static uint32_t pending_note_since_ms;
static uint32_t retrigger_since_ms;

static uint8_t expression = MIDI_VALUE_MAX;
static uint8_t sent_expression = MIDI_VALUE_MAX;
static uint32_t last_cc_ms;

static float previous_roll_deg;
static float roll_rate_dps;
static uint16_t pitch_bend = MIDI_PITCH_BEND_CENTER;
static uint16_t sent_pitch_bend = MIDI_PITCH_BEND_CENTER;
static uint32_t last_pitch_bend_ms;

static uint8_t sent_modulation = MIDI_CC_NEUTRAL_MODULATION;
static uint32_t last_accompaniment_cc_ms;

static float latest_pitch_deg;
static float latest_roll_deg;
static uint32_t last_update_ms;

static uint32_t time_ms()
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static float clamp_unit(float value)
{
    if (value < 0.0F)
    {
        return 0.0F;
    }
    if (value > 1.0F)
    {
        return 1.0F;
    }

    return value;
}

static bool input_is_fresh()
{
    return last_update_ms != 0 &&
           (time_ms() - last_update_ms) <= PERFORMANCE_INPUT_TIMEOUT_MS;
}

static bool lock_midi()
{
    return midi_mutex != NULL &&
           xSemaphoreTake(midi_mutex, portMAX_DELAY) == pdTRUE;
}

static void unlock_midi()
{
    xSemaphoreGive(midi_mutex);
}

static bool lock_output()
{
    return midi_output_mutex != NULL &&
           xSemaphoreTake(midi_output_mutex, portMAX_DELAY) == pdTRUE;
}

static void unlock_output()
{
    xSemaphoreGive(midi_output_mutex);
}

static void wake_sender()
{
    if (midi_sender_task_handle != NULL)
    {
        xTaskNotifyGive(midi_sender_task_handle);
    }
}

// queue a note together with the pending cc and pitch bend of its channel
static esp_err_t queue_note_event(midi_note_event_type_t type, uint8_t channel,
                                  uint8_t note, uint8_t velocity)
{
    midi_note_event_t event = {
        .type = type,
        .channel = channel,
        .note = note,
        .velocity = velocity,
        .timestamp = esp_ble_midi_get_timestamp_ms(),
    };

    if (midi_note_queue == NULL || !lock_output())
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (pending_cc.valid && pending_cc.channel == channel)
    {
        event.cc = pending_cc;
        pending_cc.valid = false;
    }

    if (pending_pitch_bend.valid && pending_pitch_bend.channel == channel)
    {
        event.bend = pending_pitch_bend;
        pending_pitch_bend.valid = false;
    }

    unlock_output();

    if (xQueueSend(midi_note_queue, &event, 0) != pdTRUE)
    {
        return ESP_ERR_NO_MEM;
    }

    wake_sender();
    return ESP_OK;
}

static esp_err_t queue_cc(uint8_t channel, uint8_t controller, uint8_t value)
{
    if (!lock_output())
    {
        return ESP_ERR_INVALID_STATE;
    }

    pending_cc.valid = true;
    pending_cc.channel = channel;
    pending_cc.controller = controller;
    pending_cc.value = value;
    pending_cc.timestamp = esp_ble_midi_get_timestamp_ms();

    unlock_output();
    wake_sender();

    return ESP_OK;
}

static esp_err_t queue_pitch_bend(uint8_t channel, uint16_t value)
{
    if (!lock_output())
    {
        return ESP_ERR_INVALID_STATE;
    }

    pending_pitch_bend.valid = true;
    pending_pitch_bend.channel = channel;
    pending_pitch_bend.value = value;
    pending_pitch_bend.timestamp = esp_ble_midi_get_timestamp_ms();

    unlock_output();
    wake_sender();

    return ESP_OK;
}

// send the latest queued control change, if any
static bool send_pending_cc()
{
    midi_cc_t cc;

    if (!lock_output())
    {
        return false;
    }

    cc = pending_cc;
    pending_cc.valid = false;

    unlock_output();

    if (!cc.valid)
    {
        return false;
    }

    esp_ble_midi_send_cc(cc.channel, cc.controller, cc.value, cc.timestamp);
    return true;
}

// send the latest queued pitch bend, if any
static bool send_pending_pitch_bend()
{
    midi_pitch_bend_t bend;

    if (!lock_output())
    {
        return false;
    }

    bend = pending_pitch_bend;
    pending_pitch_bend.valid = false;

    unlock_output();

    if (!bend.valid)
    {
        return false;
    }

    esp_ble_midi_send_pitch_bend(bend.channel, bend.value, bend.timestamp);
    return true;
}

// send a queued note after its captured cc and pitch bend
static void send_note_event(const midi_note_event_t *event)
{
    if (event->bend.valid)
    {
        esp_ble_midi_send_pitch_bend(event->bend.channel, event->bend.value,
                                     event->timestamp);
    }

    if (event->cc.valid)
    {
        esp_ble_midi_send_cc(event->cc.channel, event->cc.controller,
                             event->cc.value, event->timestamp);
    }

    if (event->type == MIDI_NOTE_EVENT_ON)
    {
        esp_ble_midi_send_note_on(event->channel, event->note, event->velocity,
                                  event->timestamp);
    }
    else
    {
        esp_ble_midi_send_note_off(event->channel, event->note, event->velocity,
                                   event->timestamp);
    }
}

// silence every channel after a new midi subscription
static bool send_reset()
{
    if (!midi_is_ready() || !lock_output())
    {
        return false;
    }

    const bool pending = reset_pending;
    reset_pending = false;

    unlock_output();

    if (!pending)
    {
        return false;
    }

    const uint16_t timestamp = esp_ble_midi_get_timestamp_ms();

    for (uint8_t channel = 0; channel < MIDI_CHANNEL_COUNT; channel++)
    {
        esp_ble_midi_send_cc(channel, MIDI_CC_RESET_ALL_CONTROLLERS, 0,
                             timestamp);
        esp_ble_midi_send_cc(channel, MIDI_CC_ALL_NOTES_OFF, 0, timestamp);
        esp_ble_midi_send_pitch_bend(channel, MIDI_PITCH_BEND_CENTER,
                                     timestamp);
    }

    return true;
}

// send queued midi messages without blocking the control tasks
static void midi_sender_task(void *pvParameters)
{
    midi_note_event_t event;

    for (;;)
    {
        if (send_reset())
        {
            continue;
        }

        if (xQueueReceive(midi_note_queue, &event, 0) == pdTRUE)
        {
            send_note_event(&event);
            continue;
        }

        if (send_pending_cc())
        {
            continue;
        }

        if (send_pending_pitch_bend())
        {
            continue;
        }

        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

static void flush_messages_locked()
{
    if (midi_note_queue != NULL)
    {
        xQueueReset(midi_note_queue);
    }

    if (lock_output())
    {
        pending_cc.valid = false;
        pending_pitch_bend.valid = false;
        unlock_output();
    }
}

static uint8_t clamp_note(int note)
{
    if (note < 0)
    {
        return 0;
    }
    if (note > MIDI_VALUE_MAX)
    {
        return MIDI_VALUE_MAX;
    }

    return (uint8_t)note;
}

// choose the base note from the hand orientation
static uint8_t note_from_angles(float pitch_deg, float roll_deg)
{
    int octave = 0;

    if (pitch_deg < -PERFORMANCE_PITCH_OCTAVE_DEG)
    {
        octave = -1;
    }
    else if (pitch_deg > PERFORMANCE_PITCH_OCTAVE_DEG)
    {
        octave = 1;
    }

    const float roll_ratio =
        clamp_unit((roll_deg + PERFORMANCE_ROLL_RANGE_DEG) /
                (2.0F * PERFORMANCE_ROLL_RANGE_DEG));

    int semitone = (int)(roll_ratio * PERFORMANCE_NOTE_COUNT);

    if (semitone >= PERFORMANCE_NOTE_COUNT)
    {
        semitone = PERFORMANCE_NOTE_COUNT - 1;
    }

    return clamp_note(PERFORMANCE_NOTE_BASE + PERFORMANCE_NOTE_COUNT * octave +
                      semitone);
}

static uint8_t held_note_from_roll(float roll_deg)
{
    int offset = (int)((roll_deg - performance_roll_origin_deg) /
                       PERFORMANCE_ROLL_NOTE_STEP_DEG);

    if (offset < -PERFORMANCE_ROLL_NOTE_RANGE)
    {
        offset = -PERFORMANCE_ROLL_NOTE_RANGE;
    }
    if (offset > PERFORMANCE_ROLL_NOTE_RANGE)
    {
        offset = PERFORMANCE_ROLL_NOTE_RANGE;
    }

    return clamp_note((int)performance_base_note + offset);
}

static uint8_t expression_from_accel(float accel_g)
{
    if (accel_g <= PERFORMANCE_ACCEL_DEADBAND_G)
    {
        return 0;
    }

    const float ratio = (accel_g - PERFORMANCE_ACCEL_DEADBAND_G) /
                        (PERFORMANCE_ACCEL_FULL_G -
                         PERFORMANCE_ACCEL_DEADBAND_G);

    return (uint8_t)(clamp_unit(ratio) * MIDI_VALUE_MAX);
}

static uint8_t modulation_from_tilt(float pitch_deg)
{
    const float tilt = pitch_deg < 0.0F ? -pitch_deg : pitch_deg;
    const float ratio = clamp_unit(tilt / PERFORMANCE_TILT_RANGE_DEG);

    return (uint8_t)(ratio * MIDI_VALUE_MAX + 0.5F);
}

static void send_expression_locked(uint8_t value)
{
    if (!midi_is_ready())
    {
        return;
    }

    last_cc_ms = time_ms();

    if (midi_cc(current_channel, MIDI_CC_EXPRESSION, value) == ESP_OK)
    {
        sent_expression = value;
    }
}

static void send_pitch_bend_locked(uint16_t value)
{
    if (!midi_is_ready())
    {
        return;
    }

    last_pitch_bend_ms = time_ms();

    if (midi_pitch_bend(current_channel, value) == ESP_OK)
    {
        sent_pitch_bend = value;
    }
}

// bend the pitch from the roll speed and ignore slow movements
static void update_vibrato_locked(float roll_deg, float dt, uint32_t now_ms)
{
    const float rate = (roll_deg - previous_roll_deg) / dt;
    const float alpha = dt / (PERFORMANCE_VIBRATO_TAU_S + dt);

    previous_roll_deg = roll_deg;
    roll_rate_dps += alpha * (rate - roll_rate_dps);

    const float bend_speed =
        roll_rate_dps < 0.0F ? -roll_rate_dps : roll_rate_dps;

    float bend_ratio = 0.0F;

    if (bend_speed > PERFORMANCE_VIBRATO_DEADBAND_DPS)
    {
        bend_ratio = clamp_unit(
            (bend_speed - PERFORMANCE_VIBRATO_DEADBAND_DPS) /
            (PERFORMANCE_VIBRATO_FULL_DPS - PERFORMANCE_VIBRATO_DEADBAND_DPS));

        if (roll_rate_dps < 0.0F)
        {
            bend_ratio = -bend_ratio;
        }
    }

    int bend = MIDI_PITCH_BEND_CENTER +
               (int)(bend_ratio * (float)PERFORMANCE_VIBRATO_DEPTH);

    if (bend < 0)
    {
        bend = 0;
    }
    if (bend > MIDI_PITCH_BEND_MAX)
    {
        bend = MIDI_PITCH_BEND_MAX;
    }

    pitch_bend = (uint16_t)bend;

    if (pitch_bend != sent_pitch_bend &&
        now_ms - last_pitch_bend_ms >= PERFORMANCE_VIBRATO_INTERVAL_MS)
    {
        send_pitch_bend_locked(pitch_bend);
    }
}

// drive modulation from the hand tilt in accompaniment mode
static void update_tilt_modulation_locked(float pitch_deg, uint32_t now_ms)
{
    if (!midi_is_ready() ||
        now_ms - last_accompaniment_cc_ms < PERFORMANCE_ACCOMPANIMENT_CC_INTERVAL_MS)
    {
        return;
    }

    const uint8_t modulation = modulation_from_tilt(pitch_deg);
    const int delta = (int)modulation - (int)sent_modulation;

    if (delta <= PERFORMANCE_ACCOMPANIMENT_CC_DEADBAND &&
        delta >= -PERFORMANCE_ACCOMPANIMENT_CC_DEADBAND)
    {
        return;
    }

    if (midi_cc(current_channel, MIDI_CC_MODULATION, modulation) != ESP_OK)
    {
        return;
    }

    last_accompaniment_cc_ms = now_ms;
    sent_modulation = modulation;
}

static void release_tilt_locked()
{
    last_accompaniment_cc_ms = 0;
    sent_modulation = MIDI_CC_NEUTRAL_MODULATION;

    if (midi_is_ready())
    {
        midi_cc(current_channel, MIDI_CC_MODULATION,
                MIDI_CC_NEUTRAL_MODULATION);
    }
}

// center the bend, apply expression and start the note
static bool start_note_locked(uint8_t note)
{
    if (!midi_is_ready())
    {
        ESP_LOGW(TAG, "note dropped: MIDI notifications are off");
        return false;
    }

    pitch_bend = MIDI_PITCH_BEND_CENTER;
    previous_roll_deg = latest_roll_deg;
    roll_rate_dps = 0.0F;
    send_pitch_bend_locked(pitch_bend);

    if (midi_cc(current_channel, MIDI_CC_EXPRESSION, expression) == ESP_OK)
    {
        sent_expression = expression;
        last_cc_ms = time_ms();
    }

    const esp_err_t ret =
        midi_note_on(current_channel, note, PERFORMANCE_NOTE_VELOCITY);

    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "note on failed: %s", esp_err_to_name(ret));
        return false;
    }

    current_note = note;
    note_active = true;
    pending_note_valid = false;
    retrigger_since_ms = 0;

    ESP_LOGI(TAG, "note on: channel=%u note=%u expression=%u", current_channel,
             current_note, expression);

    return true;
}

// silence expression, release the note and reset the channel
static bool stop_note_locked()
{
    const bool was_active = note_active;

    if (was_active && midi_is_ready())
    {
        midi_cc(current_channel, MIDI_CC_EXPRESSION, 0);
        send_pitch_bend_locked(MIDI_PITCH_BEND_CENTER);

        if (midi_note_off(current_channel, current_note, 0) != ESP_OK)
        {
            return false;
        }

        ESP_LOGI(TAG, "note off: channel=%u note=%u", current_channel,
                 current_note);
    }

    note_active = false;
    pending_note_valid = false;
    retrigger_since_ms = 0;
    expression = 0;
    sent_expression = was_active ? MIDI_VALUE_MAX : 0;
    pitch_bend = MIDI_PITCH_BEND_CENTER;
    sent_pitch_bend = MIDI_PITCH_BEND_CENTER;
    previous_roll_deg = latest_roll_deg;
    roll_rate_dps = 0.0F;

    if (was_active && midi_is_ready())
    {
        midi_cc(current_channel, MIDI_CC_EXPRESSION, MIDI_VALUE_MAX);
        midi_pitch_bend(current_channel, MIDI_PITCH_BEND_CENTER);
    }

    return true;
}

static void reset_channel_locked()
{
    expression = MIDI_VALUE_MAX;
    sent_expression = MIDI_VALUE_MAX;
    pitch_bend = MIDI_PITCH_BEND_CENTER;
    sent_pitch_bend = MIDI_PITCH_BEND_CENTER;
    sent_modulation = MIDI_CC_NEUTRAL_MODULATION;
    previous_roll_deg = latest_roll_deg;
    roll_rate_dps = 0.0F;

    if (midi_is_ready())
    {
        midi_cc(current_channel, MIDI_CC_EXPRESSION, MIDI_VALUE_MAX);
        midi_pitch_bend(current_channel, MIDI_PITCH_BEND_CENTER);
    }
}

static void abort_locked()
{
    stop_note_locked();

    performance_active = false;
    performance_start_pending = false;
    pending_note_valid = false;

    if (!midi_is_ready())
    {
        flush_messages_locked();
    }
    else if (accompaniment_mode)
    {
        release_tilt_locked();
    }
}

// create the midi locks, message queue and sender task
esp_err_t midi_init()
{
    midi_mutex = xSemaphoreCreateMutex();
    midi_output_mutex = xSemaphoreCreateMutex();
    midi_note_queue =
        xQueueCreate(MIDI_NOTE_QUEUE_LENGTH, sizeof(midi_note_event_t));

    if (midi_mutex == NULL || midi_output_mutex == NULL ||
        midi_note_queue == NULL)
    {
        return ESP_FAIL;
    }

    if (xTaskCreate(midi_sender_task, "MIDI_Send", 4096, NULL, 4,
                    &midi_sender_task_handle) != pdPASS)
    {
        return ESP_FAIL;
    }

    return ESP_OK;
}

// abort the performance and schedule a full channel reset
esp_err_t midi_reset_output()
{
    if (!lock_midi())
    {
        return ESP_ERR_INVALID_STATE;
    }

    abort_locked();
    flush_messages_locked();
    note_active = false;

    if (lock_output())
    {
        reset_pending = true;
        unlock_output();
    }

    wake_sender();
    unlock_midi();

    return ESP_OK;
}

bool midi_is_ready()
{
    return esp_ble_midi_is_notify_enabled();
}

// handle a press by starting a note or the accompaniment gesture
esp_err_t midi_performance_start()
{
    if (!lock_midi())
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (performance_active)
    {
        ESP_LOGW(TAG, "press ignored: performance still active");
        unlock_midi();
        return ESP_OK;
    }

    if (note_active && !stop_note_locked())
    {
        unlock_midi();
        return ESP_ERR_NO_MEM;
    }

    performance_active = true;
    performance_start_pending = false;
    pending_note_valid = false;

    if (accompaniment_mode)
    {
        last_accompaniment_cc_ms = 0;

        unlock_midi();
        return ESP_OK;
    }

    if (!input_is_fresh())
    {
        performance_start_pending = true;
        expression = PERFORMANCE_VOLUME_ATTACK;
        sent_expression = 0;

        ESP_LOGW(TAG, "sensor data is stale, waiting for the first sample");

        unlock_midi();
        return ESP_OK;
    }

    performance_base_note = note_from_angles(latest_pitch_deg, latest_roll_deg);
    performance_roll_origin_deg = latest_roll_deg;
    expression = PERFORMANCE_VOLUME_ATTACK;
    sent_expression = 0;

    start_note_locked(performance_base_note);

    unlock_midi();
    return ESP_OK;
}

// handle a release and start the note fade or tilt release
esp_err_t midi_performance_stop()
{
    if (!lock_midi())
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (performance_active || note_active)
    {
        performance_active = false;
        performance_start_pending = false;

        if (accompaniment_mode)
        {
            release_tilt_locked();
        }
        else if (note_active && !input_is_fresh())
        {
            stop_note_locked();
        }
    }

    unlock_midi();
    return ESP_OK;
}

esp_err_t midi_performance_abort()
{
    if (!lock_midi())
    {
        return ESP_ERR_INVALID_STATE;
    }

    abort_locked();

    unlock_midi();
    return ESP_OK;
}

// abort the performance and move to the next or previous channel
static esp_err_t shift_channel(int offset)
{
    if (!lock_midi())
    {
        return ESP_ERR_INVALID_STATE;
    }

    abort_locked();

    current_channel = (uint8_t)((current_channel + MIDI_CHANNEL_COUNT + offset) %
                                MIDI_CHANNEL_COUNT);

    if (midi_is_ready())
    {
        midi_cc(current_channel, MIDI_CC_EXPRESSION, MIDI_VALUE_MAX);
    }

    ESP_LOGI(TAG, "channel switched to %u", current_channel);

    unlock_midi();
    return ESP_OK;
}

esp_err_t midi_next_channel()
{
    return shift_channel(1);
}

esp_err_t midi_prev_channel()
{
    return shift_channel(-1);
}

esp_err_t midi_toggle_accompaniment()
{
    if (!lock_midi())
    {
        return ESP_ERR_INVALID_STATE;
    }

    abort_locked();

    accompaniment_mode = !accompaniment_mode;
    reset_channel_locked();

    ESP_LOGI(TAG, "accompaniment mode %s", accompaniment_mode ? "on" : "off");

    unlock_midi();
    return ESP_OK;
}

// feed a new sensor sample into the performance state machine
void midi_performance_update(float pitch_deg, float roll_deg, float accel_g,
                             float dt_s)
{
    if (!lock_midi())
    {
        return;
    }

    latest_pitch_deg = pitch_deg;
    latest_roll_deg = roll_deg;
    last_update_ms = time_ms();

    if (!performance_active && !note_active && !accompaniment_mode)
    {
        unlock_midi();
        return;
    }

    uint32_t dt_ms = (uint32_t)(dt_s * 1000.0F);

    if (dt_ms == 0)
    {
        dt_ms = 1;
    }

    const float dt = (float)dt_ms / 1000.0F;
    const uint32_t now_ms = last_update_ms;

    if (accompaniment_mode)
    {
        update_vibrato_locked(roll_deg, dt, now_ms);

        if (performance_active)
        {
            update_tilt_modulation_locked(pitch_deg, now_ms);
        }

        unlock_midi();
        return;
    }

    if (performance_active && performance_start_pending)
    {
        performance_start_pending = false;
        performance_base_note = note_from_angles(pitch_deg, roll_deg);
        performance_roll_origin_deg = roll_deg;
        expression = PERFORMANCE_VOLUME_ATTACK;
        sent_expression = 0;

        if (!start_note_locked(performance_base_note))
        {
            performance_start_pending = true;
        }

        unlock_midi();
        return;
    }

    if (performance_active && !note_active)
    {
        const uint8_t target = expression_from_accel(accel_g);

        if (target < PERFORMANCE_RETRIGGER_EXPRESSION)
        {
            retrigger_since_ms = 0;
            unlock_midi();
            return;
        }

        if (retrigger_since_ms == 0)
        {
            retrigger_since_ms = now_ms;
        }

        if (now_ms - retrigger_since_ms >= PERFORMANCE_RETRIGGER_MS &&
            midi_is_ready())
        {
            expression = PERFORMANCE_VOLUME_ATTACK;
            start_note_locked(held_note_from_roll(roll_deg));
        }

        unlock_midi();
        return;
    }

    if (!note_active)
    {
        unlock_midi();
        return;
    }

    uint8_t target = performance_active ? expression_from_accel(accel_g) : 0;

    if (performance_active && target < PERFORMANCE_SILENCE_EXPRESSION)
    {
        target = 0;
    }

    uint32_t fade_ms = PERFORMANCE_EXPRESSION_FALL_MS;

    if (!performance_active)
    {
        fade_ms = PERFORMANCE_RELEASE_FADE_MS;
    }
    else if (target > expression)
    {
        fade_ms = PERFORMANCE_EXPRESSION_RISE_MS;
    }

    int step = (int)(MIDI_VALUE_MAX * (float)dt_ms / (float)fade_ms);

    if (step < 1)
    {
        step = 1;
    }

    if (expression < target)
    {
        const int value = expression + step;
        expression = (uint8_t)(value < target ? value : target);
    }
    else if (expression > target)
    {
        const int value = expression - step;
        expression = (uint8_t)(value > target ? value : target);
    }

    if (expression != sent_expression &&
        (expression == target ||
         now_ms - last_cc_ms >= PERFORMANCE_CC_INTERVAL_MS))
    {
        send_expression_locked(expression);
    }

    if (expression == 0)
    {
        stop_note_locked();
        unlock_midi();
        return;
    }

    if (performance_active)
    {
        update_vibrato_locked(roll_deg, dt, now_ms);
    }

    if (!performance_active || target == 0)
    {
        unlock_midi();
        return;
    }

    const uint8_t desired_note = held_note_from_roll(roll_deg);
    const float abs_rate =
        roll_rate_dps < 0.0F ? -roll_rate_dps : roll_rate_dps;

    if (abs_rate > PERFORMANCE_VIBRATO_DEADBAND_DPS)
    {
        pending_note_valid = false;
    }
    else if (desired_note == current_note)
    {
        pending_note_valid = false;
    }
    else if (!pending_note_valid || pending_note != desired_note)
    {
        pending_note = desired_note;
        pending_note_valid = true;
        pending_note_since_ms = now_ms;
    }
    else if (now_ms - pending_note_since_ms >= PERFORMANCE_NOTE_CHANGE_MS)
    {
        if (midi_is_ready() &&
            midi_note_off(current_channel, current_note, 0) == ESP_OK)
        {
            if (midi_note_on(current_channel, desired_note,
                             PERFORMANCE_NOTE_VELOCITY) == ESP_OK)
            {
                ESP_LOGI(TAG, "note changed: channel=%u note=%u->%u",
                         current_channel, current_note, desired_note);

                current_note = desired_note;
                pending_note_valid = false;
            }
            else
            {
                note_active = false;
                pending_note_valid = false;
            }
        }
    }

    unlock_midi();
}

esp_err_t midi_note_on(uint8_t channel, uint8_t note, uint8_t velocity)
{
    if (channel >= MIDI_CHANNEL_COUNT || note > MIDI_VALUE_MAX ||
        velocity > MIDI_VALUE_MAX)
    {
        return ESP_ERR_INVALID_ARG;
    }

    return queue_note_event(MIDI_NOTE_EVENT_ON, channel, note, velocity);
}

esp_err_t midi_note_off(uint8_t channel, uint8_t note, uint8_t velocity)
{
    if (channel >= MIDI_CHANNEL_COUNT || note > MIDI_VALUE_MAX ||
        velocity > MIDI_VALUE_MAX)
    {
        return ESP_ERR_INVALID_ARG;
    }

    return queue_note_event(MIDI_NOTE_EVENT_OFF, channel, note, velocity);
}

esp_err_t midi_cc(uint8_t channel, uint8_t controller, uint8_t value)
{
    if (channel >= MIDI_CHANNEL_COUNT || controller > MIDI_VALUE_MAX ||
        value > MIDI_VALUE_MAX)
    {
        return ESP_ERR_INVALID_ARG;
    }

    return queue_cc(channel, controller, value);
}

esp_err_t midi_pitch_bend(uint8_t channel, uint16_t value)
{
    if (channel >= MIDI_CHANNEL_COUNT || value > MIDI_PITCH_BEND_MAX)
    {
        return ESP_ERR_INVALID_ARG;
    }

    return queue_pitch_bend(channel, value);
}
