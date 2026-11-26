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
