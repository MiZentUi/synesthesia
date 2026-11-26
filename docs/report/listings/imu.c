static esp_err_t calibrate(imu_device_t imus[])
{
    ESP_LOGI(TAG, "starting IMU calibration");
    float accel_x_sum = 0.0F;
    float accel_y_sum = 0.0F;
    float accel_z_sum = 0.0F;
    float gyro_x_sum = 0.0F;
    float gyro_y_sum = 0.0F;
    float gyro_z_sum = 0.0F;
    float gyro_x_sq_sum = 0.0F;
    float gyro_y_sq_sum = 0.0F;
    float gyro_z_sq_sum = 0.0F;
    int valid_count = 0;
    vTaskDelay(pdMS_TO_TICKS(300));
    for (int i = 0; i < IMU_CALIBRATION_SAMPLES; i++)
    {
        mpu6050_acceleration_t accel = {0};
        mpu6050_rotation_t gyro = {0};
        if (read_motion(imus, &accel, &gyro) > 0)
        {
            accel_x_sum += accel.x;
            accel_y_sum += accel.y;
            accel_z_sum += accel.z;
            gyro_x_sum += gyro.x;
            gyro_y_sum += gyro.y;
            gyro_z_sum += gyro.z;
            gyro_x_sq_sum += gyro.x * gyro.x;
            gyro_y_sq_sum += gyro.y * gyro.y;
            gyro_z_sq_sum += gyro.z * gyro.z;
            valid_count++;
        }
        else
        {
            ESP_LOGW(TAG, "failed to read IMU sample %d", i);
        }
        vTaskDelay(pdMS_TO_TICKS(IMU_CALIBRATION_DELAY_MS));
    }
    if (valid_count < IMU_CALIBRATION_MIN_VALID_SAMPLES)
    {
        ESP_LOGE(TAG, "calibration failed: only %d valid samples", valid_count);
        return ESP_FAIL;
    }
    const float inv_count = 1.0F / (float)valid_count;
    const float gyro_bias_x = gyro_x_sum * inv_count;
    const float gyro_bias_y = gyro_y_sum * inv_count;
    const float gyro_bias_z = gyro_z_sum * inv_count;
    float var_x = gyro_x_sq_sum * inv_count - gyro_bias_x * gyro_bias_x;
    float var_y = gyro_y_sq_sum * inv_count - gyro_bias_y * gyro_bias_y;
    float var_z = gyro_z_sq_sum * inv_count - gyro_bias_z * gyro_bias_z;
    if (var_x < 0.0F)
    {
        var_x = 0.0F;
    }
    if (var_y < 0.0F)
    {
        var_y = 0.0F;
    }
    if (var_z < 0.0F)
    {
        var_z = 0.0F;
    }
    const float stddev_x = sqrtf(var_x);
    const float stddev_y = sqrtf(var_y);
    const float stddev_z = sqrtf(var_z);
    if (stddev_x > IMU_CAL_MAX_GYRO_STDDEV_DPS ||
        stddev_y > IMU_CAL_MAX_GYRO_STDDEV_DPS ||
        stddev_z > IMU_CAL_MAX_GYRO_STDDEV_DPS)
    {
        ESP_LOGE(TAG, "calibration failed: sensor was moving");
        ESP_LOGW(TAG, "gyro stddev: x=%.3f y=%.3f z=%.3f", stddev_x, stddev_y,
                 stddev_z);
        return ESP_ERR_INVALID_STATE;
    }
    const float avg_accel_x = accel_x_sum * inv_count;
    const float avg_accel_y = accel_y_sum * inv_count;
    const float avg_accel_z = accel_z_sum * inv_count;
    const float pitch_zero = atan2f(avg_accel_y, avg_accel_z) * RAD_TO_DEG;
    const float roll_zero =
        atan2f(-avg_accel_x,
               sqrtf(avg_accel_y * avg_accel_y + avg_accel_z * avg_accel_z)) *
        RAD_TO_DEG;
    calibration.gyro_bias_x_dps = gyro_bias_x;
    calibration.gyro_bias_y_dps = gyro_bias_y;
    calibration.gyro_bias_z_dps = gyro_bias_z;
    calibration.pitch_zero_deg = pitch_zero;
    calibration.roll_zero_deg = roll_zero;
    calibration.accel_norm_zero_g =
        sqrtf(avg_accel_x * avg_accel_x + avg_accel_y * avg_accel_y +
              avg_accel_z * avg_accel_z);
    pitch_filtered_deg = pitch_zero;
    roll_filtered_deg = roll_zero;
    ESP_LOGI(TAG, "gyro bias: x=%.3f y=%.3f z=%.3f deg/s", gyro_bias_x,
             gyro_bias_y, gyro_bias_z);
    ESP_LOGI(TAG, "neutral orientation: pitch=%.2f roll=%.2f", pitch_zero,
             roll_zero);
    ESP_LOGI(TAG, "calibration complete");
    return ESP_OK;
}
static void update_filter(const mpu6050_acceleration_t *accel,
                          const mpu6050_rotation_t *gyro, float dt)
{
    const float pitch_acc = atan2f(accel->y, accel->z) * RAD_TO_DEG;
    const float roll_acc =
        atan2f(-accel->x, sqrtf(accel->y * accel->y + accel->z * accel->z)) *
        RAD_TO_DEG;
    if (dt <= 0.0F)
    {
        pitch_filtered_deg = pitch_acc;
        roll_filtered_deg = roll_acc;
        return;
    }
    const float gyro_x = gyro->x - calibration.gyro_bias_x_dps;
    const float gyro_y = gyro->y - calibration.gyro_bias_y_dps;
    const float alpha =
        COMPLEMENTARY_FILTER_TAU / (COMPLEMENTARY_FILTER_TAU + dt);
    const float pitch_pred =
        normalize_angle_deg(pitch_filtered_deg + gyro_x * dt);
    const float roll_pred =
        normalize_angle_deg(roll_filtered_deg + gyro_y * dt);
    const float pitch_error = normalize_angle_deg(pitch_acc - pitch_pred);
    const float roll_error = normalize_angle_deg(roll_acc - roll_pred);
    pitch_filtered_deg =
        normalize_angle_deg(pitch_pred + (1.0F - alpha) * pitch_error);
    roll_filtered_deg =
        normalize_angle_deg(roll_pred + (1.0F - alpha) * roll_error);
}
