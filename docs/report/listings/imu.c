#include "imu.h"

#include <math.h>

#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led.h"
#include "mpu6050.h"
#include "sdkconfig.h"

static const char *TAG = "IMU";

enum
{
    IMU_CALIBRATION_NOTIFY_VALUE = 0x01,

    IMU_CALIBRATION_SAMPLES = 300,
    IMU_CALIBRATION_DELAY_MS = 10,
    IMU_CALIBRATION_MIN_VALID_SAMPLES = 200,
};

#define IMU_CAL_MAX_GYRO_STDDEV_DPS 1.5f

#define RAD_TO_DEG 57.2957795131f
#define COMPLEMENTARY_FILTER_TAU 0.5f

static TaskHandle_t imu_task_handle;

typedef struct
{
    float gyro_bias_x_dps;
    float gyro_bias_y_dps;
    float gyro_bias_z_dps;

    float roll_zero_deg;
    float pitch_zero_deg;
} imu_calibration_t;

static imu_calibration_t calibration = {0};

static float roll_filtered_deg;
static float pitch_filtered_deg;

static esp_err_t calibrate(mpu6050_dev_t *p_dev)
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

    // wait until steady
    vTaskDelay(pdMS_TO_TICKS(300));

    for (int i = 0; i < IMU_CALIBRATION_SAMPLES; i++)
    {
        mpu6050_acceleration_t accel = {0};
        mpu6050_rotation_t gyro = {0};

        esp_err_t ret = mpu6050_get_motion(p_dev, &accel, &gyro);

        if (ret == ESP_OK)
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

    // average gyroscope bias
    const float gyro_bias_x = gyro_x_sum * inv_count;
    const float gyro_bias_y = gyro_y_sum * inv_count;
    const float gyro_bias_z = gyro_z_sum * inv_count;

    // gyroscope variance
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

    // average acceleration
    const float avg_accel_x = accel_x_sum * inv_count;
    const float avg_accel_y = accel_y_sum * inv_count;
    const float avg_accel_z = accel_z_sum * inv_count;

    // neutral orientation from gravity
    const float roll_zero = atan2f(avg_accel_y, avg_accel_z) * RAD_TO_DEG;

    const float pitch_zero =
        atan2f(-avg_accel_x,
               sqrtf(avg_accel_y * avg_accel_y + avg_accel_z * avg_accel_z)) *
        RAD_TO_DEG;

    calibration.gyro_bias_x_dps = gyro_bias_x;
    calibration.gyro_bias_y_dps = gyro_bias_y;
    calibration.gyro_bias_z_dps = gyro_bias_z;

    calibration.roll_zero_deg = roll_zero;
    calibration.pitch_zero_deg = pitch_zero;

    // initialize the complementary filter at the neutral position
    roll_filtered_deg = roll_zero;
    pitch_filtered_deg = pitch_zero;

    ESP_LOGI(TAG, "gyro bias: x=%.3f y=%.3f z=%.3f deg/s", gyro_bias_x,
             gyro_bias_y, gyro_bias_z);

    ESP_LOGI(TAG, "neutral orientation: roll=%.2f pitch=%.2f", roll_zero,
             pitch_zero);

    ESP_LOGI(TAG, "calibration complete");

    return ESP_OK;
}

static void ensure_connection(mpu6050_dev_t *p_dev)
{
    for (;;)
    {
        if (i2c_dev_probe(&p_dev->i2c_dev, I2C_DEV_WRITE) == ESP_OK &&
            mpu6050_init(p_dev) == ESP_OK)
        {
            led_blinking(STOP_BLINKING);
            return;
        }

        led_blinking(FAST_BLINKING);
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

static float normalize_angle_deg(float angle)
{
    while (angle > 180.0F)
    {
        angle -= 360.0F;
    }

    while (angle < -180.0F)
    {
        angle += 360.0F;
    }

    return angle;
}

static void update_filter(const mpu6050_acceleration_t *accel,
                          const mpu6050_rotation_t *gyro, float dt)
{
    if (dt <= 0.0F)
    {
        return;
    }

    const float roll_acc = atan2f(accel->y, accel->z) * RAD_TO_DEG;

    const float pitch_acc =
        atan2f(-accel->x, sqrtf(accel->y * accel->y + accel->z * accel->z)) *
        RAD_TO_DEG;

    const float gyro_x = gyro->x - calibration.gyro_bias_x_dps;

    const float gyro_y = gyro->y - calibration.gyro_bias_y_dps;

    // adapt the filter coefficient
    const float alpha =
        COMPLEMENTARY_FILTER_TAU / (COMPLEMENTARY_FILTER_TAU + dt);

    // predict orientation using the gyroscope
    const float roll_pred =
        normalize_angle_deg(roll_filtered_deg + gyro_x * dt);

    const float pitch_pred =
        normalize_angle_deg(pitch_filtered_deg + gyro_y * dt);

    // сorrect using the accelerometer
    const float roll_error = normalize_angle_deg(roll_acc - roll_pred);

    const float pitch_error = normalize_angle_deg(pitch_acc - pitch_pred);

    roll_filtered_deg =
        normalize_angle_deg(roll_pred + (1.0F - alpha) * roll_error);

    pitch_filtered_deg =
        normalize_angle_deg(pitch_pred + (1.0F - alpha) * pitch_error);
}

void imu_task(void *pvParameters)
{
    static int64_t prev_measurement_time_us = 0;

    mpu6050_dev_t dev_low = {0};
    mpu6050_dev_t dev_high = {0};

    ESP_ERROR_CHECK(mpu6050_init_desc(&dev_low, MPU6050_I2C_ADDRESS_LOW,
                                      I2C_NUM_0, CONFIG_MPU6050_SDA_GPIO,
                                      CONFIG_MPU6050_SCL_GPIO));
    ESP_ERROR_CHECK(mpu6050_init_desc(&dev_high, MPU6050_I2C_ADDRESS_HIGH,
                                      I2C_NUM_0, CONFIG_MPU6050_SDA_GPIO,
                                      CONFIG_MPU6050_SCL_GPIO));

    ensure_connection(&dev_low);

    uint32_t notify_value = 0;

    for (;;)
    {
        mpu6050_acceleration_t accel_low = {0};
        mpu6050_rotation_t rotation_low = {0};
        // mpu6050_acceleration_t accel_high = {0};
        // mpu6050_rotation_t rotation_high = {0};

        if (xTaskNotifyWait(0, ULONG_MAX, &notify_value, 0) == pdPASS)
        {
            if (notify_value & (unsigned)IMU_CALIBRATION_NOTIFY_VALUE)
            {
                esp_err_t ret = calibrate(&dev_low);

                if (ret != ESP_OK)
                {
                    ESP_LOGE(TAG, "IMU calibration failed: %s",
                             esp_err_to_name(ret));
                    led_blink(2, 4000);
                }
                else
                {
                    led_blink(3, 1000);
                }

                prev_measurement_time_us = 0;
            }
        }

        esp_err_t ret = mpu6050_get_motion(&dev_low, &accel_low, &rotation_low);
        if (ret != ESP_OK)
        {
            vTaskDelay(pdMS_TO_TICKS(250));
            ensure_connection(&dev_low);
            continue;
        }

        const int64_t current_time_us = esp_timer_get_time();

        float dt = 0.0F;

        if (prev_measurement_time_us != 0)
        {
            dt = (float)(current_time_us - prev_measurement_time_us) /
                 1000000.0F;
        }

        prev_measurement_time_us = current_time_us;

        update_filter(&accel_low, &rotation_low, dt);

        const float relative_roll =
            normalize_angle_deg(roll_filtered_deg - calibration.roll_zero_deg);

        const float relative_pitch = normalize_angle_deg(
            pitch_filtered_deg - calibration.pitch_zero_deg);

        ESP_LOGI(TAG, "relative angles: roll=%.2f pitch=%.2f", relative_roll,
                 relative_pitch);

        // ESP_ERROR_CHECK(
        //     mpu6050_get_motion(&dev_high, &accel_high, &rotation_high));

        // ESP_LOGI(TAG, "Accel range2 : %d", dev_high.ranges.accel);
        // ESP_LOGI(TAG, "Gyro range 2:  %d", dev_high.ranges.gyro);
        // ESP_LOGI(TAG, "Acceleration 2: x=%.4f   y=%.4f   z=%.4f",
        // accel_high.x,
        //          accel_high.y, accel_high.z);
        // ESP_LOGI(TAG, "Rotation 2:     x=%.4f   y=%.4f   z=%.4f",
        //          rotation_high.x, rotation_high.y, rotation_high.z);

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

esp_err_t imu_init()
{
    ESP_LOGI(TAG, "init");

    ESP_RETURN_ON_ERROR(i2cdev_init(), TAG, "i2cdev_init()");

    if (xTaskCreate(imu_task, "IMU_Task", 2048, NULL, 5, &imu_task_handle) !=
        pdPASS)
    {
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t imu_calibrate()
{
    ESP_LOGI(TAG, "sending of imu calibrate notification");
    if (xTaskNotify(imu_task_handle, IMU_CALIBRATION_NOTIFY_VALUE,
                    eSetValueWithOverwrite) != pdPASS)
    {
        return ESP_FAIL;
    }
    return ESP_OK;
}