#include "imu.h"

#include <math.h>

#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2cdev.h"
#include "led.h"
#include "midi.h"
#include "mpu6050.h"
#include "sdkconfig.h"

static const char *TAG = "IMU";

enum
{
    IMU_NOTIFY_CALIBRATE = 1U,

    IMU_COUNT = 2,

    IMU_CALIBRATION_SAMPLES = 300,
    IMU_CALIBRATION_DELAY_MS = 10,
    IMU_CALIBRATION_MIN_VALID_SAMPLES = 200,

    IMU_RECONNECT_INTERVAL_MS = 250,
    IMU_LOOP_DELAY_MS = 10,

    IMU_READ_FAILURES_BEFORE_DISCONNECT = 3,

    IMU_I2C_SPEED_HZ = 100000,
};

static const float IMU_CAL_MAX_GYRO_STDDEV_DPS = 1.5F;
static const float RAD_TO_DEG = 57.2957795131F;
static const float COMPLEMENTARY_FILTER_TAU = 0.5F;
static const float IMU_ACCEL_TAU_S = 0.05F;

static TaskHandle_t imu_task_handle;

typedef struct
{
    float gyro_bias_x_dps;
    float gyro_bias_y_dps;
    float gyro_bias_z_dps;

    float pitch_zero_deg;
    float roll_zero_deg;

    float accel_norm_zero_g;
} imu_calibration_t;

typedef struct
{
    mpu6050_dev_t dev;
    bool connected;
    uint8_t failures;
} imu_device_t;

static imu_calibration_t calibration = {.accel_norm_zero_g = 1.0F};

static float pitch_filtered_deg;
static float roll_filtered_deg;

static float accel_avg_g;

static int count_connected(const imu_device_t imus[])
{
    int count = 0;

    for (int i = 0; i < IMU_COUNT; i++)
    {
        if (imus[i].connected)
        {
            count++;
        }
    }

    return count;
}

static void recover_i2c_bus()
{
    void *handle = NULL;

    if (i2cdev_get_shared_handle(I2C_NUM_0, &handle) == ESP_OK &&
        handle != NULL)
    {
        i2c_master_bus_reset((i2c_master_bus_handle_t)handle);
    }
}

static bool connect_device(imu_device_t *imu)
{
    uint8_t device_id = 0;

    if (mpu6050_get_device_id(&imu->dev, &device_id) != ESP_OK ||
        mpu6050_init(&imu->dev) != ESP_OK ||
        mpu6050_set_full_scale_gyro_range(&imu->dev, MPU6050_GYRO_RANGE_500) !=
            ESP_OK)
    {
        recover_i2c_bus();
        return false;
    }

    imu->failures = 0;
    return true;
}

static void connect_missing(imu_device_t imus[])
{
    for (int i = 0; i < IMU_COUNT; i++)
    {
        if (!imus[i].connected)
        {
            imus[i].connected = connect_device(&imus[i]);
        }
    }
}

static int read_motion(imu_device_t imus[], mpu6050_acceleration_t *accel,
                       mpu6050_rotation_t *rotation)
{
    float accel_x = 0.0F;
    float accel_y = 0.0F;
    float accel_z = 0.0F;

    float gyro_x = 0.0F;
    float gyro_y = 0.0F;
    float gyro_z = 0.0F;

    int count = 0;

    for (int i = 0; i < IMU_COUNT; i++)
    {
        if (!imus[i].connected)
        {
            continue;
        }

        mpu6050_acceleration_t current_accel = {0};
        mpu6050_rotation_t current_rotation = {0};

        if (mpu6050_get_motion(&imus[i].dev, &current_accel,
                               &current_rotation) != ESP_OK)
        {
            recover_i2c_bus();

            if (++imus[i].failures >= IMU_READ_FAILURES_BEFORE_DISCONNECT)
            {
                imus[i].connected = false;
            }

            continue;
        }

        imus[i].failures = 0;

        accel_x += current_accel.x;
        accel_y += current_accel.y;
        accel_z += current_accel.z;

        gyro_x += current_rotation.x;
        gyro_y += current_rotation.y;
        gyro_z += current_rotation.z;

        count++;
    }

    if (count == 0)
    {
        return 0;
    }

    const float inv_count = 1.0F / (float)count;

    accel->x = accel_x * inv_count;
    accel->y = accel_y * inv_count;
    accel->z = accel_z * inv_count;

    rotation->x = gyro_x * inv_count;
    rotation->y = gyro_y * inv_count;
    rotation->z = gyro_z * inv_count;

    return count;
}

static void update_connection_led(int connected, int *last_connected)
{
    if (connected == *last_connected)
    {
        return;
    }

    *last_connected = connected;

    if (connected == 0)
    {
        led_blinking(FAST_BLINKING);
    }
    else if (connected < IMU_COUNT)
    {
        led_blinking(SLOW_BLINKING);
    }
    else
    {
        led_blinking(STOP_BLINKING);
    }
}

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

    // wait until steady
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

    // initialize the complementary filter at the neutral position
    pitch_filtered_deg = pitch_zero;
    roll_filtered_deg = roll_zero;

    ESP_LOGI(TAG, "gyro bias: x=%.3f y=%.3f z=%.3f deg/s", gyro_bias_x,
             gyro_bias_y, gyro_bias_z);

    ESP_LOGI(TAG, "neutral orientation: pitch=%.2f roll=%.2f", pitch_zero,
             roll_zero);

    ESP_LOGI(TAG, "calibration complete");

    return ESP_OK;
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

    // adapt the filter coefficient
    const float alpha =
        COMPLEMENTARY_FILTER_TAU / (COMPLEMENTARY_FILTER_TAU + dt);

    // predict orientation using the gyroscope
    const float pitch_pred =
        normalize_angle_deg(pitch_filtered_deg + gyro_x * dt);

    const float roll_pred =
        normalize_angle_deg(roll_filtered_deg + gyro_y * dt);

    // correct using the accelerometer
    const float pitch_error = normalize_angle_deg(pitch_acc - pitch_pred);

    const float roll_error = normalize_angle_deg(roll_acc - roll_pred);

    pitch_filtered_deg =
        normalize_angle_deg(pitch_pred + (1.0F - alpha) * pitch_error);

    roll_filtered_deg =
        normalize_angle_deg(roll_pred + (1.0F - alpha) * roll_error);
}

static float dynamic_accel_g(const mpu6050_acceleration_t *accel)
{
    const float pitch_rad = pitch_filtered_deg / RAD_TO_DEG;
    const float roll_rad = roll_filtered_deg / RAD_TO_DEG;

    const float gravity_x = -sinf(roll_rad) * calibration.accel_norm_zero_g;

    const float gravity_y =
        sinf(pitch_rad) * cosf(roll_rad) * calibration.accel_norm_zero_g;

    const float gravity_z =
        cosf(pitch_rad) * cosf(roll_rad) * calibration.accel_norm_zero_g;

    const float dx = accel->x - gravity_x;
    const float dy = accel->y - gravity_y;
    const float dz = accel->z - gravity_z;

    return sqrtf(dx * dx + dy * dy + dz * dz);
}

void imu_task(void *pvParameters)
{
    static const uint8_t addresses[IMU_COUNT] = {
        MPU6050_I2C_ADDRESS_LOW,
        MPU6050_I2C_ADDRESS_HIGH,
    };

    imu_device_t imus[IMU_COUNT] = {0};

    for (int i = 0; i < IMU_COUNT; i++)
    {
        ESP_ERROR_CHECK(mpu6050_init_desc(&imus[i].dev, addresses[i], I2C_NUM_0,
                                          CONFIG_MPU6050_SDA_GPIO,
                                          CONFIG_MPU6050_SCL_GPIO));

        imus[i].dev.i2c_dev.cfg.master.clk_speed = IMU_I2C_SPEED_HZ;
    }

    static int64_t prev_measurement_time_us = 0;

    int64_t last_connect_attempt_us = 0;
    int last_connected = -1;
    uint32_t notify_value = 0;

    for (;;)
    {
        const int64_t now_us = esp_timer_get_time();

        if (now_us - last_connect_attempt_us >=
            (int64_t)IMU_RECONNECT_INTERVAL_MS * 1000)
        {
            last_connect_attempt_us = now_us;
            connect_missing(imus);
        }

        const int connected = count_connected(imus);

        if (connected != last_connected)
        {
            if (connected == 0)
            {
                midi_performance_abort();
                prev_measurement_time_us = 0;
                accel_avg_g = 0.0F;
            }

            update_connection_led(connected, &last_connected);
        }

        if (connected == 0)
        {
            vTaskDelay(pdMS_TO_TICKS(IMU_RECONNECT_INTERVAL_MS));
            continue;
        }

        if (xTaskNotifyWait(0, ULONG_MAX, &notify_value, 0) == pdPASS)
        {
            if (notify_value & IMU_NOTIFY_CALIBRATE)
            {
                midi_performance_abort();

                esp_err_t ret = calibrate(imus);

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
                accel_avg_g = 0.0F;
            }
        }

        mpu6050_acceleration_t accel = {0};
        mpu6050_rotation_t rotation = {0};

        if (read_motion(imus, &accel, &rotation) == 0)
        {
            vTaskDelay(pdMS_TO_TICKS(IMU_RECONNECT_INTERVAL_MS));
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

        update_filter(&accel, &rotation, dt);

        const float dynamic_accel = dynamic_accel_g(&accel);

        if (dt > 0.0F)
        {
            accel_avg_g +=
                (dynamic_accel - accel_avg_g) * dt / (IMU_ACCEL_TAU_S + dt);
        }
        else
        {
            accel_avg_g = dynamic_accel;
        }

        const float relative_pitch = normalize_angle_deg(
            pitch_filtered_deg - calibration.pitch_zero_deg);

        const float relative_roll =
            normalize_angle_deg(roll_filtered_deg - calibration.roll_zero_deg);

        midi_performance_update(relative_pitch, relative_roll, accel_avg_g, dt);

        vTaskDelay(pdMS_TO_TICKS(IMU_LOOP_DELAY_MS));
    }
}

esp_err_t imu_init()
{
    ESP_LOGI(TAG, "init");

    ESP_RETURN_ON_ERROR(i2cdev_init(), TAG, "i2cdev_init()");

    if (xTaskCreate(imu_task, "IMU_Task", 4096, NULL, 5, &imu_task_handle) !=
        pdPASS)
    {
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t imu_calibrate()
{
    ESP_LOGI(TAG, "sending of imu calibrate notification");

    if (imu_task_handle == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (xTaskNotify(imu_task_handle, IMU_NOTIFY_CALIBRATE, eSetBits) != pdPASS)
    {
        return ESP_FAIL;
    }

    return ESP_OK;
}
