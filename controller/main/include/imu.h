#ifndef IMU_H
#define IMU_H

#include "esp_err.h"

esp_err_t imu_init();

esp_err_t imu_calibrate();

#endif  // IMU_H
