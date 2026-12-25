#pragma once
#include "stub.h"
esp_err_t bean_imu_read_raw(int16_t *, int16_t *);
float bean_imu_accel_lsb(void);
float bean_imu_gyro_lsb(void);
