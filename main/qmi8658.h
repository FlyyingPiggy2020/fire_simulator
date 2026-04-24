#pragma once

#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

typedef struct {
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
} qmi8658_data_t;

typedef struct {
    i2c_master_dev_handle_t i2c_dev;
    uint8_t i2c_addr;
    float accel_scale_g_per_lsb;
    float gyro_scale_dps_per_lsb;
} qmi8658_handle_t;

esp_err_t qmi8658_init(qmi8658_handle_t *handle);
esp_err_t qmi8658_read_data(qmi8658_handle_t *handle, qmi8658_data_t *data);
