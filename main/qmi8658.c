#include "qmi8658.h"

#include <stdbool.h>
#include <string.h>
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "i2c_bus.h"

#define QMI8658_WHO_AM_I_REG      0x00
#define QMI8658_CTRL1_REG         0x02
#define QMI8658_CTRL2_REG         0x03
#define QMI8658_CTRL3_REG         0x04
#define QMI8658_CTRL7_REG         0x08
#define QMI8658_DATA_START_REG    0x35
#define QMI8658_WHO_AM_I_VALUE    0x05

#define QMI8658_I2C_ADDR_LOW      0x6A
#define QMI8658_I2C_ADDR_HIGH     0x6B

static esp_err_t qmi8658_write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t value)
{
    const uint8_t payload[] = {reg, value};
    return i2c_master_transmit(dev, payload, sizeof(payload), -1);
}

static esp_err_t qmi8658_read_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *value)
{
    return i2c_master_transmit_receive(dev, &reg, sizeof(reg), value, 1, -1);
}

static esp_err_t qmi8658_add_device(i2c_master_bus_handle_t bus, uint8_t address, i2c_master_dev_handle_t *dev)
{
    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = address,
        .scl_speed_hz = 400000,
    };
    return i2c_master_bus_add_device(bus, &device_config, dev);
}

static esp_err_t qmi8658_try_probe(i2c_master_bus_handle_t bus, uint8_t address, i2c_master_dev_handle_t *dev)
{
    ESP_RETURN_ON_ERROR(qmi8658_add_device(bus, address, dev), "qmi8658", "add i2c device failed");
    uint8_t who_am_i = 0;
    esp_err_t ret = qmi8658_read_reg(*dev, QMI8658_WHO_AM_I_REG, &who_am_i);
    if (ret != ESP_OK || who_am_i != QMI8658_WHO_AM_I_VALUE) {
        i2c_master_bus_rm_device(*dev);
        *dev = NULL;
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

esp_err_t qmi8658_init(qmi8658_handle_t *handle)
{
    ESP_RETURN_ON_FALSE(handle != NULL, ESP_ERR_INVALID_ARG, "qmi8658", "invalid argument");
    memset(handle, 0, sizeof(*handle));

    i2c_master_bus_handle_t i2c_bus = app_i2c_bus_get_handle();
    i2c_master_dev_handle_t i2c_dev = NULL;

    esp_err_t ret = qmi8658_try_probe(i2c_bus, QMI8658_I2C_ADDR_LOW, &i2c_dev);
    if (ret != ESP_OK) {
        ESP_RETURN_ON_ERROR(qmi8658_try_probe(i2c_bus, QMI8658_I2C_ADDR_HIGH, &i2c_dev), "qmi8658", "probe failed");
    }

    // CTRL1: enable register auto-increment for burst reads.
    ESP_RETURN_ON_ERROR(qmi8658_write_reg(i2c_dev, QMI8658_CTRL1_REG, 0x40), "qmi8658", "write ctrl1 failed");
    // CTRL2: accelerometer FS=+-4g, ODR=125Hz.
    ESP_RETURN_ON_ERROR(qmi8658_write_reg(i2c_dev, QMI8658_CTRL2_REG, 0x16), "qmi8658", "write ctrl2 failed");
    // CTRL3: gyroscope FS=+-512dps, ODR=125Hz.
    ESP_RETURN_ON_ERROR(qmi8658_write_reg(i2c_dev, QMI8658_CTRL3_REG, 0x56), "qmi8658", "write ctrl3 failed");
    // CTRL7: enable accel and gyro.
    ESP_RETURN_ON_ERROR(qmi8658_write_reg(i2c_dev, QMI8658_CTRL7_REG, 0x03), "qmi8658", "write ctrl7 failed");

    handle->i2c_dev = i2c_dev;
    handle->i2c_addr = (ret == ESP_OK) ? QMI8658_I2C_ADDR_LOW : QMI8658_I2C_ADDR_HIGH;
    handle->accel_scale_g_per_lsb = 4.0f / 32768.0f;
    handle->gyro_scale_dps_per_lsb = 512.0f / 32768.0f;
    return ESP_OK;
}

esp_err_t qmi8658_read_data(qmi8658_handle_t *handle, qmi8658_data_t *data)
{
    ESP_RETURN_ON_FALSE(handle != NULL && data != NULL, ESP_ERR_INVALID_ARG, "qmi8658", "invalid argument");
    ESP_RETURN_ON_FALSE(handle->i2c_dev != NULL, ESP_ERR_INVALID_STATE, "qmi8658", "device not initialized");

    uint8_t raw[12] = {0};
    ESP_RETURN_ON_ERROR(i2c_master_transmit_receive(handle->i2c_dev, (uint8_t[]){QMI8658_DATA_START_REG}, 1, raw, sizeof(raw), -1),
                        "qmi8658", "read sensor data failed");

    const int16_t acc_x = (int16_t)((raw[1] << 8) | raw[0]);
    const int16_t acc_y = (int16_t)((raw[3] << 8) | raw[2]);
    const int16_t acc_z = (int16_t)((raw[5] << 8) | raw[4]);
    const int16_t gyro_x = (int16_t)((raw[7] << 8) | raw[6]);
    const int16_t gyro_y = (int16_t)((raw[9] << 8) | raw[8]);
    const int16_t gyro_z = (int16_t)((raw[11] << 8) | raw[10]);

    data->accel_x_g = acc_x * handle->accel_scale_g_per_lsb;
    data->accel_y_g = acc_y * handle->accel_scale_g_per_lsb;
    data->accel_z_g = acc_z * handle->accel_scale_g_per_lsb;
    data->gyro_x_dps = gyro_x * handle->gyro_scale_dps_per_lsb;
    data->gyro_y_dps = gyro_y * handle->gyro_scale_dps_per_lsb;
    data->gyro_z_dps = gyro_z * handle->gyro_scale_dps_per_lsb;
    return ESP_OK;
}
