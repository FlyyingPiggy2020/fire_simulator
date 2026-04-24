#include "xl9555.h"

#include <stdint.h>
#include "esp_check.h"
#include "i2c_bus.h"

#define XL9555_I2C_ADDRESS         0x20
#define XL9555_REG_OUTPUT_PORT0    0x02
#define XL9555_REG_CONFIG_PORT0    0x06
#define XL9555_LCD_BL_BIT          (1U << 7)

static esp_err_t xl9555_write_reg(i2c_master_dev_handle_t io_expander, uint8_t reg_addr, uint8_t value)
{
    const uint8_t payload[] = {reg_addr, value};
    return i2c_master_transmit(io_expander, payload, sizeof(payload), -1);
}

static esp_err_t xl9555_read_reg(i2c_master_dev_handle_t io_expander, uint8_t reg_addr, uint8_t *value)
{
    return i2c_master_transmit_receive(io_expander, &reg_addr, sizeof(reg_addr), value, 1, -1);
}

i2c_master_dev_handle_t xl9555_init(void)
{
    i2c_master_bus_handle_t i2c_bus = app_i2c_bus_get_handle();

    i2c_master_dev_handle_t io_expander = NULL;
    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = XL9555_I2C_ADDRESS,
        .scl_speed_hz = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &device_config, &io_expander));
    return io_expander;
}

void xl9555_set_lcd_backlight(i2c_master_dev_handle_t io_expander, bool on)
{
    uint8_t config_port0 = 0;
    uint8_t output_port0 = 0;

    ESP_ERROR_CHECK(xl9555_read_reg(io_expander, XL9555_REG_CONFIG_PORT0, &config_port0));
    config_port0 &= (uint8_t)~XL9555_LCD_BL_BIT;
    ESP_ERROR_CHECK(xl9555_write_reg(io_expander, XL9555_REG_CONFIG_PORT0, config_port0));

    ESP_ERROR_CHECK(xl9555_read_reg(io_expander, XL9555_REG_OUTPUT_PORT0, &output_port0));
    if (on) {
        output_port0 |= XL9555_LCD_BL_BIT;
    } else {
        output_port0 &= (uint8_t)~XL9555_LCD_BL_BIT;
    }
    ESP_ERROR_CHECK(xl9555_write_reg(io_expander, XL9555_REG_OUTPUT_PORT0, output_port0));
}
