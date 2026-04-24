#include "i2c_bus.h"

#include "board_pins.h"
#include "esp_check.h"

static i2c_master_bus_handle_t s_i2c_bus = NULL;

i2c_master_bus_handle_t app_i2c_bus_get_handle(void)
{
    if (s_i2c_bus != NULL) {
        return s_i2c_bus;
    }

    const i2c_master_bus_config_t bus_config = {
        .i2c_port = -1,
        .sda_io_num = PIN_NUM_I2C_SDA,
        .scl_io_num = PIN_NUM_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &s_i2c_bus));
    return s_i2c_bus;
}
