#pragma once

#include <stdbool.h>
#include "driver/i2c_master.h"

i2c_master_dev_handle_t xl9555_init(void);
void xl9555_set_lcd_backlight(i2c_master_dev_handle_t io_expander, bool on);
