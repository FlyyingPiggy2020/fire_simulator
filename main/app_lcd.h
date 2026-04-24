#pragma once

#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"

void app_lcd_setup_control_pins(void);
esp_lcd_panel_io_handle_t app_lcd_new_panel_io(void);
esp_lcd_panel_handle_t app_lcd_new_panel(esp_lcd_panel_io_handle_t io_handle);
void app_lcd_clear(esp_lcd_panel_handle_t panel_handle, uint16_t color);
void app_lcd_fill_stripes(esp_lcd_panel_io_handle_t io_handle, esp_lcd_panel_handle_t panel_handle);
