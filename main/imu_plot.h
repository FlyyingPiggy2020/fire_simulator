#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"

#define IMU_PLOT_MAX_WIDTH 320

typedef struct {
    esp_lcd_panel_io_handle_t io;
    esp_lcd_panel_handle_t panel;
    uint16_t *frame;
    float x_samples_g[IMU_PLOT_MAX_WIDTH];
    float y_samples_g[IMU_PLOT_MAX_WIDTH];
    float z_samples_g[IMU_PLOT_MAX_WIDTH];
    int screen_width;
    int screen_height;
    int plot_left;
    int plot_top;
    int plot_width;
    int plot_height;
    float display_range_g;
    float min_display_range_g;
    float max_display_range_g;
    float sample_period_s;
    uint16_t shrink_counter;
} imu_plot_t;

esp_err_t imu_plot_init(imu_plot_t *plot, esp_lcd_panel_io_handle_t io, esp_lcd_panel_handle_t panel);
esp_err_t imu_plot_push(imu_plot_t *plot, float x_g, float y_g, float z_g);
