#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"

#define FIRE_ENGINE_MAX_SWIRLS 32

typedef struct {
    esp_lcd_panel_io_handle_t io;
    esp_lcd_panel_handle_t panel;
    int screen_width;
    int screen_height;
    int sim_width_cells;
    int sim_height_cells;
    int nx;
    int ny;
    int num_cells;
    float h;
    float inv_h;
    float dt;
    int pressure_iters; // 迭代次数
    float lift_dir_x;
    float lift_dir_y;
    bool burning_floor;
    bool burning_obstacle;
    float obstacle_x;
    float obstacle_y;
    float obstacle_radius;
    float swirl_probability;
    float swirl_max_radius;
    int num_swirls;
    float swirl_x[FIRE_ENGINE_MAX_SWIRLS];
    float swirl_y[FIRE_ENGINE_MAX_SWIRLS];
    float swirl_omega[FIRE_ENGINE_MAX_SWIRLS];
    float swirl_time[FIRE_ENGINE_MAX_SWIRLS];
    float *u;
    float *v;
    float *new_u;
    float *new_v;
    float *s;
    float *t;
    float *new_t;
    uint16_t *color_cells;
    uint16_t *screen_to_sim_x;
    uint16_t *screen_to_sim_y;
    uint16_t *stripe_buffer;
    uint16_t palette[256];
} fire_engine_t;

esp_err_t fire_engine_init(fire_engine_t *engine, esp_lcd_panel_io_handle_t io, esp_lcd_panel_handle_t panel);
esp_err_t fire_engine_set_lift_direction(fire_engine_t *engine, float lift_dir_x, float lift_dir_y);
esp_err_t fire_engine_compute(fire_engine_t *engine);
esp_err_t fire_engine_render(fire_engine_t *engine);
esp_err_t fire_engine_step(fire_engine_t *engine);
