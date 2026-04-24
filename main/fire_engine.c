#include "fire_engine.h"

#include <math.h>
#include <string.h>
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lcd_io_i80.h"
#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define FIRE_SCREEN_WIDTH     320
#define FIRE_SCREEN_HEIGHT    240
#define FIRE_SIM_WIDTH_CELLS  64
#define FIRE_SIM_HEIGHT_CELLS 48
#define FIRE_STRIPE_LINES     20

static const char *TAG = "fire_engine";

typedef enum {
    FIRE_FIELD_U = 0,
    FIRE_FIELD_V = 1,
    FIRE_FIELD_T = 2,
} fire_field_t;

static void *fire_calloc_psram_first(size_t n, size_t size)
{
    void *ptr = heap_caps_calloc(n, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ptr == NULL) {
        ptr = heap_caps_calloc(n, size, MALLOC_CAP_8BIT);
    }
    return ptr;
}

static inline int fire_idx(const fire_engine_t *engine, int x, int y)
{
    return x * engine->ny + y;
}

static inline float fire_clampf(float value, float low, float high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static inline float fire_rand01(void)
{
    return (float)(esp_random() & 0x00FFFFFFU) * (1.0f / 16777215.0f);
}

static inline bool fire_is_valid_lift_direction(float lift_dir_x, float lift_dir_y)
{
    float length2 = lift_dir_x * lift_dir_x + lift_dir_y * lift_dir_y;
    return length2 > 0.01f;
}

static void fire_build_palette(fire_engine_t *engine)
{
    for (int i = 0; i < 256; i++) {
        float value = (float)i / 255.0f;
        float red = 0.0f;
        float green = 0.0f;
        float blue = 0.0f;

        if (value < 0.3f) {
            float scale = value / 0.3f;
            red = 0.2f * scale;
            green = 0.2f * scale;
            blue = 0.2f * scale;
        } else if (value < 0.5f) {
            float scale = (value - 0.3f) / 0.2f;
            red = 0.2f + 0.8f * scale;
            green = 0.1f;
            blue = 0.1f;
        } else {
            float scale = (value - 0.5f) / 0.48f;
            red = 1.0f;
            green = scale;
            blue = 0.0f;
        }

        uint16_t r5 = (uint16_t)(fire_clampf(red, 0.0f, 1.0f) * 31.0f + 0.5f);
        uint16_t g6 = (uint16_t)(fire_clampf(green, 0.0f, 1.0f) * 63.0f + 0.5f);
        uint16_t b5 = (uint16_t)(fire_clampf(blue, 0.0f, 1.0f) * 31.0f + 0.5f);

        engine->palette[i] = (uint16_t)((r5 << 11) | (g6 << 5) | b5);
    }
}

static float fire_sample_field(const fire_engine_t *engine, float x, float y, fire_field_t field)
{
    float h = engine->h;
    float half_h = 0.5f * h;
    float dx = 0.0f;
    float dy = 0.0f;
    const float *field_data = NULL;

    if (field == FIRE_FIELD_U) {
        field_data = engine->u;
        dy = half_h;
    } else if (field == FIRE_FIELD_V) {
        field_data = engine->v;
        dx = half_h;
    } else {
        field_data = engine->t;
        dx = half_h;
        dy = half_h;
    }

    x = fire_clampf(x, h, (float)engine->nx * h);
    y = fire_clampf(y, h, (float)engine->ny * h);

    int x0 = (int)floorf((x - dx) * engine->inv_h);
    int y0 = (int)floorf((y - dy) * engine->inv_h);
    if (x0 < 0) {
        x0 = 0;
    }
    if (y0 < 0) {
        y0 = 0;
    }
    if (x0 > engine->nx - 1) {
        x0 = engine->nx - 1;
    }
    if (y0 > engine->ny - 1) {
        y0 = engine->ny - 1;
    }
    int x1 = (x0 + 1 < engine->nx) ? (x0 + 1) : x0;
    int y1 = (y0 + 1 < engine->ny) ? (y0 + 1) : y0;

    float tx = ((x - dx) - (float)x0 * h) * engine->inv_h;
    float ty = ((y - dy) - (float)y0 * h) * engine->inv_h;
    float sx = 1.0f - tx;
    float sy = 1.0f - ty;

    int n = engine->ny;
    return sx * sy * field_data[x0 * n + y0] + tx * sy * field_data[x1 * n + y0] + tx * ty * field_data[x1 * n + y1] + sx * ty * field_data[x0 * n + y1];
}

static float fire_avg_u(const fire_engine_t *engine, int x, int y)
{
    int n = engine->ny;
    return (engine->u[x * n + y - 1] + engine->u[x * n + y] + engine->u[(x + 1) * n + y - 1] + engine->u[(x + 1) * n + y]) * 0.25f;
}

static float fire_avg_v(const fire_engine_t *engine, int x, int y)
{
    int n = engine->ny;
    return (engine->v[(x - 1) * n + y] + engine->v[x * n + y] + engine->v[(x - 1) * n + y + 1] + engine->v[x * n + y + 1]) * 0.25f;
}

static void fire_solve_incompressibility(fire_engine_t *engine)
{
    int n = engine->ny;
    float over_relaxation = 1.9f;

    for (int iter = 0; iter < engine->pressure_iters; iter++) {
        for (int x = 1; x < engine->nx - 1; x++) {
            if ((x & 0x0F) == 0) {
                taskYIELD();
            }
            for (int y = 1; y < engine->ny - 1; y++) {
                if (engine->s[fire_idx(engine, x, y)] == 0.0f) {
                    continue;
                }

                float sx0 = engine->s[fire_idx(engine, x - 1, y)];
                float sx1 = engine->s[fire_idx(engine, x + 1, y)];
                float sy0 = engine->s[fire_idx(engine, x, y - 1)];
                float sy1 = engine->s[fire_idx(engine, x, y + 1)];
                float sum_s = sx0 + sx1 + sy0 + sy1;
                if (sum_s == 0.0f) {
                    continue;
                }

                float divergence = engine->u[(x + 1) * n + y] - engine->u[x * n + y] + engine->v[x * n + y + 1] - engine->v[x * n + y];
                float pressure = -divergence / sum_s;
                pressure *= over_relaxation;

                engine->u[x * n + y] -= sx0 * pressure;
                engine->u[(x + 1) * n + y] += sx1 * pressure;
                engine->v[x * n + y] -= sy0 * pressure;
                engine->v[x * n + y + 1] += sy1 * pressure;
            }
        }
    }
}

static void fire_extrapolate(fire_engine_t *engine)
{
    int n = engine->ny;
    for (int x = 0; x < engine->nx; x++) {
        engine->u[x * n + 0] = engine->u[x * n + 1];
        engine->u[x * n + engine->ny - 1] = engine->u[x * n + engine->ny - 2];
    }
    for (int y = 0; y < engine->ny; y++) {
        engine->v[0 * n + y] = engine->v[1 * n + y];
        engine->v[(engine->nx - 1) * n + y] = engine->v[(engine->nx - 2) * n + y];
    }
}

static void fire_advect_velocity(fire_engine_t *engine)
{
    memcpy(engine->new_u, engine->u, (size_t)engine->num_cells * sizeof(float));
    memcpy(engine->new_v, engine->v, (size_t)engine->num_cells * sizeof(float));

    float h = engine->h;
    float half_h = 0.5f * h;
    int n = engine->ny;

    for (int x = 1; x < engine->nx; x++) {
        for (int y = 1; y < engine->ny; y++) {
            if (engine->s[x * n + y] != 0.0f && engine->s[(x - 1) * n + y] != 0.0f && y < engine->ny - 1) {
                float px = (float)x * h;
                float py = (float)y * h + half_h;
                float u = engine->u[x * n + y];
                float v = fire_avg_v(engine, x, y);
                px -= engine->dt * u;
                py -= engine->dt * v;
                engine->new_u[x * n + y] = fire_sample_field(engine, px, py, FIRE_FIELD_U);
            }

            if (engine->s[x * n + y] != 0.0f && engine->s[x * n + y - 1] != 0.0f && x < engine->nx - 1) {
                float px = (float)x * h + half_h;
                float py = (float)y * h;
                float u = fire_avg_u(engine, x, y);
                float v = engine->v[x * n + y];
                px -= engine->dt * u;
                py -= engine->dt * v;
                engine->new_v[x * n + y] = fire_sample_field(engine, px, py, FIRE_FIELD_V);
            }
        }
    }

    memcpy(engine->u, engine->new_u, (size_t)engine->num_cells * sizeof(float));
    memcpy(engine->v, engine->new_v, (size_t)engine->num_cells * sizeof(float));
}

static void fire_advect_temperature(fire_engine_t *engine)
{
    memcpy(engine->new_t, engine->t, (size_t)engine->num_cells * sizeof(float));

    float h = engine->h;
    float half_h = 0.5f * h;
    int n = engine->ny;

    for (int x = 1; x < engine->nx - 1; x++) {
        for (int y = 1; y < engine->ny - 1; y++) {
            if (engine->s[x * n + y] != 0.0f) {
                float u = (engine->u[x * n + y] + engine->u[(x + 1) * n + y]) * 0.5f;
                float v = (engine->v[x * n + y] + engine->v[x * n + y + 1]) * 0.5f;
                float px = (float)x * h + half_h - engine->dt * u;
                float py = (float)y * h + half_h - engine->dt * v;
                engine->new_t[x * n + y] = fire_sample_field(engine, px, py, FIRE_FIELD_T);
            }
        }
    }

    memcpy(engine->t, engine->new_t, (size_t)engine->num_cells * sizeof(float));
}

static void fire_add_swirl(fire_engine_t *engine, float x, float y, float omega, float life)
{
    if (engine->num_swirls >= FIRE_ENGINE_MAX_SWIRLS) {
        return;
    }
    int swirl_id = engine->num_swirls++;
    engine->swirl_x[swirl_id] = x;
    engine->swirl_y[swirl_id] = y;
    engine->swirl_omega[swirl_id] = omega;
    engine->swirl_time[swirl_id] = life;
}

static void fire_update_swirl_flow(fire_engine_t *engine)
{
    float swirl_life = 1.0f;
    float swirl_damping = 10.0f * engine->dt;
    float max_x = (float)(engine->nx - 1) * engine->h;
    float max_y = (float)(engine->ny - 1) * engine->h;
    int n = engine->ny;

    int alive = 0;
    for (int swirl_id = 0; swirl_id < engine->num_swirls; swirl_id++) {
        engine->swirl_time[swirl_id] -= engine->dt;
        if (engine->swirl_time[swirl_id] > 0.0f) {
            engine->swirl_x[alive] = engine->swirl_x[swirl_id];
            engine->swirl_y[alive] = engine->swirl_y[swirl_id];
            engine->swirl_omega[alive] = engine->swirl_omega[swirl_id];
            engine->swirl_time[alive] = engine->swirl_time[swirl_id];
            alive++;
        }
    }
    engine->num_swirls = alive;

    for (int swirl_id = 0; swirl_id < engine->num_swirls; swirl_id++) {
        if ((swirl_id & 0x07) == 0) {
            taskYIELD();
        }
        float x = engine->swirl_x[swirl_id];
        float y = engine->swirl_y[swirl_id];
        float swirl_u = (1.0f - swirl_damping) * fire_sample_field(engine, x, y, FIRE_FIELD_U);
        float swirl_v = (1.0f - swirl_damping) * fire_sample_field(engine, x, y, FIRE_FIELD_V);

        x = fire_clampf(x + swirl_u * engine->dt, engine->h, max_x);
        y = fire_clampf(y + swirl_v * engine->dt, engine->h, max_y);
        engine->swirl_x[swirl_id] = x;
        engine->swirl_y[swirl_id] = y;

        float omega = engine->swirl_omega[swirl_id];
        float radius = engine->swirl_max_radius;
        int x0 = (int)floorf((x - radius) * engine->inv_h);
        int y0 = (int)floorf((y - radius) * engine->inv_h);
        int x1 = (int)floorf((x + radius) * engine->inv_h) + 1;
        int y1 = (int)floorf((y + radius) * engine->inv_h) + 1;
        if (x0 < 0) {
            x0 = 0;
        }
        if (y0 < 0) {
            y0 = 0;
        }
        if (x1 > engine->nx - 1) {
            x1 = engine->nx - 1;
        }
        if (y1 > engine->ny - 1) {
            y1 = engine->ny - 1;
        }

        for (int cell_x = x0; cell_x <= x1; cell_x++) {
            for (int cell_y = y0; cell_y <= y1; cell_y++) {
                float px = ((float)cell_x + 0.5f) * engine->h;
                float py = ((float)cell_y + 0.5f) * engine->h;
                float rx = px - x;
                float ry = py - y;
                float distance = sqrtf(rx * rx + ry * ry);
                if (distance >= radius || distance <= 0.0f) {
                    continue;
                }

                float influence = 1.0f - distance / radius;
                float target_u = ry * omega + swirl_u;
                float target_v = -rx * omega + swirl_v;
                int idx = cell_x * n + cell_y;
                engine->u[idx] += (target_u - engine->u[idx]) * influence * 0.6f;
                engine->v[idx] += (target_v - engine->v[idx]) * influence * 0.6f;
            }
        }

        if (engine->swirl_time[swirl_id] > swirl_life) {
            engine->swirl_time[swirl_id] = swirl_life;
        }
    }
}

static void fire_update_temperature_and_buoyancy(fire_engine_t *engine)
{
    float fire_cooling = 1.2f * engine->dt;
    float smoke_cooling = 0.3f * engine->dt;
    float lift = 3.0f;
    float acceleration = 6.0f * engine->dt;
    float min_ring = 0.85f * engine->obstacle_radius;
    float max_ring = engine->obstacle_radius + engine->h;
    float min_ring2 = min_ring * min_ring;
    float max_ring2 = max_ring * max_ring;
    float swirl_spawn = engine->swirl_probability * engine->h * engine->h;
    float swirl_life = 1.0f;
    int n = engine->ny;

    for (int x = 1; x < engine->nx - 1; x++) {
        for (int y = 1; y < engine->ny - 1; y++) {
            int idx = x * n + y;
            float temperature = engine->t[idx];
            float cooling = (temperature < 0.3f) ? smoke_cooling : fire_cooling;
            temperature = fmaxf(temperature - cooling, 0.0f);
            engine->t[idx] = temperature;

            float target_u = temperature * lift * engine->lift_dir_x;
            float target_v = temperature * lift * engine->lift_dir_y;
            engine->u[idx] += (target_u - engine->u[idx]) * acceleration;
            engine->v[idx] += (target_v - engine->v[idx]) * acceleration;

            int spawned = 0;
            if (engine->burning_obstacle) {
                float source_x = engine->obstacle_x;
                float source_y = engine->obstacle_y;
                float dx = ((float)x + 0.5f) * engine->h - source_x;
                float dy = ((float)y + 0.5f) * engine->h - source_y;
                float distance2 = dx * dx + dy * dy;
                if (distance2 >= min_ring2 && distance2 < max_ring2) {
                    engine->t[idx] = 1.0f;
                    if (fire_rand01() < 0.5f * swirl_spawn) {
                        spawned++;
                    }
                }
            }

            if (engine->burning_floor && y < 4) {
                engine->t[idx] = 1.0f;
                engine->u[idx] = 0.0f;
                engine->v[idx] = 0.0f;
                if (fire_rand01() < swirl_spawn) {
                    spawned++;
                }
            }

            for (int spawn_id = 0; spawn_id < spawned; spawn_id++) {
                float omega = (-1.0f + 2.0f * fire_rand01()) * 20.0f;
                fire_add_swirl(engine, (float)x * engine->h, (float)y * engine->h, omega, swirl_life);
            }
        }
    }

    for (int x = 1; x < engine->nx - 1; x++) {
        for (int y = 1; y < engine->ny - 1; y++) {
            int idx = x * n + y;
            if (engine->t[idx] == 1.0f) {
                float avg = (engine->t[(x - 1) * n + (y - 1)] + engine->t[(x + 1) * n + (y - 1)] + engine->t[(x + 1) * n + (y + 1)] + engine->t[(x - 1) * n + (y + 1)]) * 0.25f;
                engine->t[idx] = avg;
            }
        }
    }
}

static void fire_remove_horizontal_drift(fire_engine_t *engine)
{
    float drift_axis_x = (float)(-engine->lift_dir_y);
    float drift_axis_y = (float)engine->lift_dir_x;
    float avg_drift = 0.0f;
    float weighted_center = 0.0f;
    float temperature_sum = 0.0f;
    int sample_count = 0;
    int n = engine->ny;

    for (int x = 1; x < engine->nx - 1; x++) {
        for (int y = 1; y < engine->ny - 1; y++) {
            int idx = x * n + y;
            if (engine->s[idx] == 0.0f || engine->t[idx] < 0.02f) {
                continue;
            }
            avg_drift += engine->u[idx] * drift_axis_x + engine->v[idx] * drift_axis_y;
            float px = ((float)x + 0.5f) * engine->h;
            float py = ((float)y + 0.5f) * engine->h;
            float position_on_drift_axis = px * drift_axis_x + py * drift_axis_y;
            weighted_center += position_on_drift_axis * engine->t[idx];
            temperature_sum += engine->t[idx];
            sample_count++;
        }
    }

    if (sample_count == 0) {
        return;
    }

    avg_drift /= (float)sample_count;
    float source_center = engine->obstacle_x * drift_axis_x + engine->obstacle_y * drift_axis_y;
    float recenter_velocity = 0.0f;
    if (temperature_sum > 0.0f) {
        float plume_center = weighted_center / temperature_sum;
        recenter_velocity = (source_center - plume_center) * 1.5f;
    }

    for (int x = 1; x < engine->nx - 1; x++) {
        for (int y = 1; y < engine->ny - 1; y++) {
            int idx = x * n + y;
            if (engine->s[idx] != 0.0f) {
                float velocity_correction = avg_drift - recenter_velocity;
                engine->u[idx] -= velocity_correction * drift_axis_x;
                engine->v[idx] -= velocity_correction * drift_axis_y;
            }
        }
    }
}

static void fire_apply_outflow_boundary(fire_engine_t *engine)
{
    const int boundary_band = 2;
    const float temperature_decay = 0.92f;
    const float velocity_decay = 0.92f;
    int n = engine->ny;

    if (fabsf(engine->lift_dir_y) >= fabsf(engine->lift_dir_x) && engine->lift_dir_y < 0.0f) {
        for (int x = 1; x < engine->nx - 1; x++) {
            for (int y = 1; y <= boundary_band; y++) {
                int src_idx = x * n + (y + 1);
                int idx = x * n + y;
                engine->t[idx] = engine->t[src_idx] * temperature_decay;
                engine->u[idx] = engine->u[src_idx] * velocity_decay;
                engine->v[idx] = engine->v[src_idx] * velocity_decay;
            }
        }
    } else if (fabsf(engine->lift_dir_y) >= fabsf(engine->lift_dir_x) && engine->lift_dir_y > 0.0f) {
        for (int x = 1; x < engine->nx - 1; x++) {
            for (int y = engine->sim_height_cells - boundary_band + 1; y <= engine->sim_height_cells; y++) {
                int src_idx = x * n + (y - 1);
                int idx = x * n + y;
                engine->t[idx] = engine->t[src_idx] * temperature_decay;
                engine->u[idx] = engine->u[src_idx] * velocity_decay;
                engine->v[idx] = engine->v[src_idx] * velocity_decay;
            }
        }
    } else if (engine->lift_dir_x > 0.0f) {
        for (int x = engine->sim_width_cells - boundary_band + 1; x <= engine->sim_width_cells; x++) {
            for (int y = 1; y < engine->ny - 1; y++) {
                int src_idx = (x - 1) * n + y;
                int idx = x * n + y;
                engine->t[idx] = engine->t[src_idx] * temperature_decay;
                engine->u[idx] = engine->u[src_idx] * velocity_decay;
                engine->v[idx] = engine->v[src_idx] * velocity_decay;
            }
        }
    } else if (engine->lift_dir_x < 0.0f) {
        for (int x = 1; x <= boundary_band; x++) {
            for (int y = 1; y < engine->ny - 1; y++) {
                int src_idx = (x + 1) * n + y;
                int idx = x * n + y;
                engine->t[idx] = engine->t[src_idx] * temperature_decay;
                engine->u[idx] = engine->u[src_idx] * velocity_decay;
                engine->v[idx] = engine->v[src_idx] * velocity_decay;
            }
        }
    }
}

static void fire_update_color_cells(fire_engine_t *engine)
{
    int n = engine->ny;
    for (int x = 1; x <= engine->sim_width_cells; x++) {
        int base = x * n;
        for (int y = 1; y <= engine->sim_height_cells; y++) {
            float temperature = engine->t[base + y];
            int color_index = (int)(fire_clampf(temperature, 0.0f, 1.0f) * 255.0f + 0.5f);
            engine->color_cells[base + y] = engine->palette[color_index];
        }
    }
}

esp_err_t fire_engine_render(fire_engine_t *engine)
{
    ESP_RETURN_ON_FALSE(engine != NULL && engine->color_cells != NULL && engine->stripe_buffer != NULL,
                        ESP_ERR_INVALID_STATE,
                        "fire_engine",
                        "engine not initialized");

    int width = engine->screen_width;
    int height = engine->screen_height;
    const uint16_t *x_map = engine->screen_to_sim_x;
    const uint16_t *y_map = engine->screen_to_sim_y;
    int n = engine->ny;

    for (int stripe_y = 0; stripe_y < height; stripe_y += FIRE_STRIPE_LINES) {
        int lines = FIRE_STRIPE_LINES;
        if (stripe_y + lines > height) {
            lines = height - stripe_y;
        }

        for (int row = 0; row < lines; row++) {
            int screen_y = stripe_y + row;
            int sim_y = y_map[screen_y];

            uint16_t *dst = &engine->stripe_buffer[row * width];
            for (int screen_x = 0; screen_x < width; screen_x++) {
                int sim_x = x_map[screen_x];
                dst[screen_x] = engine->color_cells[sim_x * n + sim_y];
            }
        }

        esp_lcd_panel_draw_bitmap(engine->panel, 0, stripe_y, width, stripe_y + lines, engine->stripe_buffer);
        taskYIELD();
    }
    return ESP_OK;
}

esp_err_t fire_engine_init(fire_engine_t *engine, esp_lcd_panel_io_handle_t io, esp_lcd_panel_handle_t panel)
{
    ESP_RETURN_ON_FALSE(engine != NULL && io != NULL && panel != NULL, ESP_ERR_INVALID_ARG, "fire_engine", "invalid argument");
    memset(engine, 0, sizeof(*engine));

    engine->io = io;
    engine->panel = panel;
    engine->screen_width = FIRE_SCREEN_WIDTH;
    engine->screen_height = FIRE_SCREEN_HEIGHT;
    engine->sim_width_cells = FIRE_SIM_WIDTH_CELLS;
    engine->sim_height_cells = FIRE_SIM_HEIGHT_CELLS;
    engine->nx = engine->sim_width_cells + 2;
    engine->ny = engine->sim_height_cells + 2;
    engine->num_cells = engine->nx * engine->ny;
    engine->h = 1.0f / (float)engine->sim_height_cells;
    engine->inv_h = 1.0f / engine->h;
    engine->dt = 1.0f / 30.0f;
    engine->pressure_iters = 1;
    engine->lift_dir_x = 0;
    engine->lift_dir_y = -1;
    engine->burning_floor = false;
    engine->burning_obstacle = true;
    engine->obstacle_radius = 0.2f;
    engine->obstacle_x = 0.5f * (float)engine->sim_width_cells * engine->h;
    engine->obstacle_y = 0.5f * (float)engine->sim_height_cells * engine->h;
    float obstacle_cell_x = engine->obstacle_x * engine->inv_h;
    float obstacle_cell_y = engine->obstacle_y * engine->inv_h;
    float obstacle_screen_x = obstacle_cell_x * (float)engine->screen_width / (float)engine->sim_width_cells;
    float obstacle_screen_y = obstacle_cell_y * (float)engine->screen_height / (float)engine->sim_height_cells;
    ESP_LOGI(TAG,
             "Fire obstacle center world=(%.3f, %.3f) cell=(%.1f, %.1f) screen=(%.1f, %.1f) radius=%.3f",
             (double)engine->obstacle_x,
             (double)engine->obstacle_y,
             (double)obstacle_cell_x,
             (double)obstacle_cell_y,
             (double)obstacle_screen_x,
             (double)obstacle_screen_y,
             (double)engine->obstacle_radius);
    engine->swirl_probability = 60.0f;
    engine->swirl_max_radius = 0.05f;

    engine->u = fire_calloc_psram_first(engine->num_cells, sizeof(float));
    engine->v = fire_calloc_psram_first(engine->num_cells, sizeof(float));
    engine->new_u = fire_calloc_psram_first(engine->num_cells, sizeof(float));
    engine->new_v = fire_calloc_psram_first(engine->num_cells, sizeof(float));
    engine->s = fire_calloc_psram_first(engine->num_cells, sizeof(float));
    engine->t = fire_calloc_psram_first(engine->num_cells, sizeof(float));
    engine->new_t = fire_calloc_psram_first(engine->num_cells, sizeof(float));
    engine->color_cells = fire_calloc_psram_first(engine->num_cells, sizeof(uint16_t));
    engine->screen_to_sim_x = heap_caps_malloc((size_t)engine->screen_width * sizeof(uint16_t), MALLOC_CAP_8BIT);
    engine->screen_to_sim_y = heap_caps_malloc((size_t)engine->screen_height * sizeof(uint16_t), MALLOC_CAP_8BIT);

    ESP_RETURN_ON_FALSE(engine->u && engine->v && engine->new_u && engine->new_v && engine->s && engine->t && engine->new_t && engine->color_cells && engine->screen_to_sim_x && engine->screen_to_sim_y,
                        ESP_ERR_NO_MEM,
                        "fire_engine",
                        "alloc field failed");

    engine->stripe_buffer = esp_lcd_i80_alloc_draw_buffer(io,
                                                          (size_t)engine->screen_width * FIRE_STRIPE_LINES * sizeof(uint16_t),
                                                          MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(engine->stripe_buffer != NULL, ESP_ERR_NO_MEM, "fire_engine", "alloc stripe buffer failed");

    for (size_t idx = 0; idx < engine->num_cells; idx++) {
        engine->s[idx] = 1.0f;
    }
    for (int screen_x = 0; screen_x < engine->screen_width; screen_x++) {
        int sim_x = 1 + (screen_x * engine->sim_width_cells) / engine->screen_width;
        if (sim_x < 1) {
            sim_x = 1;
        }
        if (sim_x > engine->sim_width_cells) {
            sim_x = engine->sim_width_cells;
        }
        engine->screen_to_sim_x[screen_x] = (uint16_t)sim_x;
    }
    for (int screen_y = 0; screen_y < engine->screen_height; screen_y++) {
        int sim_y = 1 + (screen_y * engine->sim_height_cells) / engine->screen_height;
        if (sim_y < 1) {
            sim_y = 1;
        }
        if (sim_y > engine->sim_height_cells) {
            sim_y = engine->sim_height_cells;
        }
        engine->screen_to_sim_y[screen_y] = (uint16_t)sim_y;
    }

    fire_build_palette(engine);
    fire_update_color_cells(engine);
    ESP_RETURN_ON_ERROR(fire_engine_render(engine), "fire_engine", "initial render failed");
    return ESP_OK;
}

esp_err_t fire_engine_set_lift_direction(fire_engine_t *engine, float lift_dir_x, float lift_dir_y)
{
    ESP_RETURN_ON_FALSE(engine != NULL, ESP_ERR_INVALID_ARG, "fire_engine", "invalid argument");
    ESP_RETURN_ON_FALSE(fire_is_valid_lift_direction(lift_dir_x, lift_dir_y),
                        ESP_ERR_INVALID_ARG,
                        "fire_engine",
                        "invalid lift direction");

    float length = sqrtf(lift_dir_x * lift_dir_x + lift_dir_y * lift_dir_y);
    engine->lift_dir_x = lift_dir_x / length;
    engine->lift_dir_y = lift_dir_y / length;
    return ESP_OK;
}

esp_err_t fire_engine_compute(fire_engine_t *engine)
{
    ESP_RETURN_ON_FALSE(engine != NULL && engine->u != NULL && engine->stripe_buffer != NULL,
                        ESP_ERR_INVALID_STATE,
                        "fire_engine",
                        "engine not initialized");

    fire_solve_incompressibility(engine);
    fire_extrapolate(engine);
    fire_advect_velocity(engine);
    fire_advect_temperature(engine);
    fire_update_swirl_flow(engine);
    fire_update_temperature_and_buoyancy(engine);
    fire_remove_horizontal_drift(engine);
    fire_apply_outflow_boundary(engine);
    fire_update_color_cells(engine);
    return ESP_OK;
}

esp_err_t fire_engine_step(fire_engine_t *engine)
{
    ESP_RETURN_ON_ERROR(fire_engine_compute(engine), "fire_engine", "compute failed");
    ESP_RETURN_ON_ERROR(fire_engine_render(engine), "fire_engine", "render failed");
    return ESP_OK;
}
