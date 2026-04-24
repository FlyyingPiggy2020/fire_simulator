#include <stdbool.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "app_lcd.h"
#include "esp_log.h"
#include "xl9555.h"

#define LCD_RGB_TEST_ONLY 0

#if !LCD_RGB_TEST_ONLY
#include "esp_timer.h"
#include "fire_engine.h"
#include "qmi8658.h"
#endif

static const char *TAG = "fpcubic";

#if LCD_RGB_TEST_ONLY
static const uint16_t s_test_colors[] = {
    0x0000,
    0x2124,
    0x4A49,
    0xA124,
    0xF800,
    0xFBE0,
    0xFFE0,
};
#endif

#if !LCD_RGB_TEST_ONLY
static fire_engine_t s_fire = { 0 };
static qmi8658_handle_t s_imu = { 0 };
static bool s_imu_ready = false;

static void fire_apply_imu_mount_correction(float raw_lift_x, float raw_lift_y, float *lift_x, float *lift_y)
{
    *lift_x = -raw_lift_y;
    *lift_y = raw_lift_x;
}

static bool fire_detect_continuous_lift_direction(const qmi8658_data_t *imu_data,
                                                  float *raw_lift_x,
                                                  float *raw_lift_y,
                                                  float *lift_x,
                                                  float *lift_y)
{
    const float accel_deadband_g = 0.35f;
    float gravity_x = imu_data->accel_x_g;
    float gravity_y = imu_data->accel_y_g;
    float gravity_norm = sqrtf(gravity_x * gravity_x + gravity_y * gravity_y);

    if (gravity_norm < accel_deadband_g) {
        return false;
    }

    *raw_lift_x = -gravity_x / gravity_norm;
    *raw_lift_y = -gravity_y / gravity_norm;
    fire_apply_imu_mount_correction(*raw_lift_x, *raw_lift_y, lift_x, lift_y);
    return true;
}

static const char *fire_lift_quadrant_name(float lift_x, float lift_y)
{
    if (fabsf(lift_y) >= fabsf(lift_x)) {
        return (lift_y < 0.0f) ? "up" : "down";
    }
    return (lift_x > 0.0f) ? "right" : "left";
}

static void fire_update_lift_from_imu(void)
{
    const int64_t imu_log_period_us = 500000;
    static float current_lift_x = 0.0f;
    static float current_lift_y = -1.0f;
    static int64_t last_imu_log_us = 0;
    qmi8658_data_t imu_data = { 0 };

    if (!s_imu_ready) {
        return;
    }
    if (qmi8658_read_data(&s_imu, &imu_data) != ESP_OK) {
        ESP_LOGW(TAG, "Read IMU data failed");
        return;
    }

    float next_lift_x = current_lift_x;
    float next_lift_y = current_lift_y;
    float raw_lift_x = current_lift_x;
    float raw_lift_y = current_lift_y;
    bool has_lift_direction = fire_detect_continuous_lift_direction(&imu_data,
                                                                    &raw_lift_x,
                                                                    &raw_lift_y,
                                                                    &next_lift_x,
                                                                    &next_lift_y);
    if (has_lift_direction && (fabsf(next_lift_x - current_lift_x) > 0.05f || fabsf(next_lift_y - current_lift_y) > 0.05f)) {
        if (fire_engine_set_lift_direction(&s_fire, next_lift_x, next_lift_y) != ESP_OK) {
            ESP_LOGW(TAG, "Update fire lift direction failed");
            return;
        }

        current_lift_x = next_lift_x;
        current_lift_y = next_lift_y;
        ESP_LOGI(TAG,
                 "Fire lift -> %s vec=(%.2f, %.2f) accel=(%.2f, %.2f, %.2f)",
                 fire_lift_quadrant_name(current_lift_x, current_lift_y),
                 (double)current_lift_x,
                 (double)current_lift_y,
                 (double)imu_data.accel_x_g,
                 (double)imu_data.accel_y_g,
                 (double)imu_data.accel_z_g);
    }

    int64_t now_us = esp_timer_get_time();
    if (now_us - last_imu_log_us >= imu_log_period_us) {
        last_imu_log_us = now_us;
        ESP_LOGI(TAG,
                 "IMU accel[g] x=%+.3f y=%+.3f z=%+.3f gyro[dps] x=%+.2f y=%+.2f z=%+.2f raw=(%+.2f,%+.2f) lift=(%+.2f,%+.2f) %s%s",
                 (double)imu_data.accel_x_g,
                 (double)imu_data.accel_y_g,
                 (double)imu_data.accel_z_g,
                 (double)imu_data.gyro_x_dps,
                 (double)imu_data.gyro_y_dps,
                 (double)imu_data.gyro_z_dps,
                 (double)raw_lift_x,
                 (double)raw_lift_y,
                 (double)current_lift_x,
                 (double)current_lift_y,
                 fire_lift_quadrant_name(current_lift_x, current_lift_y),
                 has_lift_direction ? "" : " deadband");
    }
}

static void fire_task(void *arg)
{
    (void)arg;
    const int64_t compute_period_us = 33333;
    const int64_t render_period_us = 33333;
    const int64_t imu_period_us = 100000;
    int64_t next_compute_us = esp_timer_get_time();
    int64_t next_render_us = next_compute_us;
    int64_t next_imu_us = next_compute_us;

    while (1) {
        int64_t now_us = esp_timer_get_time();
        bool did_work = false;

        if (now_us >= next_imu_us) {
            fire_update_lift_from_imu();
            next_imu_us += imu_period_us;
            if (next_imu_us < now_us - imu_period_us) {
                next_imu_us = now_us + imu_period_us;
            }
            did_work = true;
        }

        if (now_us >= next_compute_us) {
            (void)fire_engine_compute(&s_fire);
            next_compute_us += compute_period_us;
            if (next_compute_us < now_us - compute_period_us) {
                next_compute_us = now_us + compute_period_us;
            }
            did_work = true;
        }

        if (now_us >= next_render_us) {
            (void)fire_engine_render(&s_fire);
            next_render_us += render_period_us;
            if (next_render_us < now_us - render_period_us) {
                next_render_us = now_us + render_period_us;
            }
            did_work = true;
        }

        if (!did_work) {
            vTaskDelay(pdMS_TO_TICKS(1));
        } else {
            taskYIELD();
        }
    }
}
#endif

void app_main(void)
{
    ESP_LOGI(TAG, "Configure LCD control pins");
    app_lcd_setup_control_pins();

    ESP_LOGI(TAG, "Initialize XL9555 IO expander");
    i2c_master_dev_handle_t io_expander = xl9555_init();
    ESP_LOGI(TAG, "Turn off LCD backlight via XL9555");
    xl9555_set_lcd_backlight(io_expander, false);

    ESP_LOGI(TAG, "Create LCD i80 panel IO");
    esp_lcd_panel_io_handle_t io_handle = app_lcd_new_panel_io();

    ESP_LOGI(TAG, "Initialize ST7789 panel");
    esp_lcd_panel_handle_t panel_handle = app_lcd_new_panel(io_handle);

    ESP_LOGI(TAG, "Turn on LCD backlight via XL9555");
    xl9555_set_lcd_backlight(io_expander, true);
    vTaskDelay(pdMS_TO_TICKS(100));

#if LCD_RGB_TEST_ONLY
    ESP_LOGI(TAG, "RGB test mode: rotate clear colors");
    while (1) {
        for (size_t color_index = 0; color_index < sizeof(s_test_colors) / sizeof(s_test_colors[0]); color_index++) {
            ESP_LOGI(TAG, "Clear LCD with color 0x%04X", s_test_colors[color_index]);
            app_lcd_clear(panel_handle, s_test_colors[color_index]);
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
#else
    ESP_LOGI(TAG, "Initialize fire engine");
    if (fire_engine_init(&s_fire, io_handle, panel_handle) != ESP_OK) {
        ESP_LOGE(TAG, "Fire engine init failed");
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    if (qmi8658_init(&s_imu) == ESP_OK) {
        s_imu_ready = true;
        ESP_LOGI(TAG, "QMI8658 initialized, discrete orientation enabled");
    } else {
        ESP_LOGW(TAG, "QMI8658 init failed, keep default upward fire");
    }

    ESP_LOGI(TAG, "Fire engine running");
    xTaskCreatePinnedToCore(fire_task, "fire_task", 8192, NULL, 5, NULL, 1);
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#endif
}
