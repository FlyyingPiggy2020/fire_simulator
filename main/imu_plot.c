#include "imu_plot.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_check.h"
#include "esp_log.h"
#include "esp_lcd_io_i80.h"
#include "esp_heap_caps.h"

#define PLOT_SCREEN_WIDTH      320
#define PLOT_SCREEN_HEIGHT     240
#define PLOT_MARGIN_LEFT       30
#define PLOT_MARGIN_RIGHT      6
#define PLOT_MARGIN_TOP        8
#define PLOT_MARGIN_BOTTOM     26

#define PLOT_GRID_COLOR        0x3186
#define PLOT_AXIS_COLOR        0xFFFF
#define PLOT_ZERO_LINE_COLOR   0x7BEF
#define PLOT_X_COLOR           0xF800
#define PLOT_Y_COLOR           0x07E0
#define PLOT_Z_COLOR           0x001F
#define PLOT_FLUSH_LINES       20

static const char *TAG = "imu_plot";

static const uint8_t GLYPH_SPACE[7] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t GLYPH_DOT[7] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C};
static const uint8_t GLYPH_PLUS[7] = {0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00};
static const uint8_t GLYPH_MINUS[7] = {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00};
static const uint8_t GLYPH_0[7] = {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E};
static const uint8_t GLYPH_1[7] = {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E};
static const uint8_t GLYPH_2[7] = {0x0E, 0x11, 0x01, 0x0E, 0x10, 0x10, 0x1F};
static const uint8_t GLYPH_3[7] = {0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E};
static const uint8_t GLYPH_4[7] = {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02};
static const uint8_t GLYPH_5[7] = {0x1F, 0x10, 0x10, 0x1E, 0x01, 0x01, 0x1E};
static const uint8_t GLYPH_6[7] = {0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E};
static const uint8_t GLYPH_7[7] = {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08};
static const uint8_t GLYPH_8[7] = {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E};
static const uint8_t GLYPH_9[7] = {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E};
static const uint8_t GLYPH_G[7] = {0x00, 0x0E, 0x11, 0x11, 0x0F, 0x01, 0x0E};
static const uint8_t GLYPH_S[7] = {0x00, 0x0F, 0x10, 0x0E, 0x01, 0x1E, 0x00};

static inline int clamp_int(int value, int low, int high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static inline void set_pixel(imu_plot_t *plot, int x, int y, uint16_t color)
{
    if (x < 0 || y < 0 || x >= plot->screen_width || y >= plot->screen_height) {
        return;
    }
    plot->frame[y * plot->screen_width + x] = color;
}

static const uint8_t *font5x7_get_glyph(char ch)
{
    switch (ch) {
        case '0': return GLYPH_0;
        case '1': return GLYPH_1;
        case '2': return GLYPH_2;
        case '3': return GLYPH_3;
        case '4': return GLYPH_4;
        case '5': return GLYPH_5;
        case '6': return GLYPH_6;
        case '7': return GLYPH_7;
        case '8': return GLYPH_8;
        case '9': return GLYPH_9;
        case '+': return GLYPH_PLUS;
        case '-': return GLYPH_MINUS;
        case '.': return GLYPH_DOT;
        case 'g':
        case 'G': return GLYPH_G;
        case 's':
        case 'S': return GLYPH_S;
        case ' ': return GLYPH_SPACE;
        default: return GLYPH_SPACE;
    }
}

static void draw_char_5x7(imu_plot_t *plot, int x, int y, char ch, uint16_t color)
{
    const uint8_t *glyph = font5x7_get_glyph(ch);
    for (int row = 0; row < 7; row++) {
        const uint8_t bits = glyph[row];
        for (int col = 0; col < 5; col++) {
            if ((bits & (1U << (4 - col))) != 0) {
                set_pixel(plot, x + col, y + row, color);
            }
        }
    }
}

static void draw_text_5x7(imu_plot_t *plot, int x, int y, const char *text, uint16_t color)
{
    if (text == NULL) {
        return;
    }
    int cursor_x = x;
    for (size_t i = 0; text[i] != '\0'; i++) {
        draw_char_5x7(plot, cursor_x, y, text[i], color);
        cursor_x += 6;
    }
}

static int text_width_5x7(const char *text)
{
    if (text == NULL || text[0] == '\0') {
        return 0;
    }
    return (int)strlen(text) * 6 - 1;
}

static void draw_line(imu_plot_t *plot, int x0, int y0, int x1, int y1, uint16_t color)
{
    int dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int sx = (x0 < x1) ? 1 : -1;
    int dy = -((y1 > y0) ? (y1 - y0) : (y0 - y1));
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;

    while (true) {
        set_pixel(plot, x0, y0, color);
        if (x0 == x1 && y0 == y1) {
            break;
        }
        const int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static int value_to_y(const imu_plot_t *plot, float value_g)
{
    const float clipped = (value_g > plot->display_range_g) ? plot->display_range_g :
                          ((value_g < -plot->display_range_g) ? -plot->display_range_g : value_g);
    const float normalized = clipped / plot->display_range_g;
    const int amplitude = (plot->plot_height - 1) / 2;
    const int y_center = plot->plot_top + (plot->plot_height - 1) / 2;
    return clamp_int(y_center - (int)(normalized * amplitude), plot->plot_top, plot->plot_top + plot->plot_height - 1);
}

static float pick_display_range(float required_g, float min_range_g, float max_range_g)
{
    static const float levels[] = {0.25f, 0.5f, 1.0f, 2.0f, 4.0f, 8.0f, 16.0f};
    if (required_g <= min_range_g) {
        return min_range_g;
    }
    for (size_t i = 0; i < sizeof(levels) / sizeof(levels[0]); i++) {
        const float level = levels[i];
        if (level < min_range_g) {
            continue;
        }
        if (level >= required_g && level <= max_range_g) {
            return level;
        }
    }
    return max_range_g;
}

static float calc_visible_abs_max(const imu_plot_t *plot)
{
    float max_abs_g = 0.0f;
    for (int i = 0; i < plot->plot_width; i++) {
        const float ax = fabsf(plot->x_samples_g[i]);
        const float ay = fabsf(plot->y_samples_g[i]);
        const float az = fabsf(plot->z_samples_g[i]);
        if (ax > max_abs_g) {
            max_abs_g = ax;
        }
        if (ay > max_abs_g) {
            max_abs_g = ay;
        }
        if (az > max_abs_g) {
            max_abs_g = az;
        }
    }
    return max_abs_g;
}

static void update_display_range(imu_plot_t *plot)
{
    const float max_abs_g = calc_visible_abs_max(plot);
    const float required_range = (max_abs_g * 1.20f) + 0.02f;
    const float target_range = pick_display_range(required_range, plot->min_display_range_g, plot->max_display_range_g);

    if (target_range > plot->display_range_g) {
        plot->display_range_g = target_range;
        plot->shrink_counter = 0;
        ESP_LOGI(TAG, "Y scale switched to +/-%.2fg", plot->display_range_g);
        return;
    }

    if (target_range < plot->display_range_g) {
        if (max_abs_g < (plot->display_range_g * 0.45f)) {
            plot->shrink_counter++;
        } else {
            plot->shrink_counter = 0;
        }
        if (plot->shrink_counter >= 25) {
            plot->display_range_g = target_range;
            plot->shrink_counter = 0;
            ESP_LOGI(TAG, "Y scale switched to +/-%.2fg", plot->display_range_g);
        }
    } else {
        plot->shrink_counter = 0;
    }
}

static void draw_axes_and_grid(imu_plot_t *plot)
{
    const int left = plot->plot_left;
    const int top = plot->plot_top;
    const int right = left + plot->plot_width - 1;
    const int bottom = top + plot->plot_height - 1;
    const int zero_y = value_to_y(plot, 0.0f);

    for (int x = left; x <= right; x++) {
        set_pixel(plot, x, top, PLOT_GRID_COLOR);
        set_pixel(plot, x, bottom, PLOT_AXIS_COLOR);
    }
    for (int y = top; y <= bottom; y++) {
        set_pixel(plot, left, y, PLOT_AXIS_COLOR);
        set_pixel(plot, right, y, PLOT_GRID_COLOR);
    }

    for (int x = left + 40; x < right; x += 40) {
        for (int y = top + 1; y < bottom; y++) {
            set_pixel(plot, x, y, PLOT_GRID_COLOR);
        }
    }
    for (int i = 1; i <= 3; i++) {
        const int y = top + (i * (plot->plot_height - 1) / 4);
        for (int x = left + 1; x < right; x++) {
            set_pixel(plot, x, y, PLOT_GRID_COLOR);
        }
    }

    for (int x = left + 1; x < right; x++) {
        set_pixel(plot, x, zero_y, PLOT_ZERO_LINE_COLOR);
    }

    for (int x = left; x <= right; x += 40) {
        for (int t = 0; t < 5; t++) {
            set_pixel(plot, x, bottom + t, PLOT_AXIS_COLOR);
        }
    }
    for (int i = 0; i <= 4; i++) {
        const int y = top + (i * (plot->plot_height - 1) / 4);
        for (int t = 0; t < 5; t++) {
            set_pixel(plot, left - t, y, PLOT_AXIS_COLOR);
        }
    }

    char y_label[12] = {0};
    snprintf(y_label, sizeof(y_label), "+%.1fg", plot->display_range_g);
    draw_text_5x7(plot, 0, clamp_int(top - 2, 0, plot->screen_height - 7), y_label, PLOT_AXIS_COLOR);

    draw_text_5x7(plot, 6, clamp_int(zero_y - 3, 0, plot->screen_height - 7), "0g", PLOT_AXIS_COLOR);

    snprintf(y_label, sizeof(y_label), "-%.1fg", plot->display_range_g);
    draw_text_5x7(plot, 0, clamp_int(bottom - 5, 0, plot->screen_height - 7), y_label, PLOT_AXIS_COLOR);

    for (int x = left; x <= right; x += 40) {
        const float age_s = (float)(right - x) * plot->sample_period_s;
        char time_label[10] = {0};
        if (age_s < 10.0f) {
            snprintf(time_label, sizeof(time_label), "%.1fs", age_s);
        } else {
            snprintf(time_label, sizeof(time_label), "%.0fs", age_s);
        }
        const int label_w = text_width_5x7(time_label);
        const int label_x = clamp_int(x - (label_w / 2), 0, plot->screen_width - label_w);
        draw_text_5x7(plot, label_x, clamp_int(bottom + 8, 0, plot->screen_height - 7), time_label, PLOT_AXIS_COLOR);
    }
}

static void redraw_plot(imu_plot_t *plot)
{
    memset(plot->frame, 0, (size_t)plot->screen_width * plot->screen_height * sizeof(uint16_t));
    draw_axes_and_grid(plot);

    for (int i = 1; i < plot->plot_width; i++) {
        const int x0 = plot->plot_left + i - 1;
        const int x1 = plot->plot_left + i;
        draw_line(plot, x0, value_to_y(plot, plot->x_samples_g[i - 1]), x1, value_to_y(plot, plot->x_samples_g[i]), PLOT_X_COLOR);
        draw_line(plot, x0, value_to_y(plot, plot->y_samples_g[i - 1]), x1, value_to_y(plot, plot->y_samples_g[i]), PLOT_Y_COLOR);
        draw_line(plot, x0, value_to_y(plot, plot->z_samples_g[i - 1]), x1, value_to_y(plot, plot->z_samples_g[i]), PLOT_Z_COLOR);
    }
}

static esp_err_t flush_plot_frame(imu_plot_t *plot)
{
    for (int y = 0; y < plot->screen_height; y += PLOT_FLUSH_LINES) {
        const int lines = ((y + PLOT_FLUSH_LINES) <= plot->screen_height) ? PLOT_FLUSH_LINES : (plot->screen_height - y);
        const uint16_t *line_ptr = &plot->frame[y * plot->screen_width];
        esp_err_t ret = esp_lcd_panel_draw_bitmap(plot->panel,
                                                  0,
                                                  y,
                                                  plot->screen_width,
                                                  y + lines,
                                                  line_ptr);
        if (ret != ESP_OK) {
            return ret;
        }
    }
    return ESP_OK;
}

esp_err_t imu_plot_init(imu_plot_t *plot, esp_lcd_panel_io_handle_t io, esp_lcd_panel_handle_t panel)
{
    ESP_RETURN_ON_FALSE(plot != NULL && io != NULL && panel != NULL, ESP_ERR_INVALID_ARG, "imu_plot", "invalid argument");
    memset(plot, 0, sizeof(*plot));

    plot->io = io;
    plot->panel = panel;
    plot->screen_width = PLOT_SCREEN_WIDTH;
    plot->screen_height = PLOT_SCREEN_HEIGHT;
    plot->plot_left = PLOT_MARGIN_LEFT;
    plot->plot_top = PLOT_MARGIN_TOP;
    plot->plot_width = plot->screen_width - PLOT_MARGIN_LEFT - PLOT_MARGIN_RIGHT;
    plot->plot_height = plot->screen_height - PLOT_MARGIN_TOP - PLOT_MARGIN_BOTTOM;
    plot->display_range_g = 2.0f;
    plot->min_display_range_g = 0.5f;
    plot->max_display_range_g = 4.0f;
    plot->sample_period_s = 0.05f;
    ESP_RETURN_ON_FALSE(plot->plot_width > 0 && plot->plot_width <= IMU_PLOT_MAX_WIDTH,
                        ESP_ERR_INVALID_SIZE, "imu_plot", "plot width out of range");
    ESP_RETURN_ON_FALSE(plot->plot_height > 0, ESP_ERR_INVALID_SIZE, "imu_plot", "plot height out of range");

    plot->frame = esp_lcd_i80_alloc_draw_buffer(io, (size_t)plot->screen_width * plot->screen_height * sizeof(uint16_t), MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(plot->frame != NULL, ESP_ERR_NO_MEM, "imu_plot", "alloc frame failed");

    for (int i = 0; i < plot->plot_width; i++) {
        plot->x_samples_g[i] = 0.0f;
        plot->y_samples_g[i] = 0.0f;
        plot->z_samples_g[i] = 0.0f;
    }
    redraw_plot(plot);
    return flush_plot_frame(plot);
}

esp_err_t imu_plot_push(imu_plot_t *plot, float x_g, float y_g, float z_g)
{
    ESP_RETURN_ON_FALSE(plot != NULL && plot->frame != NULL, ESP_ERR_INVALID_STATE, "imu_plot", "plot not initialized");

    memmove(plot->x_samples_g, plot->x_samples_g + 1, (size_t)(plot->plot_width - 1) * sizeof(plot->x_samples_g[0]));
    memmove(plot->y_samples_g, plot->y_samples_g + 1, (size_t)(plot->plot_width - 1) * sizeof(plot->y_samples_g[0]));
    memmove(plot->z_samples_g, plot->z_samples_g + 1, (size_t)(plot->plot_width - 1) * sizeof(plot->z_samples_g[0]));

    plot->x_samples_g[plot->plot_width - 1] = x_g;
    plot->y_samples_g[plot->plot_width - 1] = y_g;
    plot->z_samples_g[plot->plot_width - 1] = z_g;

    update_display_range(plot);
    redraw_plot(plot);
    return flush_plot_frame(plot);
}
