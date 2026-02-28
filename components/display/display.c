#include "display.h"
#include "reflow_config.h"
#include "temp_history.h"
#include "esp_log.h"
#include "u8g2.h"
#include "u8g2_esp32_hal.h"

#include <string.h>
#include <stdio.h>
#include <stdarg.h>

static const char *TAG = "DISPLAY";

// ============================================================================
// INTERNAL STATE
// ============================================================================

static u8g2_t u8g2;
static bool initialized = false;

// ============================================================================
// PUBLIC API IMPLEMENTATION
// ============================================================================

esp_err_t display_init(void) {
    if (initialized) {
        ESP_LOGW(TAG, "Already initialized");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Initializing display (%dx%d OLED)...",
             REFLOW_DISPLAY_WIDTH, REFLOW_DISPLAY_HEIGHT);
    
    // Initialize U8g2 HAL for ESP32 with config values
    u8g2_esp32_hal_t u8g2_hal = U8G2_ESP32_HAL_DEFAULT;
    u8g2_hal.sda = REFLOW_I2C_SDA;      // From config
    u8g2_hal.scl = REFLOW_I2C_SCL;      // From config
    u8g2_esp32_hal_init(u8g2_hal);
    
    ESP_LOGI(TAG, "I2C: SDA=%d, SCL=%d, Addr=0x%02X",
             REFLOW_I2C_SDA, REFLOW_I2C_SCL, REFLOW_DISPLAY_I2C_ADDR);
    
    // Initialize U8g2 for SSD1306 128x64 I2C
    u8g2_Setup_ssd1309_i2c_128x64_noname0_f(
        &u8g2,
        U8G2_R0,  // No rotation
        u8g2_esp32_i2c_byte_cb,
        u8g2_esp32_gpio_and_delay_cb
    );
    
    // Set I2C address from config (7-bit shifted to 8-bit)
    u8x8_SetI2CAddress(&u8g2.u8x8, REFLOW_DISPLAY_I2C_ADDR << 1);
    
    // Initialize display
    u8g2_InitDisplay(&u8g2);
    u8g2_SetPowerSave(&u8g2, 0);  // Wake up display
    
    // Clear and show splash screen
    u8g2_ClearBuffer(&u8g2);
    u8g2_SetFont(&u8g2, u8g2_font_ncenB08_tr);
    u8g2_DrawStr(&u8g2, 10, 15, "Reflow Controller");
    
    char version_str[32];
    snprintf(version_str, sizeof(version_str), "v%d.%d",
             REFLOW_HW_VERSION_MAJOR, REFLOW_HW_VERSION_MINOR);
    u8g2_DrawStr(&u8g2, 35, 30, version_str);
    
    u8g2_DrawStr(&u8g2, 25, 50, "Initializing...");
    u8g2_SendBuffer(&u8g2);
    
    initialized = true;
    
    ESP_LOGI(TAG, "Display initialized successfully");
    
    return ESP_OK;
}

void display_clear(void) {
    if (!initialized) return;
    u8g2_ClearBuffer(&u8g2);
}

void display_update(void) {
    if (!initialized) return;
    u8g2_SendBuffer(&u8g2);
}

void display_draw_text(uint8_t x, uint8_t y, const char *text) {
    if (!initialized || text == NULL) return;
    u8g2_DrawStr(&u8g2, x, y, text);
}

void display_draw_text_f(uint8_t x, uint8_t y, const char *format, ...) {
    if (!initialized || format == NULL) return;
    
    char buffer[64];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    
    u8g2_DrawStr(&u8g2, x, y, buffer);
}

void display_draw_line(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2) {
    if (!initialized) return;
    u8g2_DrawLine(&u8g2, x1, y1, x2, y2);
}

void display_draw_box(uint8_t x, uint8_t y, uint8_t w, uint8_t h) {
    if (!initialized) return;
    u8g2_DrawBox(&u8g2, x, y, w, h);
}

void display_draw_frame(uint8_t x, uint8_t y, uint8_t w, uint8_t h) {
    if (!initialized) return;
    u8g2_DrawFrame(&u8g2, x, y, w, h);
}

void display_draw_pixel(uint8_t x, uint8_t y) {
    if (!initialized) return;
    u8g2_DrawPixel(&u8g2, x, y);
}

void display_set_draw_color(uint8_t color) {
    if (!initialized) return;
    u8g2_SetDrawColor(&u8g2, color);
}

void display_set_font(const uint8_t *font) {
    if (!initialized) return;
    u8g2_SetFont(&u8g2, font);
}

void display_draw_temp_graph(uint8_t x, uint8_t y, uint8_t width, uint8_t height,
                              const float *data, uint16_t data_count,
                              float min_temp, float max_temp) {
    if (!initialized || data == NULL || data_count == 0) return;
    
    // Draw frame
    display_draw_frame(x, y, width, height);
    
    // Scale factor
    float temp_range = max_temp - min_temp;
    if (temp_range <= 0) return;
    
    // Calculate step size (how many data points per pixel)
    float step = (float)data_count / (float)width;
    
    // Draw data as lines between points
    uint8_t prev_x = 0;
    uint8_t prev_y = 0;
    bool first_point = true;
    
    for (uint16_t px = 0; px < width && px < data_count; px++) {
        // Get data index for this pixel
        uint16_t data_idx = (uint16_t)(px * step);
        if (data_idx >= data_count) data_idx = data_count - 1;
        
        float temp = data[data_idx];
        
        // Clamp to range
        if (temp < min_temp) temp = min_temp;
        if (temp > max_temp) temp = max_temp;
        
        // Calculate Y position (inverted - higher temp = lower Y)
        uint8_t py = y + height - 2 - (uint8_t)(((temp - min_temp) / temp_range) * (height - 3));
        
        if (first_point) {
            // First point - just draw pixel
            display_draw_pixel(x + px + 1, py);
            first_point = false;
        } else {
            // Draw line from previous point
            display_draw_line(x + prev_x + 1, prev_y, x + px + 1, py);
        }
        
        prev_x = px;
        prev_y = py;
    }
}

void display_draw_profile_graph(uint8_t x, uint8_t y, uint8_t width, uint8_t height,
                                 const temp_history_t *history,
                                 float min_temp, float max_temp) {
    if (!initialized || history == NULL) return;
    
    uint16_t point_count = temp_history_get_count(history);
    if (point_count == 0) return;
    
    // Draw frame
    display_draw_frame(x, y, width, height);
    
    // Scale factor
    float temp_range = max_temp - min_temp;
    if (temp_range <= 0) return;
    
    // Calculate how many points to skip per pixel
    float points_per_pixel = (float)point_count / (float)width;
    
    // Helper macro to convert temp to Y coordinate
    #define TEMP_TO_Y(temp_val) (y + height - 2 - (uint8_t)(((temp_val < min_temp ? min_temp : (temp_val > max_temp ? max_temp : temp_val)) - min_temp) / temp_range * (height - 3)))
    
    // ========================================
    // 1. Draw SETPOINT line (dashed)
    // ========================================
    display_set_draw_color(1);
    uint8_t prev_x_sp = 0;
    uint8_t prev_y_sp = 0;
    bool first_sp = true;
    
    for (uint16_t px = 0; px < width; px++) {
        uint16_t point_idx = (uint16_t)(px * points_per_pixel);
        if (point_idx >= point_count) point_idx = point_count - 1;
        
        float setpoint = temp_history_get_setpoint(history, point_idx);
        uint8_t py = TEMP_TO_Y(setpoint);
        
        if (first_sp) {
            display_draw_pixel(x + px + 1, py);
            first_sp = false;
        } else {
            // Dashed line for setpoint (every other segment)
            if ((px / 2) % 2 == 0) {
                display_draw_line(x + prev_x_sp + 1, prev_y_sp, x + px + 1, py);
            }
        }
        
        prev_x_sp = px;
        prev_y_sp = py;
    }
    
    // ========================================
    // 2. Draw TEMPERATURE lines (solid)
    // ========================================
    
    // Use REFLOW_MAX_PLATES instead of TEMP_HISTORY_SENSORS
    for (uint8_t sensor = 0; sensor < REFLOW_MAX_PLATES; sensor++) {
        display_set_draw_color(1);
        
        uint8_t prev_x_t = 0;
        uint8_t prev_y_t = 0;
        bool first_t = true;
        
        for (uint16_t px = 0; px < width; px++) {
            uint16_t point_idx = (uint16_t)(px * points_per_pixel);
            if (point_idx >= point_count) point_idx = point_count - 1;
            
            float temp = temp_history_get_temp(history, sensor, point_idx);
            uint8_t py = TEMP_TO_Y(temp);
            
            if (first_t) {
                display_draw_pixel(x + px + 1, py);
                first_t = false;
            } else {
                display_draw_line(x + prev_x_t + 1, prev_y_t, x + px + 1, py);
            }
            
            prev_x_t = px;
            prev_y_t = py;
        }
    }
    
    display_set_draw_color(1);  // Reset
    
    #undef TEMP_TO_Y
}

void display_draw_progress_bar(uint8_t x, uint8_t y, uint8_t width, uint8_t height,
                                uint8_t percent) {
    if (!initialized) return;
    
    if (percent > 100) percent = 100;
    
    // Draw frame
    display_draw_frame(x, y, width, height);
    
    // Draw filled part
    uint8_t fill_width = ((width - 2) * percent) / 100;
    if (fill_width > 0) {
        display_draw_box(x + 1, y + 1, fill_width, height - 2);
    }
}

uint8_t display_get_width(void) {
    return REFLOW_DISPLAY_WIDTH;  // From config
}

uint8_t display_get_height(void) {
    return REFLOW_DISPLAY_HEIGHT;  // From config
}

void display_deinit(void) {
    if (!initialized) return;
    
    ESP_LOGI(TAG, "Deinitializing display");
    
    // Clear display
    u8g2_ClearBuffer(&u8g2);
    u8g2_SendBuffer(&u8g2);
    
    // Power off
    u8g2_SetPowerSave(&u8g2, 1);
    
    initialized = false;
}
