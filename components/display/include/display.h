#ifndef DISPLAY_H
#define DISPLAY_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "u8g2.h"

// Forward declaration for temp_history
#include "temp_history.h"

// U8g2 fonts
#define u8g2_font_ncenB08_tr u8g2_font_ncenB08_tr
#define u8g2_font_6x10_tf u8g2_font_6x10_tf

// ============================================================================
// DISPLAY API
// ============================================================================

/**
 * @brief Initialize display (128x64 OLED via I2C)
 *
 * Initializes U8g2 library and SSD1306 display controller.
 * Shows splash screen during initialization.
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t display_init(void);

/**
 * @brief Clear display buffer
 *
 * Clears internal buffer. Call display_update() to show changes.
 */
void display_clear(void);

/**
 * @brief Update display with buffer contents
 *
 * Sends buffer to physical display.
 */
void display_update(void);

/**
 * @brief Draw text at position
 *
 * @param x X coordinate (pixels)
 * @param y Y coordinate (pixels, baseline)
 * @param text Null-terminated string
 */
void display_draw_text(uint8_t x, uint8_t y, const char *text);

/**
 * @brief Draw formatted text at position
 *
 * Printf-style text drawing.
 *
 * @param x X coordinate
 * @param y Y coordinate
 * @param format Printf format string
 * @param ... Format arguments
 */
void display_draw_text_f(uint8_t x, uint8_t y, const char *format, ...);

/**
 * @brief Draw line
 *
 * @param x1 Start X
 * @param y1 Start Y
 * @param x2 End X
 * @param y2 End Y
 */
void display_draw_line(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2);

/**
 * @brief Draw filled box
 *
 * @param x X position
 * @param y Y position
 * @param w Width
 * @param h Height
 */
void display_draw_box(uint8_t x, uint8_t y, uint8_t w, uint8_t h);

/**
 * @brief Draw box outline (frame)
 *
 * @param x X position
 * @param y Y position
 * @param w Width
 * @param h Height
 */
void display_draw_frame(uint8_t x, uint8_t y, uint8_t w, uint8_t h);

/**
 * @brief Draw single pixel
 *
 * @param x X coordinate
 * @param y Y coordinate
 */
void display_draw_pixel(uint8_t x, uint8_t y);

/**
 * @brief Set drawing color
 *
 * @param color 0 = clear (black), 1 = set (white)
 */
void display_set_draw_color(uint8_t color);

/**
 * @brief Set current font
 *
 * Uses U8g2 font pointers (e.g., u8g2_font_ncenB08_tr)
 *
 * @param font Pointer to U8g2 font
 */
void display_set_font(const uint8_t *font);

/**
 * @brief Draw simple temperature graph
 *
 * Draws array of temperature values as line graph.
 *
 * @param x Graph X position
 * @param y Graph Y position
 * @param width Graph width
 * @param height Graph height
 * @param data Temperature data array
 * @param data_count Number of data points
 * @param min_temp Minimum temperature (bottom of graph)
 * @param max_temp Maximum temperature (top of graph)
 */
void display_draw_temp_graph(uint8_t x, uint8_t y, uint8_t width, uint8_t height,
                              const float *data, uint16_t data_count,
                              float min_temp, float max_temp);

/**
 * @brief Draw profile temperature graph
 *
 * Draws temperature history with setpoint overlay.
 * Shows actual temps (solid) and setpoint (dashed).
 *
 * @param x Graph X position
 * @param y Graph Y position
 * @param width Graph width
 * @param height Graph height
 * @param history Temperature history structure
 * @param min_temp Minimum temperature
 * @param max_temp Maximum temperature
 */
void display_draw_profile_graph(uint8_t x, uint8_t y, uint8_t width, uint8_t height,
                                 const temp_history_t *history,
                                 float min_temp, float max_temp);

/**
 * @brief Draw progress bar
 *
 * @param x Bar X position
 * @param y Bar Y position
 * @param width Bar width
 * @param height Bar height
 * @param percent Progress percentage (0-100)
 */
void display_draw_progress_bar(uint8_t x, uint8_t y, uint8_t width, uint8_t height,
                                uint8_t percent);

/**
 * @brief Get display width
 *
 * @return Display width in pixels (128)
 */
uint8_t display_get_width(void);

/**
 * @brief Get display height
 *
 * @return Display height in pixels (64)
 */
uint8_t display_get_height(void);

/**
 * @brief Deinitialize display
 *
 * Clears and powers off display.
 */
void display_deinit(void);

// ============================================================================
// USAGE EXAMPLES
// ============================================================================

/*
Example 1: Simple text display
-------------------------------
display_clear();
display_set_font(u8g2_font_ncenB08_tr);
display_draw_text(0, 10, "Hello World");
display_draw_text_f(0, 25, "Temp: %.1fC", temperature);
display_update();


Example 2: Menu rendering
--------------------------
display_clear();
display_set_font(u8g2_font_6x10_tf);

for (int i = 0; i < menu_items; i++) {
    uint8_t y = 15 + (i * 10);
    
    if (i == selected) {
        display_draw_text(5, y, ">");
    }
    
    display_draw_text(15, y, menu_text[i]);
}

display_update();


Example 3: Temperature graph
-----------------------------
float temps[100];
// ... fill temps array ...

display_clear();
display_draw_temp_graph(0, 10, 128, 40, temps, 100, 0.0f, 250.0f);
display_draw_text_f(0, 60, "Current: %.1fC", temps[99]);
display_update();


Example 4: Profile graph with history
--------------------------------------
display_clear();

// Draw title
display_set_font(u8g2_font_6x10_tf);
display_draw_text(0, 8, "Profile: Lead-Free");

// Draw graph with setpoint overlay
display_draw_profile_graph(0, 10, 128, 38, &temp_history, 25.0f, 250.0f);

// Draw status
display_draw_text_f(0, 58, "SP:%.0f F:%.0f R:%.0f",
                    setpoint, front_temp, rear_temp);

display_update();


Example 5: Progress bar
------------------------
display_clear();
display_draw_text(0, 10, "Heating...");
display_draw_progress_bar(10, 20, 108, 8, progress_percent);
display_draw_text_f(40, 40, "%d%%", progress_percent);
display_update();
*/

#endif // DISPLAY_H
