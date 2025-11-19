#ifndef LED_CONTROL_H
#define LED_CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

// ============================================================================
// LED CONFIGURATION
// ============================================================================

#define LED_STRIP_NUM_LEDS      6       // One LED per hotplate
#define LED_BRIGHTNESS          64      // 0-255 (25% brightness to save power)

// ============================================================================
// LED COLOR DEFINITIONS (RGB)
// ============================================================================

typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} led_rgb_t;

// Predefined colors (adjusted for brightness)
#define LED_COLOR_OFF        ((led_rgb_t){0,   0,   0})
#define LED_COLOR_BLUE       ((led_rgb_t){0,   0,   64})   // Cool < 50°C
#define LED_COLOR_CYAN       ((led_rgb_t){0,   64,  64})   // Warm 50-100°C
#define LED_COLOR_GREEN      ((led_rgb_t){0,   64,  0})    // Hot 100-150°C
#define LED_COLOR_YELLOW     ((led_rgb_t){64,  64,  0})    // Very Hot 150-180°C
#define LED_COLOR_RED        ((led_rgb_t){64,  0,   0})    // Critical > 180°C
#define LED_COLOR_PURPLE     ((led_rgb_t){32,  0,   32})   // Error/Sensor fault
#define LED_COLOR_WHITE      ((led_rgb_t){32,  32,  32})   // Idle/Standby

// ============================================================================
// LED STATES
// ============================================================================

typedef enum {
    LED_STATE_OFF = 0,          // LED off
    LED_STATE_IDLE,             // White (standby)
    LED_STATE_COOL,             // Blue (< 50°C)
    LED_STATE_WARM,             // Cyan (50-100°C)
    LED_STATE_HOT,              // Green (100-150°C)
    LED_STATE_VERY_HOT,         // Yellow (150-180°C)
    LED_STATE_CRITICAL,         // Red (> 180°C)
    LED_STATE_ERROR,            // Purple (sensor error)
    LED_STATE_FLASH_RED,        // Flashing red (emergency)
    LED_STATE_FLASH_PURPLE      // Flashing purple (error)
} led_state_t;

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Initialize LED control system with WS2812B RGB LED strip
 *
 * Configures RMT peripheral for WS2812B timing and initializes
 * LED strip with 6 LEDs (one per hotplate).
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t led_init(void);

/**
 * @brief Deinitialize LED control system
 *
 * Turns off all LEDs and releases resources.
 *
 * @return ESP_OK on success
 */
esp_err_t led_deinit(void);

/**
 * @brief Update LED based on temperature
 *
 * Automatically determines appropriate LED color based on temperature:
 * - < 50°C:     Blue (cool)
 * - 50-100°C:   Cyan (warm)
 * - 100-150°C:  Green (hot)
 * - 150-180°C:  Yellow (very hot)
 * - > 180°C:    Red (critical)
 *
 * @param plate_id Hotplate ID (0-5 for HP1-HP6)
 * @param temperature Current temperature in °C
 */
void led_update_temperature(uint8_t plate_id, float temperature);

/**
 * @brief Set LED to specific state
 *
 * Manually sets LED to predefined state.
 *
 * @param plate_id Hotplate ID (0-5 for HP1-HP6)
 * @param state Desired LED state
 */
void led_set_state(uint8_t plate_id, led_state_t state);

/**
 * @brief Set LED to custom RGB color
 *
 * Low-level function to set LED to any RGB color.
 *
 * @param plate_id Hotplate ID (0-5 for HP1-HP6)
 * @param color RGB color struct
 */
void led_set_color(uint8_t plate_id, led_rgb_t color);

/**
 * @brief Set all LEDs to same state
 *
 * Convenience function to set all LEDs at once.
 *
 * @param state Desired LED state for all LEDs
 */
void led_set_all(led_state_t state);

/**
 * @brief Turn off all LEDs
 *
 * Convenience function to turn off entire strip.
 */
void led_all_off(void);

/**
 * @brief Update flashing LEDs
 *
 * Should be called periodically (e.g. 100ms) to update flashing states.
 * This is automatically called by the temperature task in main.c.
 */
void led_update_flash(void);

/**
 * @brief Get current LED state
 *
 * @param plate_id Hotplate ID (0-5)
 * @return Current LED state
 */
led_state_t led_get_state(uint8_t plate_id);

/**
 * @brief Run LED test pattern
 *
 * Cycles through all colors to verify LED functionality.
 * Useful during startup or diagnostics.
 *
 * @param duration_ms Duration of each color in ms
 * @return ESP_OK on success
 */
esp_err_t led_test_pattern(uint32_t duration_ms);

// ============================================================================
// TEMPERATURE THRESHOLDS (override these in reflow_config.h if needed)
// ============================================================================

#ifndef LED_TEMP_COOL
#define LED_TEMP_COOL       50.0f       // Below = Blue
#endif

#ifndef LED_TEMP_WARM
#define LED_TEMP_WARM       100.0f      // 50-100 = Cyan
#endif

#ifndef LED_TEMP_HOT
#define LED_TEMP_HOT        150.0f      // 100-150 = Green
#endif

#ifndef LED_TEMP_VERY_HOT
#define LED_TEMP_VERY_HOT   180.0f      // 150-180 = Yellow
#endif

#ifndef LED_TEMP_CRITICAL
#define LED_TEMP_CRITICAL   200.0f      // >180 = Red, >200 = Flash
#endif

#endif // LED_CONTROL_H
