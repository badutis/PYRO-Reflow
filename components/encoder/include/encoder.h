#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// ============================================================================
// ENCODER EVENTS
// ============================================================================

typedef enum {
    ENCODER_EVENT_CW = 0,           // Clockwise rotation
    ENCODER_EVENT_CCW,              // Counter-clockwise rotation
    ENCODER_EVENT_BUTTON_PRESS,     // Button pressed
    ENCODER_EVENT_BUTTON_RELEASE,   // Button released
    ENCODER_EVENT_BUTTON_CLICK,     // Short click (press + release)
    ENCODER_EVENT_BUTTON_LONG,      // Long press (held)
} encoder_event_t;

typedef struct {
    encoder_event_t event;
    int32_t position;               // Current encoder position
    uint32_t timestamp_ms;          // Event timestamp
} encoder_event_data_t;

// ============================================================================
// ENCODER CONFIGURATION
// ============================================================================

typedef struct {
    // GPIO pins
    gpio_num_t pin_a;               // Encoder A signal (must be input-only capable)
    gpio_num_t pin_b;               // Encoder B signal (must be input-only capable)
    gpio_num_t pin_button;          // Button pin (must be input-only capable)
    
    // Timing
    uint32_t debounce_ms;           // Button debounce time (ms)
    uint32_t long_press_ms;         // Long press threshold (ms)
    uint32_t rotation_debounce_us;  // Rotation debounce time (microseconds)
    
    // Event queue
    QueueHandle_t event_queue;      // Queue to send events to (required)
    
} encoder_config_t;

// Default configuration macro (uses reflow_config.h values)
#define ENCODER_CONFIG_DEFAULT(queue) { \
    .pin_a = REFLOW_ENCODER_A_PIN, \
    .pin_b = REFLOW_ENCODER_B_PIN, \
    .pin_button = REFLOW_ENCODER_BTN_PIN, \
    .debounce_ms = REFLOW_ENCODER_DEBOUNCE_MS, \
    .long_press_ms = REFLOW_ENCODER_LONG_PRESS_MS, \
    .rotation_debounce_us = REFLOW_ENCODER_ROTATION_DEBOUNCE_US, \
    .event_queue = queue \
}

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Initialize rotary encoder with button
 *
 * @param config Encoder configuration
 * @return ESP_OK or error code
 */
esp_err_t encoder_init(const encoder_config_t *config);

/**
 * @brief Get current encoder position
 *
 * @return Current position (can be negative)
 */
int32_t encoder_get_position(void);

/**
 * @brief Set encoder position
 *
 * @param position New position value
 */
void encoder_set_position(int32_t position);

/**
 * @brief Set encoder position bounds
 *
 * Position will be clamped to [min, max]
 *
 * @param min Minimum position
 * @param max Maximum position
 */
void encoder_set_bounds(int32_t min, int32_t max);

/**
 * @brief Enable/disable position wrapping
 *
 * When wrap is enabled, position wraps from max to min and vice versa.
 *
 * @param enable true = enable wrap, false = clamp to bounds
 */
void encoder_set_wrap(bool enable);

/**
 * @brief Reset encoder position to zero
 */
void encoder_reset(void);

/**
 * @brief Get encoder statistics
 *
 * @param cw_count Pointer to store CW rotation count
 * @param ccw_count Pointer to store CCW rotation count
 * @param click_count Pointer to store button click count
 */
void encoder_get_stats(uint32_t *cw_count, uint32_t *ccw_count, uint32_t *click_count);

/**
 * @brief Reset encoder statistics
 */
void encoder_reset_stats(void);

/**
 * @brief Check if button is currently pressed
 *
 * @return true if button is pressed
 */
bool encoder_button_is_pressed(void);

/**
 * @brief Deinitialize encoder
 */
void encoder_deinit(void);

#endif // ENCODER_H
