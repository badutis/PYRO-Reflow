#ifndef BUZZER_H
#define BUZZER_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

// ============================================================================
// BUZZER TONES (frequencies in Hz)
// ============================================================================

typedef enum {
    BUZZER_TONE_SILENT = 0,
    BUZZER_TONE_LOW = 200,
    BUZZER_TONE_MEDIUM = 600,
    BUZZER_TONE_HIGH = 1200,
    BUZZER_TONE_SUCCESS = 800,
    BUZZER_TONE_ERROR = 400,
    BUZZER_TONE_WARNING = 500,
    BUZZER_TONE_BEEP = 1000,
} buzzer_tone_freq_t;

// ============================================================================
// BUZZER PATTERNS
// ============================================================================

typedef enum {
    BUZZER_PATTERN_BEEP = 0,        // Single short beep
    BUZZER_PATTERN_DOUBLE_BEEP,     // Two short beeps
    BUZZER_PATTERN_TRIPLE_BEEP,     // Three short beeps
    BUZZER_PATTERN_SUCCESS,         // Rising tone (medium->high)
    BUZZER_PATTERN_ERROR,           // Falling tone repeated
    BUZZER_PATTERN_WARNING,         // Alternating tones
    BUZZER_PATTERN_COMPLETE,        // Profile complete melody
    BUZZER_PATTERN_EMERGENCY,       // Loud pulsing alarm
    BUZZER_PATTERN_TICK,            // Very short tick (encoder feedback)
} buzzer_pattern_t;

// ============================================================================
// BUZZER CONFIGURATION
// ============================================================================

typedef struct {
    gpio_num_t pin;                 // GPIO pin for PWM output
    uint8_t pwm_channel;            // LEDC channel
    ledc_timer_t pwm_timer;         // LEDC timer
    uint32_t default_volume;        // Default volume (0-100%)
    uint16_t max_duty;              // Maximum duty cycle (0-1023 for 10-bit)
} buzzer_config_t;

// Default configuration macro (uses reflow_config.h values)
#define BUZZER_CONFIG_DEFAULT() { \
    .pin = REFLOW_BUZZER_PIN, \
    .pwm_channel = REFLOW_BUZZER_PWM_CHANNEL, \
    .pwm_timer = REFLOW_BUZZER_PWM_TIMER, \
    .default_volume = REFLOW_BUZZER_DEFAULT_VOLUME, \
    .max_duty = REFLOW_BUZZER_MAX_DUTY \
}

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Initialize buzzer
 *
 * @param config Buzzer configuration (NULL = use defaults from reflow_config.h)
 * @return ESP_OK or error code
 */
esp_err_t buzzer_init(const buzzer_config_t *config);

/**
 * @brief Play tone at specific frequency
 *
 * Uses current volume setting.
 *
 * @param freq Frequency in Hz (0 = off)
 * @param duration_ms Duration in milliseconds (0 = continuous)
 * @return ESP_OK or error code
 */
esp_err_t buzzer_tone(uint32_t freq, uint32_t duration_ms);

/**
 * @brief Play tone with specific duty cycle
 *
 * Overrides volume setting for this tone.
 *
 * @param freq Frequency in Hz
 * @param duty Duty cycle (0-1023 for 10-bit)
 * @param duration_ms Duration
 * @return ESP_OK or error code
 */
esp_err_t buzzer_tone_duty(uint32_t freq, uint32_t duty, uint32_t duration_ms);

/**
 * @brief Play predefined pattern
 *
 * @param pattern Pattern to play
 * @return ESP_OK or error code
 */
esp_err_t buzzer_play_pattern(buzzer_pattern_t pattern);

/**
 * @brief Single beep (convenience function)
 *
 * @param duration_ms Beep duration
 * @return ESP_OK or error code
 */
esp_err_t buzzer_beep(uint32_t duration_ms);

/**
 * @brief Very short tick sound (for UI feedback)
 *
 * @return ESP_OK or error code
 */
esp_err_t buzzer_tick(void);

/**
 * @brief Stop buzzer immediately
 */
void buzzer_stop(void);

/**
 * @brief Check if buzzer is currently playing
 *
 * @return true if playing
 */
bool buzzer_is_playing(void);

/**
 * @brief Set volume (0-100%)
 *
 * @param volume Volume percentage
 * @return ESP_OK or error code
 */
esp_err_t buzzer_set_volume(uint8_t volume);

/**
 * @brief Get current volume
 *
 * @return Volume percentage (0-100)
 */
uint8_t buzzer_get_volume(void);

/**
 * @brief Enable/disable buzzer
 *
 * When disabled, all sounds are muted.
 *
 * @param enable true = enable, false = mute all sounds
 */
void buzzer_enable(bool enable);

/**
 * @brief Check if buzzer is enabled
 *
 * @return true if enabled
 */
bool buzzer_is_enabled(void);

/**
 * @brief Deinitialize buzzer
 */
void buzzer_deinit(void);

#endif // BUZZER_H
