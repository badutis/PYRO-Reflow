#ifndef COOLING_H
#define COOLING_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"

// ============================================================================
// COOLING FAN MODES
// ============================================================================

typedef enum {
    COOLING_MODE_OFF = 0,       // Fan completely off
    COOLING_MODE_LOW,           // Low speed (during profile)
    COOLING_MODE_HIGH,          // High speed (emergency or post-profile)
    COOLING_MODE_AUTO,          // Automatic speed based on temperature
} cooling_mode_t;

// ============================================================================
// COOLING FAN CONFIGURATION
// ============================================================================

typedef struct {
    gpio_num_t pin;             // GPIO pin for PWM output
    uint8_t pwm_channel;        // LEDC channel
    uint16_t max_duty;          // Maximum duty cycle (0-4095 for 12-bit)
    
    // Auto mode thresholds
    float auto_low_temp;        // Temp below which fan turns off
    float auto_high_temp;       // Temp above which fan goes full speed
} cooling_config_t;

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Initialize cooling fan
 *
 * Sets up PWM output for cooling fan control.
 *
 * @param config Cooling configuration (NULL = use defaults from reflow_config.h)
 * @return ESP_OK or error code
 */
esp_err_t cooling_init(const cooling_config_t *config);

/**
 * @brief Set cooling fan mode
 *
 * @param mode Cooling mode
 * @return ESP_OK or error code
 */
esp_err_t cooling_set_mode(cooling_mode_t mode);

/**
 * @brief Get current cooling mode
 *
 * @return Current mode
 */
cooling_mode_t cooling_get_mode(void);

/**
 * @brief Set manual fan speed (duty cycle)
 *
 * Only works in COOLING_MODE_OFF (manual control).
 *
 * @param duty Duty cycle (0-4095 for 12-bit PWM)
 * @return ESP_OK or error code
 */
esp_err_t cooling_set_speed(uint16_t duty);

/**
 * @brief Get current fan speed
 *
 * @return Current duty cycle (0-4095)
 */
uint16_t cooling_get_speed(void);

/**
 * @brief Auto-adjust fan speed based on temperature
 *
 * Should be called periodically when in COOLING_MODE_AUTO.
 *
 * @param current_temp Current temperature in °C
 */
void cooling_auto_adjust(float current_temp);

/**
 * @brief Turn fan off (convenience function)
 */
void cooling_fan_off(void);

/**
 * @brief Turn fan to low speed (convenience function)
 */
void cooling_fan_low(void);

/**
 * @brief Turn fan to high speed (convenience function)
 */
void cooling_fan_high(void);

/**
 * @brief Turn fan to maximum speed (convenience function)
 */
void cooling_fan_max(void);

/**
 * @brief Check if fan is running
 *
 * @return true if fan duty > 0
 */
bool cooling_is_running(void);

/**
 * @brief Deinitialize cooling fan
 */
void cooling_deinit(void);

#endif // COOLING_H
