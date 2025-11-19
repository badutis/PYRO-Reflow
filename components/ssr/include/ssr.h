#ifndef SSR_H
#define SSR_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"

// ============================================================================
// SSR IDENTIFIERS
// ============================================================================

// SSR ID type - now supports up to REFLOW_MAX_PLATES SSRs
typedef uint8_t ssr_id_t;

// Legacy names for compatibility (optional)
#define SSR_FRONT 0
#define SSR_REAR  1

// Maximum number of SSRs supported
#define SSR_MAX_COUNT 6

// ============================================================================
// SSR STATES
// ============================================================================

typedef enum {
    SSR_STATE_UNINITIALIZED = 0,    // Not initialized
    SSR_STATE_OFF,                  // Forced off
    SSR_STATE_IDLE,                 // Initialized but output = 0
    SSR_STATE_RAMPING_UP,           // Ramping up to target
    SSR_STATE_ACTIVE,               // At target output > 0
    SSR_STATE_RAMPING_DOWN,         // Ramping down to target
    SSR_STATE_EMERGENCY_OFF,        // Emergency shutdown
    SSR_STATE_ERROR                 // Error state
} ssr_state_t;

// ============================================================================
// SSR CONFIGURATION
// ============================================================================

typedef struct {
    gpio_num_t gpio_pin;            // GPIO pin for PWM output
    uint8_t pwm_channel;            // LEDC channel number
    const char *name;               // Display name (e.g., "Front", "Rear")
    
    uint16_t max_output;            // Maximum allowed PWM value (safety limit)
    bool enable_ramping;            // Enable soft start/stop ramping
    uint16_t ramp_step;             // PWM increment per ramp interval
} ssr_config_t;

// ============================================================================
// SSR STATISTICS
// ============================================================================

typedef struct {
    ssr_state_t state;              // Current state
    uint16_t current_output;        // Current PWM output (0-4095)
    uint16_t target_output;         // Target PWM output
    float duty_percent;             // Duty cycle percentage (0-100%)
    
    uint32_t total_on_time_ms;      // Total time SSR was ON (milliseconds)
    uint32_t cycle_count;           // Number of ON cycles
    uint32_t last_change_ms;        // Timestamp of last state change
    
    bool is_active;                 // True if currently outputting power
} ssr_stats_t;

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Initialize SSR driver
 *
 * Configures PWM timer and channels for all SSRs.
 * Uses configuration from reflow_config.h.
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t ssr_init(void);

/**
 * @brief Set SSR output (raw PWM value)
 *
 * Sets target output. If ramping is enabled, output will gradually
 * change to target. Otherwise, output changes immediately.
 *
 * Output is automatically clamped to max_output.
 *
 * @param ssr_id SSR identifier (SSR_FRONT or SSR_REAR)
 * @param output PWM value (0-4095 for 12-bit)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t ssr_set_output(ssr_id_t ssr_id, uint16_t output);

/**
 * @brief Set SSR output (percentage)
 *
 * Convenience function to set output as percentage (0-100%).
 * Internally converts to raw PWM value.
 *
 * @param ssr_id SSR identifier
 * @param percent Duty cycle percentage (0.0 - 100.0)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t ssr_set_output_percent(ssr_id_t ssr_id, float percent);

/**
 * @brief Get current SSR output
 *
 * Returns the actual current output (not target).
 * If ramping, this may differ from the target.
 *
 * @param ssr_id SSR identifier
 * @return Current PWM output value (0-4095)
 */
uint16_t ssr_get_output(ssr_id_t ssr_id);

/**
 * @brief Get current duty cycle as percentage
 *
 * @param ssr_id SSR identifier
 * @return Duty cycle percentage (0.0 - 100.0)
 */
float ssr_get_duty_percent(ssr_id_t ssr_id);

/**
 * @brief Get current SSR state
 *
 * @param ssr_id SSR identifier
 * @return Current state (SSR_STATE_*)
 */
ssr_state_t ssr_get_state(ssr_id_t ssr_id);

/**
 * @brief Get SSR statistics
 *
 * Retrieves comprehensive statistics for the SSR including
 * state, output, duty cycle, uptime, and cycle count.
 *
 * @param ssr_id SSR identifier
 * @param stats Pointer to stats structure to fill
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t ssr_get_stats(ssr_id_t ssr_id, ssr_stats_t *stats);

/**
 * @brief Reset SSR statistics
 *
 * Resets total_on_time_ms and cycle_count to zero.
 * Does not affect current output or state.
 *
 * @param ssr_id SSR identifier
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t ssr_reset_stats(ssr_id_t ssr_id);

/**
 * @brief Check if SSR is active
 *
 * @param ssr_id SSR identifier
 * @return true if SSR is outputting power (output > 0)
 */
bool ssr_is_active(ssr_id_t ssr_id);

/**
 * @brief Enable or disable output ramping
 *
 * When enabled, output changes gradually (soft start/stop).
 * When disabled, output changes immediately.
 *
 * @param ssr_id SSR identifier
 * @param enable true to enable ramping, false to disable
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t ssr_set_ramping(ssr_id_t ssr_id, bool enable);

/**
 * @brief Set ramping parameters
 *
 * Configures how quickly output ramps up/down when ramping is enabled.
 *
 * @param ssr_id SSR identifier
 * @param step_size PWM increment per ramp interval (e.g., 50)
 * @param interval_ms Time between ramp steps in milliseconds (e.g., 100)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t ssr_set_ramp_params(ssr_id_t ssr_id, uint16_t step_size,
                               uint32_t interval_ms);

/**
 * @brief Set maximum output limit
 *
 * Sets a safety limit for maximum PWM output.
 * All output commands will be clamped to this value.
 *
 * @param ssr_id SSR identifier
 * @param max_output Maximum PWM value (0-4095)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t ssr_set_max_output(ssr_id_t ssr_id, uint16_t max_output);

/**
 * @brief Force SSR off
 *
 * Immediately sets output to 0 and changes state to SSR_STATE_OFF.
 * Bypasses ramping. Use for emergency situations or shutdowns.
 *
 * @param ssr_id SSR identifier
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t ssr_force_off(ssr_id_t ssr_id);

/**
 * @brief Emergency shutdown ALL SSRs
 *
 * CRITICAL SAFETY FUNCTION
 *
 * Immediately disables all SSR outputs, bypassing normal ramping
 * and mutex protection for maximum speed. Sets all SSRs to
 * emergency stop state, rejecting further output commands.
 *
 * Can be called from any context (ISR-safe via direct hardware access).
 *
 * Use only in genuine emergency situations (thermal runaway,
 * sensor failure, etc.)
 */
void ssr_emergency_shutdown(void);

/**
 * @brief Run test pattern on SSR
 *
 * Test function that ramps SSR up to 50%, then down to 25%, then off.
 * Useful for verifying SSR operation during commissioning.
 *
 * BLOCKING CALL - takes approximately 8 seconds.
 *
 * @param ssr_id SSR identifier
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t ssr_test_pattern(ssr_id_t ssr_id);

/**
 * @brief Convert SSR state to string
 *
 * Returns human-readable string for state enum.
 * Useful for logging and debugging.
 *
 * @param state SSR state
 * @return String representation (e.g., "Active", "Ramping Up")
 */
const char* ssr_state_to_string(ssr_state_t state);

/**
 * @brief Deinitialize SSR driver
 *
 * Safely shuts down all SSRs, stops ramp task, and frees resources.
 * All SSRs are forced off before cleanup.
 */
void ssr_deinit(void);

// ============================================================================
// USAGE EXAMPLES
// ============================================================================

/*
Example 1: Basic usage
----------------------
// Initialize
ssr_init();

// Set front plate to 50% power
ssr_set_output_percent(SSR_FRONT, 50.0f);

// Check if active
if (ssr_is_active(SSR_FRONT)) {
    ESP_LOGI("SSR", "Front SSR is heating");
}

// Turn off
ssr_set_output(SSR_FRONT, 0);


Example 2: Emergency shutdown
------------------------------
void safety_monitor_task(void *pvParameters) {
    while (1) {
        float temp = read_temperature();
        
        if (temp > TEMP_MAX_CRITICAL) {
            ESP_LOGE("SAFETY", "CRITICAL TEMP!");
            ssr_emergency_shutdown();
            break;
        }
        
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}


Example 3: Statistics monitoring
---------------------------------
ssr_stats_t stats;
ssr_get_stats(SSR_FRONT, &stats);

ESP_LOGI("SSR", "Front SSR:");
ESP_LOGI("SSR", "  State: %s", ssr_state_to_string(stats.state));
ESP_LOGI("SSR", "  Output: %d (%.1f%%)", stats.current_output, stats.duty_percent);
ESP_LOGI("SSR", "  On time: %lu ms", stats.total_on_time_ms);
ESP_LOGI("SSR", "  Cycles: %lu", stats.cycle_count);


Example 4: Custom ramping
--------------------------
// Disable ramping for instant response
ssr_set_ramping(SSR_FRONT, false);
ssr_set_output_percent(SSR_FRONT, 75.0f);  // Changes immediately

// Enable slow ramping for smooth heating
ssr_set_ramping(SSR_REAR, true);
ssr_set_ramp_params(SSR_REAR, 25, 200);  // 25 PWM units every 200ms
ssr_set_output_percent(SSR_REAR, 75.0f);  // Ramps gradually


Example 5: Safety limiting
---------------------------
// Limit front plate to 80% max power (thermal constraint)
ssr_set_max_output(SSR_FRONT, (uint16_t)(4095 * 0.8f));

// This will be clamped to 80%
ssr_set_output_percent(SSR_FRONT, 100.0f);  // Actually outputs 80%
*/

#endif // SSR_H
