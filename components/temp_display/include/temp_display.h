/**
 * @file temp_display.h
 * @brief Temperature Grid Display Module (Secondary OLED)
 *
 * Manages a dedicated 128x64 OLED display showing real-time temperatures
 * for all 6 hotplates in a grid layout. This is the secondary display,
 * while display.c handles the primary UI display.
 *
 * Display Layout:
 * ┌────────────────────────────────────────────────┐
 * │ HP1: 215° ✓│ HP2: 217° ✓│ HP3: 213° ✓│
 * ├──────────────┼──────────────┼──────────────┤
 * │ HP4: 214° ✓│ HP5: 213° ✓│ HP6: 214° ✓│
 * ├──────────────┴──────────────┴──────────────┤
 * │ Target: 220°C  │  Time: 03:45              │
 * │ Profile: Leaded│  State: REFLOW            │
 * └────────────────────────────────────────────────┘
 */

#ifndef TEMP_DISPLAY_H
#define TEMP_DISPLAY_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "temperature.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================================
// CONSTANTS
// ============================================================================

#define TEMP_DISPLAY_MAX_PLATES     6
#define TEMP_DISPLAY_PROFILE_LEN    16
#define TEMP_DISPLAY_STATE_LEN      12

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Initialize temperature display
 *
 * Initializes the secondary OLED display for temperature grid.
 * Must be called after I2C bus is initialized.
 *
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t temp_display_init(void);

/**
 * @brief Update temperature display with current readings
 *
 * Updates all hotplate temperatures and their status indicators.
 *
 * @param temps Array of temperatures (°C) for each hotplate
 * @param states Array of sensor states (TEMP_STATE_OK, etc.)
 * @param count Number of plates to display (1-6)
 * @return ESP_OK on success, error code otherwise
 */
esp_err_t temp_display_update(const float *temps,
                               const temp_sensor_state_t *states,
                               uint8_t count);

/**
 * @brief Set target temperature display
 *
 * @param target_temp Target temperature in °C
 */
void temp_display_set_target(float target_temp);

/**
 * @brief Set current profile name
 *
 * @param profile Profile name (max 15 chars, will be truncated)
 */
void temp_display_set_profile(const char *profile);

/**
 * @brief Set current state text
 *
 * @param state State string (max 11 chars, will be truncated)
 *              Examples: "IDLE", "PREHEAT", "REFLOW", "COOLING"
 */
void temp_display_set_state(const char *state);

/**
 * @brief Set elapsed time
 *
 * @param seconds Elapsed time in seconds
 */
void temp_display_set_time(uint32_t seconds);

/**
 * @brief Show error message on display
 *
 * Displays an error condition for a specific hotplate.
 *
 * @param plate_id Hotplate ID (0-5)
 * @param error Error message
 */
void temp_display_show_error(uint8_t plate_id, const char *error);

/**
 * @brief Clear all error indicators
 */
void temp_display_clear_errors(void);

/**
 * @brief Turn off temperature display
 */
void temp_display_off(void);

/**
 * @brief Turn on temperature display
 */
void temp_display_on(void);

/**
 * @brief Check if temperature display is initialized
 *
 * @return true if initialized, false otherwise
 */
bool temp_display_is_initialized(void);

#ifdef __cplusplus
}
#endif

#endif // TEMP_DISPLAY_H
