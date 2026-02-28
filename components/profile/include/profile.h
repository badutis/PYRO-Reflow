#ifndef PROFILE_H
#define PROFILE_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "reflow_config.h"
#include "pid.h" 

// ============================================================================
// REFLOW PROFILE SYSTEM
// ============================================================================

// Profile execution states
typedef enum {
    PROFILE_STATE_IDLE = 0,
    PROFILE_STATE_RUNNING,
    PROFILE_STATE_COOLING,
    PROFILE_STATE_COMPLETE,
    PROFILE_STATE_ABORTED,
    PROFILE_STATE_ERROR
} profile_state_t;

// Po line 36 pridėti:
#define PROFILE_MAX_DURATION 3600

// Po line 48 pridėti:
typedef struct {
    profile_state_t state;
    uint8_t profile_id;   
    uint32_t elapsed_seconds;
    uint32_t total_duration;
    uint32_t start_time_ms;
    float current_setpoint;
    uint8_t current_slot;
    uint8_t total_slots;
    bool cooling_active;
} profile_status_t;

// Profile time slot (segment)
typedef struct {
    uint16_t time_seconds;      // Cumulative time to reach this point (seconds)
    float target_temp;          // Target temperature at this time (Â°C)
} profile_slot_t;

// Maximum slots per profile
#define PROFILE_MAX_SLOTS 16

// Reflow profile definition
typedef struct {
    char name[32];                          // Profile name
    profile_slot_t slots[PROFILE_MAX_SLOTS]; // Temperature-time points
    uint8_t slot_count;                     // Number of active slots
    uint8_t cooling_slot;                   // Slot index where cooling starts
    float min_temp_display;                 // Min temp for graph display
    float max_temp_display;                 // Max temp for graph display
    float done_temp;                        // Temperature considered "done"
    pid_params_t pid_params;                // PID parameters for this profile
} reflow_profile_t;

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Initialize profile system
 *
 * Loads built-in profiles and prepares system for profile execution.
 *
 * @return ESP_OK on success
 */
esp_err_t profile_init(void);

/**
 * @brief Start a built-in reflow profile
 *
 * Starts execution of a predefined reflow profile.
 *
 * @param profile_id Profile index (0 = lead-free, 1 = leaded)
 * @param plate_count Number of plates to heat (1-2)
 * @return ESP_OK on success
 *         ESP_ERR_INVALID_ARG if profile_id invalid
 *         ESP_ERR_INVALID_STATE if profile already running
 */
esp_err_t profile_start(uint8_t profile_id, uint8_t plate_count);

/**
 * @brief Start constant temperature mode
 *
 * Creates a dynamic profile: Ramp â†’ Hold â†’ Cooldown
 * Perfect for: preheating, soldering, drying, curing
 *
 * Example use cases:
 * - Hand soldering: 250Â°C for 1800s (30 min)
 * - PCB drying: 80Â°C for 3600s (1 hour)
 * - Preheating: 120Â°C for 600s (10 min)
 *
 * @param target_temp Target temperature (50-350Â°C)
 * @param duration_sec Hold time at target temperature (10-3600s)
 * @param plate_count Number of plates to heat (1-2)
 * @return ESP_OK on success
 *         ESP_ERR_INVALID_ARG if parameters out of range
 *         ESP_ERR_INVALID_STATE if profile already running
 *
 * @note Automatically calculates ramp rate based on target temperature
 * @note Uses default PID parameters from reflow_config.h
 */
esp_err_t profile_start_constant(float target_temp, uint32_t duration_sec, uint8_t plate_count);

/**
 * @brief Stop current profile
 *
 * Stops profile execution and turns off heating.
 * Can be called at any time during profile execution.
 */
void profile_stop(void);

/**
 * @brief Get memory usage statistics
 *
 * @param allocated Output: bytes currently allocated for setpoints
 * @param profile_name Output: current profile name (32 bytes)
 * @return ESP_OK if profile active, ESP_ERR_INVALID_STATE otherwise
 */
esp_err_t profile_get_memory_stats(uint32_t *allocated, char *profile_name);

/**
 * @brief Update profile state (call periodically)
 *
 * Updates profile state machine, advances through slots,
 * and marks profile complete when done.
 *
 * Should be called every 1 second by profile manager task.
 */
void profile_update(void);

/**
 * @brief Check if profile is currently running
 *
 * @return true if profile active, false otherwise
 */
bool profile_is_active(void);

/**
 * @brief Check if profile has completed
 *
 * @return true if profile finished successfully
 */
bool profile_is_complete(void);

/**
 * @brief Get current temperature setpoint
 *
 * @return Current target temperature in Â°C
 */
float profile_get_current_setpoint(void);

/**
 * @brief Get profile name
 *
 * @param profile_id Profile index
 * @return Profile name string, or "Unknown" if invalid
 */
const char* profile_get_name(uint8_t profile_id);

/**
 * @brief Validate profile ID
 *
 * @param profile_id Profile index to check
 * @return true if valid, false otherwise
 */
bool profile_validate(uint8_t profile_id);

/**
 * @brief Get PID parameters for current profile
 *
 * @return PID parameters structure
 */
pid_params_t profile_get_pid_params(void);

/**
 * @brief Get number of active plates for current profile
 *
 * Returns the number of hotplates that should be actively heated.
 * Used by PID control task to determine which SSRs to control.
 *
 * @return Number of active plates (1-REFLOW_MAX_PLATES), or 0 if no profile active
 */
uint8_t profile_get_plate_count(void);

/**
 * @brief Get currently running profile ID
 *
 * @return Current profile ID (0-PROFILE_COUNT-1), or PROFILE_ID_NONE if no profile active
 */
uint8_t profile_get_current_profile_id(void);

// Profile IDs
#define PROFILE_ID_LEADFREE  0
#define PROFILE_ID_LEADED    1
#define PROFILE_COUNT        2
#define PROFILE_ID_NONE      0xFF    // No active profile

/**
 * @brief Get number of available profiles
 * @return Number of built-in profiles
 */
uint8_t profile_get_count(void);

// Get profile status
esp_err_t profile_get_status(profile_status_t *status);

/**
 * @brief Get profile progress information
 *
 * @param elapsed_sec Output: elapsed time in seconds
 * @param total_sec Output: total profile duration
 * @param current_slot Output: current slot index
 * @param total_slots Output: total number of slots
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if no profile active
 */
esp_err_t profile_get_progress(uint32_t *elapsed_sec, uint32_t *total_sec,
                                uint8_t *current_slot, uint8_t *total_slots);

/**
 * @brief Get temperature limits for graph display
 *
 * @param min_temp Output: minimum temperature for display
 * @param max_temp Output: maximum temperature for display
 * @return ESP_OK on success
 */
esp_err_t profile_get_temp_limits(float *min_temp, float *max_temp);

/**
 * @brief Emergency stop - immediate halt
 */
void profile_emergency_stop(void);

// ============================================================================
// BUILT-IN PROFILES
// ============================================================================

// Profile IDs
#define PROFILE_ID_LEADFREE  0
#define PROFILE_ID_LEADED    1
#define PROFILE_COUNT        2

// ============================================================================
// USAGE EXAMPLES
// ============================================================================

/*
Example 1: Run lead-free reflow profile
----------------------------------------
// Start lead-free profile with 2 plates
esp_err_t ret = profile_start(PROFILE_ID_LEADFREE, 2);
if (ret == ESP_OK) {
    ESP_LOGI(TAG, "Profile started successfully");
}

// In profile manager task (1Hz):
while (profile_is_active()) {
    profile_update();
    
    if (profile_is_complete()) {
        ESP_LOGI(TAG, "Profile complete!");
        profile_stop();
        break;
    }
    
    vTaskDelay(pdMS_TO_TICKS(1000));
}


Example 2: Constant temperature for hand soldering
---------------------------------------------------
// Heat to 250Â°C and hold for 30 minutes
esp_err_t ret = profile_start_constant(250.0f, 1800, 2);
if (ret == ESP_OK) {
    ESP_LOGI(TAG, "Constant mode started: 250Â°C for 30 min");
}

// Same update loop as above


Example 3: PCB preheating
--------------------------
// Preheat to 120Â°C for 10 minutes
profile_start_constant(120.0f, 600, 2);


Example 4: Drying PCBs after washing
-------------------------------------
// Dry at 80Â°C for 1 hour
profile_start_constant(80.0f, 3600, 2);


Example 5: Get current setpoint for PID
----------------------------------------
if (profile_is_active()) {
    float setpoint = profile_get_current_setpoint();
    
    // Use setpoint in PID controller
    pid_set_setpoint(&pid, setpoint);
    float output = pid_compute(&pid, current_temp);
    ssr_set_output(output);
}


Example 6: Monitor profile progress
------------------------------------
uint32_t elapsed, total;
uint8_t current_slot, total_slots;

if (profile_get_progress(&elapsed, &total, &current_slot, &total_slots) == ESP_OK) {
    uint8_t percent = (elapsed * 100) / total;
    ESP_LOGI(TAG, "Progress: %d%% (%lu/%lus) - Slot %d/%d",
             percent, elapsed, total, current_slot, total_slots);
}


Example 7: Validate before starting
------------------------------------
if (profile_validate(selected_profile)) {
    profile_start(selected_profile, plate_count);
} else {
    ESP_LOGE(TAG, "Invalid profile ID!");
}
*/

#endif // PROFILE_H
