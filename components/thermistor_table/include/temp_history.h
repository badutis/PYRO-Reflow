#ifndef TEMP_HISTORY_H
#define TEMP_HISTORY_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

// ============================================================================
// TEMPERATURE HISTORY CONFIGURATION
// ============================================================================

#define TEMP_HISTORY_MAX_POINTS 128     // Max number of points (screen width)
#define TEMP_HISTORY_SENSORS 2          // Front + Rear

// ============================================================================
// TEMPERATURE HISTORY
// ============================================================================

typedef struct {
    float temps[TEMP_HISTORY_SENSORS][TEMP_HISTORY_MAX_POINTS];
    float setpoints[TEMP_HISTORY_MAX_POINTS];
    uint16_t current_index;
    uint16_t point_count;
    bool buffer_full;
    uint32_t start_time_ms;
    uint32_t last_update_ms;
} temp_history_t;

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Initialize temperature history
 *
 * @param history Pointer to history structure
 * @return ESP_OK or error code
 */
esp_err_t temp_history_init(temp_history_t *history);

/**
 * @brief Clear temperature history
 *
 * @param history Pointer to history structure
 */
void temp_history_clear(temp_history_t *history);

/**
 * @brief Add temperature reading to history
 *
 * @param history Pointer to history structure
 * @param temps Array of temperatures [front, rear]
 * @param setpoint Current setpoint temperature
 */
void temp_history_add(temp_history_t *history, const float *temps, float setpoint);

/**
 * @brief Get temperature at specific point
 *
 * @param history Pointer to history structure
 * @param sensor_id Sensor ID (0=front, 1=rear)
 * @param index Point index (0 = oldest, point_count-1 = newest)
 * @return Temperature value
 */
float temp_history_get_temp(const temp_history_t *history, uint8_t sensor_id, uint16_t index);

/**
 * @brief Get setpoint at specific point
 *
 * @param history Pointer to history structure
 * @param index Point index
 * @return Setpoint value
 */
float temp_history_get_setpoint(const temp_history_t *history, uint16_t index);

/**
 * @brief Get number of points in history
 *
 * @param history Pointer to history structure
 * @return Number of points
 */
uint16_t temp_history_get_count(const temp_history_t *history);

/**
 * @brief Check if buffer is full
 *
 * @param history Pointer to history structure
 * @return true if full
 */
bool temp_history_is_full(const temp_history_t *history);

/**
 * @brief Get elapsed time
 *
 * @param history Pointer to history structure
 * @return Elapsed time in seconds
 */
uint32_t temp_history_get_elapsed_seconds(const temp_history_t *history);

#endif // TEMP_HISTORY_H
