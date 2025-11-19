#ifndef TEMPERATURE_H
#define TEMPERATURE_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

// ============================================================================
// TEMPERATURE SENSOR SYSTEM
// ============================================================================
//
// Thermistor-based temperature measurement system with:
// - Multi-sample ADC averaging (configurable, default 4 samples)
// - Sliding window filtering (configurable, default 10 samples)
// - Lookup table interpolation for thermistor linearization
// - Per-sensor calibration (offset + gain)
// - Sensor fault detection (disconnected, short circuit, out of range)
// - Thread-safe operation with mutex protection
//
// Configuration is done via reflow_config.h:
// - REFLOW_TEMP_SAMPLES: Sliding window size
// - REFLOW_TEMP_ADC_SAMPLES: Multi-sample count per reading
// - REFLOW_TEMP_INVALID: Invalid temperature marker
// - REFLOW_TEMP_ADC_MIN_VALID: Disconnected threshold
// - REFLOW_TEMP_ADC_MAX_VALID: Short circuit threshold
//
// ============================================================================

// ============================================================================
// SENSOR STATE ENUMERATION
// ============================================================================

typedef enum {
    TEMP_STATE_UNINITIALIZED = 0,   // Sensor not initialized yet
    TEMP_STATE_OK,                  // Sensor operating normally
    TEMP_STATE_DISCONNECTED,        // Thermistor disconnected (ADC too low)
    TEMP_STATE_SHORT_CIRCUIT,       // Short circuit (ADC too high)
    TEMP_STATE_OUT_OF_RANGE,        // Temperature outside lookup table range
    TEMP_STATE_ERROR                // General error (ADC read failed, etc)
} temp_sensor_state_t;

// ============================================================================
// SENSOR ID TYPE
// ============================================================================

typedef uint8_t temp_sensor_id_t;

// Sensor IDs are 0-based indices (0, 1, ..., REFLOW_MAX_PLATES-1)
// Example:
//   temp_sensor_id_t front = 0;
//   temp_sensor_id_t rear = 1;

// ============================================================================
// SENSOR CONFIGURATION
// ============================================================================

typedef struct {
    gpio_num_t adc_pin;              // ADC GPIO pin (must be ADC1: 32-39)
    const char *name;                // Sensor name for logging
    float offset_calibration;        // Calibration offset (°C)
    float gain_calibration;          // Calibration gain (multiplier)
} temp_sensor_config_t;

// ============================================================================
// SENSOR STATISTICS
// ============================================================================

typedef struct {
    float current_temp;              // Filtered temperature (°C)
    float raw_temp;                  // Unfiltered temperature (°C)
    uint16_t raw_adc;                // Raw ADC value (0-4095)
    float avg_adc;                   // Average ADC from sliding window
    float min_temp;                  // Minimum temperature since reset
    float max_temp;                  // Maximum temperature since reset
    uint32_t valid_readings;         // Count of successful readings
    uint32_t invalid_readings;       // Count of failed readings
    temp_sensor_state_t state;       // Current sensor state
    uint32_t last_update_ms;         // Timestamp of last reading (ms)
} temp_sensor_stats_t;

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Initialize temperature sensor system
 *
 * Initializes ADC1, configures all sensors, fills initial sliding window
 * buffers with readings. This function is blocking and takes approximately
 * REFLOW_TEMP_SAMPLES ms to complete.
 *
 * @param configs Array of sensor configurations
 * @param count Number of sensors (must be <= REFLOW_MAX_PLATES)
 * @return ESP_OK on success
 *         ESP_ERR_INVALID_ARG if configs NULL or count invalid
 *         ESP_ERR_NO_MEM if mutex creation failed
 *         ESP_FAIL if ADC initialization failed
 *
 * @note Only ADC1 pins are supported (GPIO 32-39)
 * @note Recommended pins: GPIO 36, 39 (input-only, low noise)
 * @note This function logs initial temperatures after buffer fill
 */
esp_err_t temp_init(const temp_sensor_config_t *configs, uint8_t count);

/**
 * @brief Read temperature from sensor
 *
 * Performs multi-sample ADC read, converts to temperature via lookup table,
 * applies calibration, and updates sliding window filter.
 *
 * This is the main function to call periodically (e.g. every 200ms).
 *
 * @param sensor_id Sensor ID (0-based index)
 * @return Filtered temperature in °C, or REFLOW_TEMP_INVALID on error
 *
 * @note Thread-safe (uses mutex)
 * @note Updates sensor statistics automatically
 * @note Returns REFLOW_TEMP_INVALID if sensor disconnected/shorted/error
 */
float temp_read(temp_sensor_id_t sensor_id);

/**
 * @brief Get current filtered temperature
 *
 * Returns the last computed temperature without performing a new ADC read.
 * Fast, non-blocking access to most recent value.
 *
 * @param sensor_id Sensor ID
 * @return Current temperature in °C, or REFLOW_TEMP_INVALID if not available
 *
 * @note Thread-safe (uses mutex)
 */
float temp_get_current(temp_sensor_id_t sensor_id);

/**
 * @brief Get raw unfiltered temperature
 *
 * Returns the raw temperature before sliding window filtering.
 * Useful for debugging or observing sensor noise.
 *
 * @param sensor_id Sensor ID
 * @return Raw temperature in °C, or REFLOW_TEMP_INVALID if not available
 */
float temp_get_raw(temp_sensor_id_t sensor_id);

/**
 * @brief Get raw ADC value
 *
 * Returns the last raw 12-bit ADC reading (0-4095).
 *
 * @param sensor_id Sensor ID
 * @return Raw ADC value (0-4095), or 0 on error
 */
uint16_t temp_get_adc(temp_sensor_id_t sensor_id);

/**
 * @brief Get sensor statistics
 *
 * Retrieves complete statistics for a sensor including min/max temperatures,
 * reading counts, state, and timestamps.
 *
 * @param sensor_id Sensor ID
 * @param stats Pointer to stats structure to fill
 * @return ESP_OK on success
 *         ESP_ERR_INVALID_ARG if sensor_id invalid or stats NULL
 *
 * @note Thread-safe (uses mutex)
 */
esp_err_t temp_get_stats(temp_sensor_id_t sensor_id, temp_sensor_stats_t *stats);

/**
 * @brief Check if sensor is operating normally
 *
 * Returns true only if sensor state is TEMP_STATE_OK.
 *
 * @param sensor_id Sensor ID
 * @return true if sensor OK, false otherwise
 */
bool temp_is_sensor_ok(temp_sensor_id_t sensor_id);

/**
 * @brief Get sensor state
 *
 * Returns current sensor state (OK, disconnected, short circuit, etc).
 *
 * @param sensor_id Sensor ID
 * @return Current sensor state
 */
temp_sensor_state_t temp_get_state(temp_sensor_id_t sensor_id);

/**
 * @brief Reset sensor statistics
 *
 * Resets min/max temperatures and reading counters to initial values.
 * Does not clear sliding window buffer or affect current temperature reading.
 *
 * @param sensor_id Sensor ID
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if sensor_id invalid
 */
esp_err_t temp_reset_stats(temp_sensor_id_t sensor_id);

/**
 * @brief Set sensor calibration parameters
 *
 * Sets calibration offset and gain for a sensor.
 * Calibrated temperature = (raw_temp * gain) + offset
 *
 * Example: If sensor reads 2°C low, set offset = 2.0
 *          If sensor reads 5% high, set gain = 0.95
 *
 * @param sensor_id Sensor ID
 * @param offset Offset in °C (typically -5.0 to +5.0)
 * @param gain Gain multiplier (typically 0.95 to 1.05)
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if sensor_id invalid
 *
 * @note Changes take effect immediately on next temp_read() call
 */
esp_err_t temp_set_calibration(temp_sensor_id_t sensor_id,
                                float offset, float gain);

/**
 * @brief Clear sliding window buffer
 *
 * Clears all buffered samples and resets buffer to empty state.
 * Next temp_read() will start filling buffer from scratch.
 *
 * Useful after long pauses or when sensor has been moved.
 *
 * @param sensor_id Sensor ID
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if sensor_id invalid
 */
esp_err_t temp_clear_buffer(temp_sensor_id_t sensor_id);

/**
 * @brief Deinitialize temperature system
 *
 * Releases all resources (ADC handle, calibration, mutex).
 * Safe to call even if not initialized.
 */
void temp_deinit(void);

// ============================================================================
// USAGE EXAMPLES
// ============================================================================

/*
Example 1: Basic initialization and reading
--------------------------------------------
#include "temperature.h"
#include "reflow_config.h"

// Define sensors
temp_sensor_config_t sensors[] = {
    {
        .adc_pin = REFLOW_THERMISTOR_FRONT_PIN,
        .name = "Front",
        .offset_calibration = 0.0f,
        .gain_calibration = 1.0f
    },
    {
        .adc_pin = REFLOW_THERMISTOR_REAR_PIN,
        .name = "Rear",
        .offset_calibration = 0.0f,
        .gain_calibration = 1.0f
    }
};

// Initialize
esp_err_t ret = temp_init(sensors, 2);
if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Temp init failed!");
    return;
}

// Read periodically in a task
while (1) {
    float front = temp_read(0);
    float rear = temp_read(1);
    
    ESP_LOGI(TAG, "Front: %.1f°C, Rear: %.1f°C", front, rear);
    
    vTaskDelay(pdMS_TO_TICKS(200));  // 200ms
}


Example 2: Sensor fault detection
----------------------------------
float temp = temp_read(0);

if (temp == REFLOW_TEMP_INVALID) {
    // Check what went wrong
    temp_sensor_state_t state = temp_get_state(0);
    
    switch (state) {
        case TEMP_STATE_DISCONNECTED:
            ESP_LOGE(TAG, "Thermistor disconnected!");
            break;
        case TEMP_STATE_SHORT_CIRCUIT:
            ESP_LOGE(TAG, "Short circuit detected!");
            break;
        case TEMP_STATE_OUT_OF_RANGE:
            ESP_LOGE(TAG, "Temperature out of range!");
            break;
        case TEMP_STATE_ERROR:
            ESP_LOGE(TAG, "ADC read error!");
            break;
        default:
            break;
    }
    
    // Take safety action
    emergency_shutdown();
}


Example 3: Calibration
-----------------------
// Measure actual temperature with reference thermometer
float reference_temp = 100.0f;  // Boiling water

// Read sensor
float sensor_temp = temp_read(0);

// Calculate offset
float offset = reference_temp - sensor_temp;

// Apply calibration
temp_set_calibration(0, offset, 1.0f);

ESP_LOGI(TAG, "Calibration set: offset=%.2f°C", offset);


Example 4: Statistics
----------------------
temp_sensor_stats_t stats;
temp_get_stats(0, &stats);

ESP_LOGI(TAG, "Sensor Statistics:");
ESP_LOGI(TAG, "  Current: %.1f°C", stats.current_temp);
ESP_LOGI(TAG, "  Min: %.1f°C", stats.min_temp);
ESP_LOGI(TAG, "  Max: %.1f°C", stats.max_temp);
ESP_LOGI(TAG, "  Raw ADC: %d", stats.raw_adc);
ESP_LOGI(TAG, "  Valid: %lu, Invalid: %lu",
         stats.valid_readings, stats.invalid_readings);
ESP_LOGI(TAG, "  State: %d", stats.state);


Example 5: Multi-sensor monitoring
-----------------------------------
void temperature_task(void *param) {
    float temps[REFLOW_MAX_PLATES];
    temp_sensor_state_t states[REFLOW_MAX_PLATES];
    
    while (1) {
        bool all_ok = true;
        
        // Read all sensors
        for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
            temps[i] = temp_read(i);
            states[i] = temp_get_state(i);
            
            if (states[i] != TEMP_STATE_OK) {
                all_ok = false;
                ESP_LOGW(TAG, "Sensor %d fault: state=%d", i, states[i]);
            }
        }
        
        if (all_ok) {
            // Process temperatures
            float avg = (temps[0] + temps[1]) / 2.0f;
            float max = (temps[0] > temps[1]) ? temps[0] : temps[1];
            
            ESP_LOGI(TAG, "Avg: %.1f°C, Max: %.1f°C", avg, max);
        } else {
            // Handle fault
            safety_check_temperatures(temps, REFLOW_MAX_PLATES, states);
        }
        
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}


Example 6: Fast access (no ADC read)
-------------------------------------
// In time-critical code, use temp_get_current() instead of temp_read()
// This returns the last filtered value without blocking for ADC read

float current_temp = temp_get_current(0);  // Fast, non-blocking

// For comparison:
// float temp = temp_read(0);  // Slower, blocks for multi-sample ADC read


Example 7: Debugging with raw values
-------------------------------------
float filtered = temp_read(0);
float raw = temp_get_raw(0);
uint16_t adc = temp_get_adc(0);

ESP_LOGI(TAG, "Filtered: %.2f°C, Raw: %.2f°C, ADC: %d",
         filtered, raw, adc);

// This shows:
// - Filtering effectiveness (filtered vs raw)
// - ADC health (should be 50-4000 for valid reading)
// - Sensor noise (raw value fluctuation)
*/

// ============================================================================
// CONFIGURATION NOTES
// ============================================================================

/*
ADC1 Pin Selection (ESP32):
----------------------------
Recommended (input-only, low noise):
  - GPIO 36 (ADC1_CH0, SVP) ✅ Best choice
  - GPIO 39 (ADC1_CH3, SVN) ✅ Best choice

Alternative (can be output, but works):
  - GPIO 32 (ADC1_CH4)
  - GPIO 33 (ADC1_CH5)
  - GPIO 34 (ADC1_CH6) - input-only
  - GPIO 35 (ADC1_CH7) - input-only

NOT SUPPORTED (ADC2, conflicts with WiFi):
  - GPIO 0, 2, 4, 12-15, 25-27 ❌


Sliding Window Size (REFLOW_TEMP_SAMPLES):
-------------------------------------------
- Larger window = smoother temperature, slower response
- Smaller window = faster response, more noise
- Default: 10 samples
- Range: 5-20 recommended

Multi-sample Count (REFLOW_TEMP_ADC_SAMPLES):
----------------------------------------------
- More samples = less ADC noise, slower reading
- Fewer samples = faster reading, more noise
- Default: 4 samples
- Range: 1-16 recommended


Calibration Guidelines:
------------------------
1. Measure temperature with reference thermometer at 25°C
2. Measure at second point (e.g. 100°C boiling water)
3. Calculate offset and gain from two-point calibration
4. Apply with temp_set_calibration()
5. Verify with third temperature point


Safety Recommendations:
------------------------
1. Always check temp_is_sensor_ok() before using temperature
2. Monitor temp_sensor_state_t for fault conditions
3. Implement emergency shutdown on TEMP_STATE_DISCONNECTED
4. Log statistics periodically for diagnostics
5. Set appropriate ADC thresholds in reflow_config.h
*/

#endif // TEMPERATURE_H
