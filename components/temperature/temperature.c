#include "temperature.h"
#include "reflow_config.h"
#include "thermistor_table.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <string.h>
#include <math.h>

static const char *TAG = "TEMP";

// ============================================================================
// SENSOR DATA STRUCTURE (private)
// ============================================================================

typedef struct {
    // Configuration
    temp_sensor_config_t config;
    adc_channel_t adc_channel;
    
    // Sliding window buffers (from original Arduino)
    float temp_samples[REFLOW_TEMP_SAMPLES];
    uint16_t adc_samples[REFLOW_TEMP_SAMPLES];
    uint8_t sample_index;
    bool buffer_full;
    
    // Accumulated values (optimization - no loop for summing)
    float temp_sum;
    uint32_t adc_sum;
    
    // Current values
    temp_sensor_stats_t stats;
    
} temp_sensor_t;

// ============================================================================
// GLOBAL STATE
// ============================================================================

static temp_sensor_t sensors[REFLOW_MAX_PLATES];
static adc_oneshot_unit_handle_t adc1_handle = NULL;
static adc_cali_handle_t adc_cali_handle = NULL;
static SemaphoreHandle_t temp_mutex = NULL;
static bool is_initialized = false;

// ============================================================================
// FORWARD DECLARATIONS
// ============================================================================

static esp_err_t adc_calibration_init(adc_unit_t unit, adc_atten_t atten,
                                      adc_cali_handle_t *out_handle);
static void adc_calibration_deinit(adc_cali_handle_t handle);
static adc_channel_t gpio_to_adc_channel(gpio_num_t gpio);
static temp_sensor_state_t check_sensor_state(uint16_t raw_adc);

// ============================================================================
// PUBLIC API IMPLEMENTATION
// ============================================================================

esp_err_t temp_init(const temp_sensor_config_t *configs, uint8_t count) {
    if (configs == NULL || count == 0 || count > REFLOW_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    if (is_initialized) {
        ESP_LOGW(TAG, "Already initialized");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Initializing temperature system with %d sensors", count);
    
    // Create mutex
    temp_mutex = xSemaphoreCreateMutex();
    if (temp_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }
    
    // ADC Unit configuration
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    
    esp_err_t ret = adc_oneshot_new_unit(&init_config, &adc1_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize ADC unit: %s", esp_err_to_name(ret));
        vSemaphoreDelete(temp_mutex);
        return ret;
    }
    
    // ADC calibration (optional, but improves accuracy)
    bool calibration_ok = false;
    ret = adc_calibration_init(ADC_UNIT_1, ADC_ATTEN_DB_11, &adc_cali_handle);
    if (ret == ESP_OK) {
        calibration_ok = true;
        ESP_LOGI(TAG, "ADC calibration successful");
    } else {
        ESP_LOGW(TAG, "ADC calibration failed, using raw values");
    }
    
    // Initialize each sensor
    for (int i = 0; i < count; i++) {
        temp_sensor_t *sensor = &sensors[i];
        
        // Copy configuration
        memcpy(&sensor->config, &configs[i], sizeof(temp_sensor_config_t));
        
        // Convert GPIO to ADC channel
        sensor->adc_channel = gpio_to_adc_channel(sensor->config.adc_pin);
        if (sensor->adc_channel == ADC_CHANNEL_MAX) {
            ESP_LOGE(TAG, "Invalid ADC pin: %d", sensor->config.adc_pin);
            temp_deinit();
            return ESP_ERR_INVALID_ARG;
        }
        
        // Configure ADC channel
        adc_oneshot_chan_cfg_t chan_config = {
            .bitwidth = ADC_BITWIDTH_12,
            .atten = ADC_ATTEN_DB_11,  // 0-3.3V range
        };
        
        ret = adc_oneshot_config_channel(adc1_handle,
                                         sensor->adc_channel,
                                         &chan_config);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to config ADC channel %d: %s",
                     sensor->adc_channel, esp_err_to_name(ret));
            temp_deinit();
            return ret;
        }
        
        // Initialize buffers
        memset(sensor->temp_samples, 0, sizeof(sensor->temp_samples));
        memset(sensor->adc_samples, 0, sizeof(sensor->adc_samples));
        sensor->sample_index = 0;
        sensor->buffer_full = false;
        sensor->temp_sum = 0.0f;
        sensor->adc_sum = 0;
        
        // Initialize statistics
        sensor->stats.current_temp = REFLOW_TEMP_INVALID;
        sensor->stats.raw_temp = REFLOW_TEMP_INVALID;
        sensor->stats.raw_adc = 0;
        sensor->stats.avg_adc = 0.0f;
        sensor->stats.min_temp = 999.0f;
        sensor->stats.max_temp = -999.0f;
        sensor->stats.valid_readings = 0;
        sensor->stats.invalid_readings = 0;
        sensor->stats.state = TEMP_STATE_UNINITIALIZED;
        sensor->stats.last_update_ms = 0;
        
        ESP_LOGI(TAG, "Sensor %d [%s] initialized: GPIO%d → ADC1_CH%d",
                 i, sensor->config.name, sensor->config.adc_pin,
                 sensor->adc_channel);
    }
    
    // Initial readings to fill buffers (blocking!)
    ESP_LOGI(TAG, "Filling initial buffers (%d samples per sensor)...",
             REFLOW_TEMP_SAMPLES);
    
    for (int sample = 0; sample < REFLOW_TEMP_SAMPLES; sample++) {
        for (int i = 0; i < count; i++) {
            temp_read(i);
            vTaskDelay(pdMS_TO_TICKS(1));  // 1ms between readings (fast startup)
        }
    }
    
    is_initialized = true;
    ESP_LOGI(TAG, "Temperature system initialized successfully");
    
    // Log initial temperatures
    for (int i = 0; i < count; i++) {
        float temp = sensors[i].stats.current_temp;
        ESP_LOGI(TAG, "Sensor %d [%s]: %.1f°C",
                 i, sensors[i].config.name, temp);
    }
    
    return ESP_OK;
}

float temp_read(temp_sensor_id_t sensor_id) {
    if (!is_initialized || sensor_id >= REFLOW_MAX_PLATES) {
        return REFLOW_TEMP_INVALID;
    }
    
    xSemaphoreTake(temp_mutex, portMAX_DELAY);
    
    temp_sensor_t *sensor = &sensors[sensor_id];
    
    // Read ADC with multi-sampling (average of REFLOW_TEMP_ADC_SAMPLES)
    uint32_t adc_sum = 0;
    for (int i = 0; i < REFLOW_TEMP_ADC_SAMPLES; i++) {
        int raw_value;
        esp_err_t ret = adc_oneshot_read(adc1_handle,
                                         sensor->adc_channel,
                                         &raw_value);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "ADC read failed for sensor %d: %s",
                     sensor_id, esp_err_to_name(ret));
            sensor->stats.invalid_readings++;
            sensor->stats.state = TEMP_STATE_ERROR;
            xSemaphoreGive(temp_mutex);
            return REFLOW_TEMP_INVALID;
        }
        adc_sum += raw_value;
    }
    
    uint16_t raw_adc = adc_sum / REFLOW_TEMP_ADC_SAMPLES;
    sensor->stats.raw_adc = raw_adc;
    
    // Check sensor state
    temp_sensor_state_t state = check_sensor_state(raw_adc);
    sensor->stats.state = state;
    
    if (state != TEMP_STATE_OK) {
        sensor->stats.invalid_readings++;
        ESP_LOGW(TAG, "Sensor %d [%s] state: %d, ADC: %d",
                 sensor_id, sensor->config.name, state, raw_adc);
        xSemaphoreGive(temp_mutex);
        return REFLOW_TEMP_INVALID;
    }
    
    // Convert ADC -> Temperature using lookup table
    float raw_temp = thermistor_adc_to_temp_interpolated((float)raw_adc);
    sensor->stats.raw_temp = raw_temp;
    
    // Apply calibration
    float calibrated_temp = (raw_temp * sensor->config.gain_calibration) +
                            sensor->config.offset_calibration;
    
    // ========================================
    // Update sliding window buffer
    // ========================================
    
    if (sensor->buffer_full) {
        // Buffer full, remove oldest and add new
        sensor->temp_sum -= sensor->temp_samples[sensor->sample_index];
        sensor->adc_sum -= sensor->adc_samples[sensor->sample_index];
        
        sensor->temp_samples[sensor->sample_index] = calibrated_temp;
        sensor->adc_samples[sensor->sample_index] = raw_adc;
        
        sensor->temp_sum += calibrated_temp;
        sensor->adc_sum += raw_adc;
        
        // Calculate average (full buffer)
        sensor->stats.current_temp = sensor->temp_sum / REFLOW_TEMP_SAMPLES;
        sensor->stats.avg_adc = (float)sensor->adc_sum / REFLOW_TEMP_SAMPLES;
        
    } else {
        // Buffer not full yet, just add
        sensor->temp_samples[sensor->sample_index] = calibrated_temp;
        sensor->adc_samples[sensor->sample_index] = raw_adc;
        
        sensor->temp_sum += calibrated_temp;
        sensor->adc_sum += raw_adc;
        
        // CRITICAL FIX: Divide by actual count, not max size!
        // This prevents showing 2.5°C on first reading when actual temp is 25°C
        uint8_t actual_count = sensor->sample_index + 1;
        sensor->stats.current_temp = sensor->temp_sum / actual_count;
        sensor->stats.avg_adc = (float)sensor->adc_sum / actual_count;
        
        // If we reached the end, mark as full
        if (sensor->sample_index == REFLOW_TEMP_SAMPLES - 1) {
            sensor->buffer_full = true;
            ESP_LOGD(TAG, "Sensor %d buffer now full", sensor_id);
        }
    }
    
    // Increment circular buffer index
    sensor->sample_index++;
    if (sensor->sample_index >= REFLOW_TEMP_SAMPLES) {
        sensor->sample_index = 0;
    }
    
    // Update statistics (only when buffer has meaningful data)
    if (sensor->buffer_full || sensor->sample_index >= 3) {
        float current = sensor->stats.current_temp;
        
        if (current < sensor->stats.min_temp) {
            sensor->stats.min_temp = current;
        }
        if (current > sensor->stats.max_temp) {
            sensor->stats.max_temp = current;
        }
        
        sensor->stats.valid_readings++;
    }
    
    sensor->stats.last_update_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    
    float result = sensor->stats.current_temp;
    
    xSemaphoreGive(temp_mutex);
    
    return result;
}

float temp_get_current(temp_sensor_id_t sensor_id) {
    if (!is_initialized || sensor_id >= REFLOW_MAX_PLATES) {
        return REFLOW_TEMP_INVALID;
    }
    
    xSemaphoreTake(temp_mutex, portMAX_DELAY);
    float temp = sensors[sensor_id].stats.current_temp;
    xSemaphoreGive(temp_mutex);
    
    return temp;
}

float temp_get_raw(temp_sensor_id_t sensor_id) {
    if (!is_initialized || sensor_id >= REFLOW_MAX_PLATES) {
        return REFLOW_TEMP_INVALID;
    }
    
    xSemaphoreTake(temp_mutex, portMAX_DELAY);
    float temp = sensors[sensor_id].stats.raw_temp;
    xSemaphoreGive(temp_mutex);
    
    return temp;
}

uint16_t temp_get_adc(temp_sensor_id_t sensor_id) {
    if (!is_initialized || sensor_id >= REFLOW_MAX_PLATES) {
        return 0;
    }
    
    xSemaphoreTake(temp_mutex, portMAX_DELAY);
    uint16_t adc = sensors[sensor_id].stats.raw_adc;
    xSemaphoreGive(temp_mutex);
    
    return adc;
}

esp_err_t temp_get_stats(temp_sensor_id_t sensor_id, temp_sensor_stats_t *stats) {
    if (!is_initialized || sensor_id >= REFLOW_MAX_PLATES || stats == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(temp_mutex, portMAX_DELAY);
    memcpy(stats, &sensors[sensor_id].stats, sizeof(temp_sensor_stats_t));
    xSemaphoreGive(temp_mutex);
    
    return ESP_OK;
}

bool temp_is_sensor_ok(temp_sensor_id_t sensor_id) {
    if (!is_initialized || sensor_id >= REFLOW_MAX_PLATES) {
        return false;
    }
    
    xSemaphoreTake(temp_mutex, portMAX_DELAY);
    bool ok = (sensors[sensor_id].stats.state == TEMP_STATE_OK);
    xSemaphoreGive(temp_mutex);
    
    return ok;
}

esp_err_t temp_reset_stats(temp_sensor_id_t sensor_id) {
    if (!is_initialized || sensor_id >= REFLOW_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(temp_mutex, portMAX_DELAY);
    
    temp_sensor_t *sensor = &sensors[sensor_id];
    sensor->stats.min_temp = 999.0f;
    sensor->stats.max_temp = -999.0f;
    sensor->stats.valid_readings = 0;
    sensor->stats.invalid_readings = 0;
    
    xSemaphoreGive(temp_mutex);
    
    ESP_LOGI(TAG, "Stats reset for sensor %d", sensor_id);
    
    return ESP_OK;
}

esp_err_t temp_set_calibration(temp_sensor_id_t sensor_id,
                                float offset, float gain) {
    if (!is_initialized || sensor_id >= REFLOW_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(temp_mutex, portMAX_DELAY);
    
    sensors[sensor_id].config.offset_calibration = offset;
    sensors[sensor_id].config.gain_calibration = gain;
    
    xSemaphoreGive(temp_mutex);
    
    ESP_LOGI(TAG, "Calibration set for sensor %d: offset=%.2f, gain=%.4f",
             sensor_id, offset, gain);
    
    return ESP_OK;
}

temp_sensor_state_t temp_get_state(temp_sensor_id_t sensor_id) {
    if (!is_initialized || sensor_id >= REFLOW_MAX_PLATES) {
        return TEMP_STATE_ERROR;
    }
    
    xSemaphoreTake(temp_mutex, portMAX_DELAY);
    temp_sensor_state_t state = sensors[sensor_id].stats.state;
    xSemaphoreGive(temp_mutex);
    
    return state;
}

esp_err_t temp_clear_buffer(temp_sensor_id_t sensor_id) {
    if (!is_initialized || sensor_id >= REFLOW_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(temp_mutex, portMAX_DELAY);
    
    temp_sensor_t *sensor = &sensors[sensor_id];
    
    memset(sensor->temp_samples, 0, sizeof(sensor->temp_samples));
    memset(sensor->adc_samples, 0, sizeof(sensor->adc_samples));
    sensor->sample_index = 0;
    sensor->buffer_full = false;
    sensor->temp_sum = 0.0f;
    sensor->adc_sum = 0;
    
    xSemaphoreGive(temp_mutex);
    
    ESP_LOGI(TAG, "Buffer cleared for sensor %d", sensor_id);
    
    return ESP_OK;
}

void temp_deinit(void) {
    if (!is_initialized) {
        return;
    }
    
    ESP_LOGI(TAG, "Deinitializing temperature system");
    
    if (adc_cali_handle) {
        adc_calibration_deinit(adc_cali_handle);
        adc_cali_handle = NULL;
    }
    
    if (adc1_handle) {
        adc_oneshot_del_unit(adc1_handle);
        adc1_handle = NULL;
    }
    
    if (temp_mutex) {
        vSemaphoreDelete(temp_mutex);
        temp_mutex = NULL;
    }
    
    is_initialized = false;
}

// ============================================================================
// PRIVATE HELPER FUNCTIONS
// ============================================================================

static temp_sensor_state_t check_sensor_state(uint16_t raw_adc) {
    // Use values from reflow_config.h
    if (raw_adc < REFLOW_TEMP_ADC_MIN_VALID) {
        return TEMP_STATE_DISCONNECTED;  // Thermistor disconnected
    }
    
    if (raw_adc > REFLOW_TEMP_ADC_MAX_VALID) {
        return TEMP_STATE_SHORT_CIRCUIT;  // Short circuit
    }
    
    if (!thermistor_is_reading_valid(raw_adc)) {
        return TEMP_STATE_OUT_OF_RANGE;  // Outside lookup table range
    }
    
    return TEMP_STATE_OK;
}

static adc_channel_t gpio_to_adc_channel(gpio_num_t gpio) {
    // ONLY ESP32 ADC1 channels (GPIO 32-39)
    //
    // IMPORTANT: This function ONLY supports ADC1 channels!
    // ADC2 channels (GPIO 0, 2, 4, 12-15, 25-27) are NOT supported because:
    // 1. ADC2 conflicts with WiFi on ESP32
    // 2. We initialize ADC_UNIT_1 only in temp_init()
    // 3. Using ADC2 pins here would cause incorrect channel mapping
    //
    // If you need ADC2, you must:
    // - Initialize ADC_UNIT_2 separately
    // - Create separate adc2_handle
    // - Modify this entire module to support dual-unit operation
    
    switch(gpio) {
        // ADC1 Channel 0-3 (Input-only GPIOs, most reliable)
        case GPIO_NUM_36: return ADC_CHANNEL_0;  // SVP (Sensor VP)
        case GPIO_NUM_37: return ADC_CHANNEL_1;  // (not broken out on some boards)
        case GPIO_NUM_38: return ADC_CHANNEL_2;  // (not broken out on some boards)
        case GPIO_NUM_39: return ADC_CHANNEL_3;  // SVN (Sensor VN)
        
        // ADC1 Channel 4-7 (Can also be outputs, but slower settling time)
        case GPIO_NUM_32: return ADC_CHANNEL_4;
        case GPIO_NUM_33: return ADC_CHANNEL_5;
        case GPIO_NUM_34: return ADC_CHANNEL_6;  // Input-only
        case GPIO_NUM_35: return ADC_CHANNEL_7;  // Input-only
        
        default:
            ESP_LOGE(TAG, "GPIO %d is NOT a valid ADC1 channel!", gpio);
            ESP_LOGE(TAG, "Valid ADC1 GPIOs are: 32-39");
            ESP_LOGE(TAG, "Recommended for analog: 36, 39 (input-only, no noise)");
            return ADC_CHANNEL_MAX;
    }
}

static esp_err_t adc_calibration_init(adc_unit_t unit, adc_atten_t atten,
                                      adc_cali_handle_t *out_handle) {
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;
    bool calibrated = false;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "Calibration scheme: Curve Fitting");
        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = unit,
            .atten = atten,
            .bitwidth = ADC_BITWIDTH_12,
        };
        ret = adc_cali_create_scheme_curve_fitting(&cali_config, &handle);
        if (ret == ESP_OK) {
            calibrated = true;
        }
    }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "Calibration scheme: Line Fitting");
        adc_cali_line_fitting_config_t cali_config = {
            .unit_id = unit,
            .atten = atten,
            .bitwidth = ADC_BITWIDTH_12,
        };
        ret = adc_cali_create_scheme_line_fitting(&cali_config, &handle);
        if (ret == ESP_OK) {
            calibrated = true;
        }
    }
#endif

    *out_handle = handle;
    
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "ADC calibration success");
    } else {
        ESP_LOGW(TAG, "ADC calibration unavailable, using raw ADC values");
    }
    
    return ret;
}

static void adc_calibration_deinit(adc_cali_handle_t handle) {
    if (handle == NULL) {
        return;
    }

    ESP_LOGI(TAG, "Deregistering ADC calibration");

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_delete_scheme_curve_fitting(handle);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_delete_scheme_line_fitting(handle);
#endif
}
