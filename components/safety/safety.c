#include "safety.h"
#include "reflow_config.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "temperature.h"
#include "ssr.h"

#include <string.h>
#include <math.h>

static const char *TAG = "SAFETY";

// ============================================================================
// INTERNAL STATE
// ============================================================================

static struct {
    safety_config_t config;
    safety_state_t state;
    safety_error_t last_error;
    
    // Temperature history (sliding window)
    float temp_history[REFLOW_MAX_PLATES][10];  // [plates][samples]
    uint8_t temp_history_index;
    bool temp_history_full;
    
    // Timing
    uint32_t last_temp_check_ms;
    uint32_t last_watchdog_feed_ms;
    uint32_t error_timestamp_ms;
    uint32_t init_timestamp_ms;
    
    // SSR monitoring
    uint16_t ssr_outputs[REFLOW_MAX_PLATES];
    uint32_t ssr_high_time_ms[REFLOW_MAX_PLATES];   // Time SSR > 90%
    
    // Statistics
    safety_stats_t stats;
    
    // Emergency flag
    volatile bool emergency_active;
    
    // Mutex
    SemaphoreHandle_t mutex;
    
    // Buzzer PWM
    ledc_channel_t buzzer_channel;
    
    bool initialized;
    
} safety_ctx = {0};

// Forward declarations
static void trigger_alarm(safety_error_t error, safety_state_t new_state);
static void buzzer_beep(uint16_t freq_hz, uint32_t duration_ms);
static void buzzer_pattern(uint8_t beep_count);
static float calculate_temp_rate(uint8_t sensor_id);
static bool check_sensor_agreement(const float *temps, uint8_t count);
static void log_error(safety_error_t error);

// ============================================================================
// PUBLIC API IMPLEMENTATION
// ============================================================================

esp_err_t safety_init(const safety_config_t *config) {
    if (safety_ctx.initialized) {
        ESP_LOGW(TAG, "Already initialized");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Initializing safety system...");
    
    // Nukopijuoti arba naudoti default konfigÅ«racijÄ…
    if (config != NULL) {
        memcpy(&safety_ctx.config, config, sizeof(safety_config_t));
    } else {
        safety_config_t default_config = SAFETY_CONFIG_DEFAULT();
        memcpy(&safety_ctx.config, &default_config, sizeof(safety_config_t));
    }
    
    // Sukurti mutex
    safety_ctx.mutex = xSemaphoreCreateMutex();
    if (safety_ctx.mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }
    
    // Inicializuoti GPIO
    if (safety_ctx.config.emergency_stop_pin != GPIO_NUM_NC) {
        gpio_config_t io_conf = {
            .pin_bit_mask = (1ULL << safety_ctx.config.emergency_stop_pin),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_NEGEDGE  // Interrupt on falling edge
        };
        gpio_config(&io_conf);
        ESP_LOGI(TAG, "Emergency stop button on GPIO%d",
                 safety_ctx.config.emergency_stop_pin);
    }
    
    if (safety_ctx.config.status_led_pin != GPIO_NUM_NC) {
        gpio_set_direction(safety_ctx.config.status_led_pin, GPIO_MODE_OUTPUT);
        gpio_set_level(safety_ctx.config.status_led_pin, 0);
    }
    
    // KonfigÅ«ruoti buzzer PWM
    if (safety_ctx.config.buzzer_pin != GPIO_NUM_NC) {
        ledc_timer_config_t ledc_timer = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .timer_num = LEDC_TIMER_2,
            .duty_resolution = LEDC_TIMER_10_BIT,
            .freq_hz = 2000,
            .clk_cfg = LEDC_AUTO_CLK
        };
        ledc_timer_config(&ledc_timer);
        
        ledc_channel_config_t ledc_channel = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = LEDC_CHANNEL_2,
            .timer_sel = LEDC_TIMER_2,
            .intr_type = LEDC_INTR_DISABLE,
            .gpio_num = safety_ctx.config.buzzer_pin,
            .duty = 0,
            .hpoint = 0
        };
        ledc_channel_config(&ledc_channel);
        
        safety_ctx.buzzer_channel = LEDC_CHANNEL_2;
        ESP_LOGI(TAG, "Buzzer configured on GPIO%d", safety_ctx.config.buzzer_pin);
    }
    
    // Inicializuoti bÅ«senÄ…
    safety_ctx.state = SAFETY_STATE_OK;
    safety_ctx.last_error = SAFETY_ERROR_NONE;
    safety_ctx.emergency_active = false;
    safety_ctx.last_watchdog_feed_ms = esp_timer_get_time() / 1000;
    safety_ctx.init_timestamp_ms = esp_timer_get_time() / 1000;
    
    // Reset statistics
    memset(&safety_ctx.stats, 0, sizeof(safety_stats_t));
    safety_ctx.stats.current_state = SAFETY_STATE_OK;
    
    // Reset history
    memset(safety_ctx.temp_history, 0, sizeof(safety_ctx.temp_history));
    safety_ctx.temp_history_index = 0;
    safety_ctx.temp_history_full = false;
    
    safety_ctx.initialized = true;
    
    ESP_LOGI(TAG, "Safety system initialized successfully");
    ESP_LOGI(TAG, "  Max temp (critical): %.1fÂ°C", safety_ctx.config.temp_max_critical);
    ESP_LOGI(TAG, "  Max temp (warning): %.1fÂ°C", safety_ctx.config.temp_max_warning);
    ESP_LOGI(TAG, "  Watchdog: %s", safety_ctx.config.enable_watchdog ? "enabled" : "disabled");
    
    // Test beep
    if (safety_ctx.config.sound_alarms) {
        buzzer_beep(2000, 100);
    }
    
    return ESP_OK;
}

safety_state_t safety_check_temperatures(const float *temps, uint8_t count,
                                         const void *sensor_states) {
    if (!safety_ctx.initialized || temps == NULL) {
        return SAFETY_STATE_ERROR;
    }
    
    xSemaphoreTake(safety_ctx.mutex, portMAX_DELAY);
    
    uint32_t now_ms = esp_timer_get_time() / 1000;
    safety_ctx.last_temp_check_ms = now_ms;
    
    // Jei jau emergency bÅ«senoje, nieko nedarome
    if (safety_ctx.emergency_active) {
        xSemaphoreGive(safety_ctx.mutex);
        return SAFETY_STATE_EMERGENCY_STOP;
    }
    
    // Update temperature history
    for (int i = 0; i < count && i < REFLOW_MAX_PLATES; i++) {
        safety_ctx.temp_history[i][safety_ctx.temp_history_index] = temps[i];
    }
    safety_ctx.temp_history_index++;
    if (safety_ctx.temp_history_index >= 10) {
        safety_ctx.temp_history_index = 0;
        safety_ctx.temp_history_full = true;
    }
    
    // ========================================
    // CHECK 1: Critical overheat
    // ========================================
    for (int i = 0; i < count; i++) {
        if (temps[i] > safety_ctx.config.temp_max_critical) {
            ESP_LOGE(TAG, "CRITICAL OVERHEAT: Sensor %d = %.1fÂ°C", i, temps[i]);
            trigger_alarm(SAFETY_ERROR_TEMP_OVERHEAT, SAFETY_STATE_CRITICAL);
            safety_emergency_shutdown();
            xSemaphoreGive(safety_ctx.mutex);
            return SAFETY_STATE_CRITICAL;
        }
    }
    
    // ========================================
    // CHECK 2: Warning level
    // ========================================
    bool warning = false;
    for (int i = 0; i < count; i++) {
        if (temps[i] > safety_ctx.config.temp_max_warning) {
            ESP_LOGW(TAG, "Temperature warning: Sensor %d = %.1fÂ°C", i, temps[i]);
            warning = true;
        }
    }
    
    if (warning && safety_ctx.state == SAFETY_STATE_OK) {
        trigger_alarm(SAFETY_ERROR_TEMP_OVERHEAT, SAFETY_STATE_WARNING);
    }
    
    // ========================================
    // CHECK 3: Temperature rate
    // ========================================
    if (safety_ctx.temp_history_full) {
        for (int i = 0; i < count; i++) {
            float rate = calculate_temp_rate(i);
            if (rate > safety_ctx.config.temp_rate_max) {
                ESP_LOGE(TAG, "Temperature rising too fast: %.2fÂ°C/s", rate);
                trigger_alarm(SAFETY_ERROR_TEMP_RATE_EXCEED, SAFETY_STATE_ERROR);
                safety_soft_stop();
                xSemaphoreGive(safety_ctx.mutex);
                return SAFETY_STATE_ERROR;
            }
        }
    }
    
    // ========================================
    // CHECK 4: Sensor agreement
    // ========================================
    if (count > 1) {
        if (!check_sensor_agreement(temps, count)) {
            ESP_LOGE(TAG, "Sensors disagree: %.1f vs %.1f", temps[0], temps[1]);
            trigger_alarm(SAFETY_ERROR_SENSOR_MISMATCH, SAFETY_STATE_ERROR);
            safety_soft_stop();
            xSemaphoreGive(safety_ctx.mutex);
            return SAFETY_STATE_ERROR;
        }
    }
    
    // ========================================
    // CHECK 5: Sensor states (from temp module)
    // ========================================
    if (sensor_states != NULL) {
        const temp_sensor_state_t *states = (const temp_sensor_state_t *)sensor_states;
        for (int i = 0; i < count; i++) {
            if (states[i] != TEMP_STATE_OK) {
                ESP_LOGE(TAG, "Sensor %d failure: state=%d", i, states[i]);
                trigger_alarm(SAFETY_ERROR_SENSOR_FAILURE, SAFETY_STATE_ERROR);
                safety_soft_stop();
                xSemaphoreGive(safety_ctx.mutex);
                return SAFETY_STATE_ERROR;
            }
        }
    }
    
    // ========================================
    // CHECK 6: Timeout check
    // ========================================
    uint32_t time_since_check = now_ms - safety_ctx.last_temp_check_ms;
    if (time_since_check > SAFETY_SENSOR_TIMEOUT_MS) {
        ESP_LOGE(TAG, "Temperature sensor timeout: %lu ms", time_since_check);
        trigger_alarm(SAFETY_ERROR_SENSOR_TIMEOUT, SAFETY_STATE_ERROR);
        xSemaphoreGive(safety_ctx.mutex);
        return SAFETY_STATE_ERROR;
    }
    
    // Jei buvome warning bÅ«senoje ir temperatÅ«ra normalisi, grÄ¯Å¾ti Ä¯ OK
    if (safety_ctx.state == SAFETY_STATE_WARNING && !warning) {
        ESP_LOGI(TAG, "Temperature back to normal");
        safety_ctx.state = SAFETY_STATE_OK;
    }
    
    safety_state_t current_state = safety_ctx.state;
    
    xSemaphoreGive(safety_ctx.mutex);
    return current_state;
}

bool safety_check_ssr_health(const uint16_t *ssr_outputs, uint8_t count,
                              const float *actual_temps) {
    if (!safety_ctx.initialized || ssr_outputs == NULL) {
        return false;
    }
    
    xSemaphoreTake(safety_ctx.mutex, portMAX_DELAY);
    
    bool health_ok = true;
    
    for (int i = 0; i < count && i < REFLOW_MAX_PLATES; i++) {
        safety_ctx.ssr_outputs[i] = ssr_outputs[i];
        
        // Tikrinti ar SSR "uÅ¾strigÄ™s" high bÅ«senoje
        float duty_percent = (float)ssr_outputs[i] / 4095.0f * 100.0f;
        
        if (duty_percent > SAFETY_SSR_MAX_DUTY) {
            safety_ctx.ssr_high_time_ms[i] += 100; // Assume 100ms check interval
            
            if (safety_ctx.ssr_high_time_ms[i] > SAFETY_SSR_STUCK_TIME_MS) {
                ESP_LOGE(TAG, "SSR %d stuck high: %.1f%% for %lu ms",
                         i, duty_percent, safety_ctx.ssr_high_time_ms[i]);
                trigger_alarm(SAFETY_ERROR_SSR_STUCK_ON, SAFETY_STATE_CRITICAL);
                safety_emergency_shutdown();
                health_ok = false;
            }
        } else {
            // SSR normaliai, reset counter
            if (safety_ctx.ssr_high_time_ms[i] > 0) {
                safety_ctx.ssr_high_time_ms[i] -= 100;
            }
        }
        
        // Tikrinti ar SSR veikia (jei output high bet temp nekyla)
        if (actual_temps != NULL && ssr_outputs[i] > 2000) {
            // SSR turÄ—tÅ³ bÅ«ti ON, bet ar temperatÅ«ra kyla?
            // (Å i logika reikalautÅ³ daugiau istorijos)
            // TODO: implement advanced SSR failure detection
        }
    }
    
    xSemaphoreGive(safety_ctx.mutex);
    return health_ok;
}

void safety_feed_watchdog(void) {
    if (!safety_ctx.initialized) {
        return;
    }
    
    xSemaphoreTake(safety_ctx.mutex, portMAX_DELAY);
    safety_ctx.last_watchdog_feed_ms = esp_timer_get_time() / 1000;
    xSemaphoreGive(safety_ctx.mutex);
}

void safety_emergency_shutdown(void) {
    if (!safety_ctx.initialized) {
        return;
    }
    
    // Ne-blocking, thread-safe
    safety_ctx.emergency_active = true;
    safety_ctx.state = SAFETY_STATE_EMERGENCY_STOP;
    
    ESP_LOGE(TAG, "EMERGENCY SHUTDOWN ACTIVATED");
    
    // Išjungti visus SSR NEDELSIANT
    ssr_emergency_shutdown();
    
    // Sustabdyti profilį
    profile_emergency_stop();
    
    // Full speed cooling
    cooling_fan_max();
    
    // Alarm pattern
    if (safety_ctx.config.sound_alarms) {
        buzzer_pattern(5);  // 5 beeps
    }
    
    // Status LED blink
    if (safety_ctx.config.status_led_pin != GPIO_NUM_NC) {
        // Blink logic could be in separate task
    }
    
    // Update stats
    safety_ctx.stats.emergency_stops++;
    safety_ctx.stats.critical_count++;
    
    // Call callback jei yra
    if (safety_ctx.config.on_critical != NULL) {
        safety_ctx.config.on_critical(safety_ctx.last_error);
    }
    
    ESP_LOGE(TAG, "Emergency shutdown complete");
}

void safety_soft_stop(void) {
    if (!safety_ctx.initialized) {
        return;
    }
    
    ESP_LOGW(TAG, "Soft stop initiated");
    
    xSemaphoreTake(safety_ctx.mutex, portMAX_DELAY);
    
    // Stop profile bet nedarome emergency
    profile_emergency_stop();
    
    // Ä®jungti auÅ¡inimÄ…
    cooling_fan_max();
    
    // Beep
    if (safety_ctx.config.sound_alarms) {
        buzzer_beep(1500, 500);
    }
    
    xSemaphoreGive(safety_ctx.mutex);
}

bool safety_is_safe_to_start(void) {
    if (!safety_ctx.initialized) {
        return false;
    }
    
    xSemaphoreTake(safety_ctx.mutex, portMAX_DELAY);
    
    bool safe = (safety_ctx.state == SAFETY_STATE_OK ||
                 safety_ctx.state == SAFETY_STATE_SAFE) &&
                !safety_ctx.emergency_active;
    
    xSemaphoreGive(safety_ctx.mutex);
    
    return safe;
}

safety_state_t safety_get_state(void) {
    if (!safety_ctx.initialized) {
        return SAFETY_STATE_UNINITIALIZED;
    }
    
    xSemaphoreTake(safety_ctx.mutex, portMAX_DELAY);
    safety_state_t state = safety_ctx.state;
    xSemaphoreGive(safety_ctx.mutex);
    
    return state;
}

safety_error_t safety_get_last_error(void) {
    if (!safety_ctx.initialized) {
        return SAFETY_ERROR_NONE;
    }
    
    xSemaphoreTake(safety_ctx.mutex, portMAX_DELAY);
    safety_error_t error = safety_ctx.last_error;
    xSemaphoreGive(safety_ctx.mutex);
    
    return error;
}

esp_err_t safety_get_stats(safety_stats_t *stats) {
    if (!safety_ctx.initialized || stats == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(safety_ctx.mutex, portMAX_DELAY);
    
    memcpy(stats, &safety_ctx.stats, sizeof(safety_stats_t));
    
    // Update uptime
    uint32_t now_ms = esp_timer_get_time() / 1000;
    stats->uptime_seconds = (now_ms - safety_ctx.init_timestamp_ms) / 1000;
    
    xSemaphoreGive(safety_ctx.mutex);
    
    return ESP_OK;
}

esp_err_t safety_reset_error(void) {
    if (!safety_ctx.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    
    xSemaphoreTake(safety_ctx.mutex, portMAX_DELAY);
    
    // Galima reset tik jei ne emergency ir temperatÅ«ros normalios
    if (safety_ctx.emergency_active) {
        ESP_LOGW(TAG, "Cannot reset - emergency active");
        xSemaphoreGive(safety_ctx.mutex);
        return ESP_ERR_INVALID_STATE;
    }
    
    ESP_LOGI(TAG, "Resetting error state");
    
    safety_ctx.state = SAFETY_STATE_OK;
    safety_ctx.last_error = SAFETY_ERROR_NONE;
    safety_ctx.emergency_active = false;
    
    // Callback
    if (safety_ctx.config.on_recovery != NULL) {
        safety_ctx.config.on_recovery();
    }
    
    xSemaphoreGive(safety_ctx.mutex);
    
    return ESP_OK;
}

const char* safety_error_to_string(safety_error_t error) {
    switch(error) {
        case SAFETY_ERROR_NONE: return "No error";
        case SAFETY_ERROR_TEMP_OVERHEAT: return "Temperature overheat";
        case SAFETY_ERROR_TEMP_RATE_EXCEED: return "Temperature rate exceeded";
        case SAFETY_ERROR_SENSOR_FAILURE: return "Sensor failure";
        case SAFETY_ERROR_SENSOR_MISMATCH: return "Sensor mismatch";
        case SAFETY_ERROR_SENSOR_TIMEOUT: return "Sensor timeout";
        case SAFETY_ERROR_SSR_FAILURE: return "SSR failure";
        case SAFETY_ERROR_SSR_STUCK_ON: return "SSR stuck on";
        case SAFETY_ERROR_COOLING_FAN_FAILURE: return "Cooling fan failure";
        case SAFETY_ERROR_WATCHDOG_TIMEOUT: return "Watchdog timeout";
        case SAFETY_ERROR_PROFILE_INVALID: return "Profile invalid";
        case SAFETY_ERROR_SYSTEM_FAULT: return "System fault";
        default: return "Unknown error";
    }
}

const char* safety_state_to_string(safety_state_t state) {
    switch(state) {
        case SAFETY_STATE_UNINITIALIZED: return "Uninitialized";
        case SAFETY_STATE_OK: return "OK";
        case SAFETY_STATE_WARNING: return "Warning";
        case SAFETY_STATE_ERROR: return "Error";
        case SAFETY_STATE_CRITICAL: return "Critical";
        case SAFETY_STATE_EMERGENCY_STOP: return "Emergency Stop";
        case SAFETY_STATE_COOLING_DOWN: return "Cooling Down";
        case SAFETY_STATE_SAFE: return "Safe";
        default: return "Unknown";
    }
}

void safety_register_ssr_output(uint8_t ssr_id, uint16_t output) {
    if (!safety_ctx.initialized || ssr_id >= REFLOW_MAX_PLATES) {
        return;
    }
    
    xSemaphoreTake(safety_ctx.mutex, portMAX_DELAY);
    safety_ctx.ssr_outputs[ssr_id] = output;
    xSemaphoreGive(safety_ctx.mutex);
}

void safety_test_emergency(void) {
    ESP_LOGW(TAG, "TEST: Triggering emergency shutdown");
    safety_emergency_shutdown();
}

void safety_deinit(void) {
    if (!safety_ctx.initialized) {
        return;
    }
    
    ESP_LOGI(TAG, "Deinitializing safety system");
    
    if (safety_ctx.mutex) {
        vSemaphoreDelete(safety_ctx.mutex);
        safety_ctx.mutex = NULL;
    }
    
    safety_ctx.initialized = false;
}

// ============================================================================
// INTERNAL HELPER FUNCTIONS
// ============================================================================

static void trigger_alarm(safety_error_t error, safety_state_t new_state) {
    safety_ctx.last_error = error;
    safety_ctx.state = new_state;
    safety_ctx.error_timestamp_ms = esp_timer_get_time() / 1000;
    
    // Update stats
    if (new_state == SAFETY_STATE_WARNING) {
        safety_ctx.stats.warning_count++;
    } else if (new_state == SAFETY_STATE_ERROR) {
        safety_ctx.stats.error_count++;
    } else if (new_state == SAFETY_STATE_CRITICAL) {
        safety_ctx.stats.critical_count++;
    }
    
    safety_ctx.stats.last_error_time_ms = safety_ctx.error_timestamp_ms;
    safety_ctx.stats.current_state = new_state;
    safety_ctx.stats.last_error = error;
    
    // Log error
    log_error(error);
    
    // Sound alarm
    if (safety_ctx.config.sound_alarms) {
        if (new_state == SAFETY_STATE_CRITICAL) {
            buzzer_pattern(5);  // 5 fast beeps
        } else if (new_state == SAFETY_STATE_ERROR) {
            buzzer_pattern(3);  // 3 beeps
        } else if (new_state == SAFETY_STATE_WARNING) {
            buzzer_beep(1500, 200);  // Single beep
        }
    }
    
    // Call callbacks
    if (new_state == SAFETY_STATE_WARNING && safety_ctx.config.on_warning) {
        safety_ctx.config.on_warning(error);
    } else if (new_state == SAFETY_STATE_ERROR && safety_ctx.config.on_error) {
        safety_ctx.config.on_error(error);
    } else if (new_state == SAFETY_STATE_CRITICAL && safety_ctx.config.on_critical) {
        safety_ctx.config.on_critical(error);
    }
}

static void buzzer_beep(uint16_t freq_hz, uint32_t duration_ms) {
    if (safety_ctx.config.buzzer_pin == GPIO_NUM_NC) {
        return;
    }
    
    // Set frequency
    ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_2, freq_hz);
    
    // 50% duty cycle
    ledc_set_duty(LEDC_LOW_SPEED_MODE, safety_ctx.buzzer_channel, 512);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, safety_ctx.buzzer_channel);
    
    vTaskDelay(pdMS_TO_TICKS(duration_ms));
    
    // Turn off
    ledc_set_duty(LEDC_LOW_SPEED_MODE, safety_ctx.buzzer_channel, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, safety_ctx.buzzer_channel);
}

static void buzzer_pattern(uint8_t beep_count) {
    for (int i = 0; i < beep_count; i++) {
        buzzer_beep(2000, 100);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static float calculate_temp_rate(uint8_t sensor_id) {
    if (!safety_ctx.temp_history_full || sensor_id >= REFLOW_MAX_PLATES) {
        return 0.0f;
    }
    
    // Calculate rate over last 10 samples (assume 100ms between samples = 1 second)
    int oldest_idx = safety_ctx.temp_history_index;
    int newest_idx = (safety_ctx.temp_history_index + 9) % 10;
    
    float temp_old = safety_ctx.temp_history[sensor_id][oldest_idx];
    float temp_new = safety_ctx.temp_history[sensor_id][newest_idx];
    
    float rate = temp_new - temp_old;  // °C/second
    
    return rate;
}

static bool check_sensor_agreement(const float *temps, uint8_t count) {
    if (count < 2) {
        return true;  // Can't compare single sensor
    }
    
    // Check if any two sensors differ by more than threshold
    for (int i = 0; i < count; i++) {
        for (int j = i + 1; j < count; j++) {
            float diff = fabs(temps[i] - temps[j]);
            if (diff > safety_ctx.config.sensor_diff_max) {
                ESP_LOGW(TAG, "Sensor mismatch: Sensor %d=%.1f°C, Sensor %d=%.1f°C (diff=%.1f°C)",
                         i, temps[i], j, temps[j], diff);
                return false;
            }
        }
    }
    
    return true;
}

static void log_error(safety_error_t error) {
    const char* error_str = safety_error_to_string(error);
    ESP_LOGE(TAG, "Safety error: %s", error_str);
}