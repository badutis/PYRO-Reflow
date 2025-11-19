#include "ssr.h"
#include "reflow_config.h"  // âœ… GERAI!
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <string.h>

static const char *TAG = "SSR";

// ============================================================================
// INTERNAL STATE
// ============================================================================

typedef struct {
    ssr_config_t config;
    ssr_state_t state;
    
    uint16_t current_output;
    uint16_t target_output;
    
    uint32_t total_on_time_ms;
    uint32_t last_on_time_ms;
    uint32_t cycle_count;
    uint32_t last_change_ms;
    
    bool is_active;
    bool emergency_stop;
    
} ssr_context_t;

static struct {
    ssr_context_t ssrs[REFLOW_MAX_PLATES]  // Support up to 6 SSRs;
    SemaphoreHandle_t mutex;
    TaskHandle_t ramp_task_handle;
    bool initialized;
} ssr_driver = {0};

// ============================================================================
// FORWARD DECLARATIONS
// ============================================================================

static void ssr_ramp_task(void *pvParameters);
static esp_err_t ssr_write_pwm(ssr_id_t ssr_id, uint16_t value);
static void ssr_update_stats(ssr_id_t ssr_id);

// ============================================================================
// PUBLIC API IMPLEMENTATION
// ============================================================================

esp_err_t ssr_init(void) {
    if (ssr_driver.initialized) {
        ESP_LOGW(TAG, "Already initialized");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Initializing SSR driver...");
    
    // âœ… Sukurti mutex
    ssr_driver.mutex = xSemaphoreCreateMutex();
    if (ssr_driver.mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }
    
    // âœ… PWM timer config - naudoja reflow_config.h vertes
    ledc_timer_config_t timer_conf = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = REFLOW_PWM_RESOLUTION,
        .timer_num = REFLOW_PWM_TIMER,
        .freq_hz = REFLOW_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    
    esp_err_t ret = ledc_timer_config(&timer_conf);  // âœ… PATAISYTA
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LEDC timer config failed: %s", esp_err_to_name(ret));
        vSemaphoreDelete(ssr_driver.mutex);
        return ret;
    }
    
    // âœ… Inicializuoti kiekvienÄ… SSR
    for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
        ssr_context_t *ssr = &ssr_driver.ssrs[i];
        
        // Configure based on ID
        // NOTE: GPIO pins for HP3-HP6 will be configured in Phase 2
        if (i == 0) {  // SSR_FRONT / HP1
            ssr->config.gpio_pin = REFLOW_SSR_FRONT_PIN;
            ssr->config.pwm_channel = REFLOW_SSR_FRONT_PWM_CHANNEL;
            ssr->config.name = "HP1";
        } else if (i == 1) {  // SSR_REAR / HP2
            ssr->config.gpio_pin = REFLOW_SSR_REAR_PIN;
            ssr->config.pwm_channel = REFLOW_SSR_REAR_PWM_CHANNEL;
            ssr->config.name = "HP2";
        } else if (i == 2) {  // HP3 - Placeholder
            ssr->config.gpio_pin = GPIO_NUM_16;  // TODO: Phase 2
            ssr->config.pwm_channel = 2;
            ssr->config.name = "HP3";
        } else if (i == 3) {  // HP4 - Placeholder
            ssr->config.gpio_pin = GPIO_NUM_17;  // TODO: Phase 2
            ssr->config.pwm_channel = 3;
            ssr->config.name = "HP4";
        } else if (i == 4) {  // HP5 - Placeholder
            ssr->config.gpio_pin = GPIO_NUM_25;  // TODO: Phase 2
            ssr->config.pwm_channel = 4;
            ssr->config.name = "HP5";
        } else if (i == 5) {  // HP6 - Placeholder
            ssr->config.gpio_pin = GPIO_NUM_26;  // TODO: Phase 2
            ssr->config.pwm_channel = 5;
            ssr->config.name = "HP6";
        }
        
        // âœ… Default config values iÅ¡ reflow_config.h
        ssr->config.max_output = REFLOW_SSR_MAX_OUTPUT;
        ssr->config.enable_ramping = true;
        ssr->config.ramp_step = REFLOW_SSR_RAMP_STEP;
        
        // âœ… KonfigÅ«ruoti LEDC kanalÄ…
        ledc_channel_config_t ledc_channel = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = ssr->config.pwm_channel,
            .timer_sel = REFLOW_PWM_TIMER,  // âœ… PATAISYTA
            .intr_type = LEDC_INTR_DISABLE,
            .gpio_num = ssr->config.gpio_pin,
            .duty = 0,
            .hpoint = 0
        };
        
        ret = ledc_channel_config(&ledc_channel);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "LEDC channel %d config failed: %s",
                     i, esp_err_to_name(ret));
            ssr_deinit();
            return ret;
        }
        
        // âœ… Inicializuoti bÅ«senÄ…
        ssr->state = SSR_STATE_IDLE;
        ssr->current_output = 0;
        ssr->target_output = 0;
        ssr->total_on_time_ms = 0;
        ssr->last_on_time_ms = 0;
        ssr->cycle_count = 0;
        ssr->last_change_ms = esp_timer_get_time() / 1000;
        ssr->is_active = false;
        ssr->emergency_stop = false;
        
        // âœ… UÅ¾tikrinti kad SSR iÅ¡jungtas
        ssr_write_pwm(i, 0);
        
        ESP_LOGI(TAG, "SSR %d [%s] initialized: GPIO%d, CH%d, Max=%d",
                 i, ssr->config.name, ssr->config.gpio_pin,
                 ssr->config.pwm_channel, ssr->config.max_output);
    }
    
    // âœ… Sukurti ramping task
    BaseType_t task_ret = xTaskCreate(
        ssr_ramp_task,
        "ssr_ramp",
        2048,
        NULL,
        5,  // High priority
        &ssr_driver.ramp_task_handle
    );
    
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create ramp task");
        ssr_deinit();
        return ESP_FAIL;
    }
    
    ssr_driver.initialized = true;
    ESP_LOGI(TAG, "SSR driver initialized successfully");
    
    return ESP_OK;
}

esp_err_t ssr_set_output(ssr_id_t ssr_id, uint16_t output) {
    if (!ssr_driver.initialized || ssr_id >= REFLOW_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(ssr_driver.mutex, portMAX_DELAY);
    
    ssr_context_t *ssr = &ssr_driver.ssrs[ssr_id];
    
    // âœ… Patikrinti emergency stop
    if (ssr->emergency_stop) {
        ESP_LOGW(TAG, "SSR %d in emergency stop - rejecting output request", ssr_id);
        xSemaphoreGive(ssr_driver.mutex);
        return ESP_ERR_INVALID_STATE;
    }
    
    // âœ… Limituoti output pagal max_output
    if (output > ssr->config.max_output) {
        ESP_LOGD(TAG, "SSR %d output %d clamped to max %d",
                 ssr_id, output, ssr->config.max_output);
        output = ssr->config.max_output;
    }
    
    // âœ… Nustatyti target
    ssr->target_output = output;
    
    // âœ… Jei ramping disabled, nedelsiant nustatyti output
    if (!ssr->config.enable_ramping) {
        ssr->current_output = output;
        ssr_write_pwm(ssr_id, output);
        ssr->state = (output > 0) ? SSR_STATE_ACTIVE : SSR_STATE_IDLE;
    } else {
        // Ramping enabled, nustatyti bÅ«senÄ…
        if (output > ssr->current_output) {
            ssr->state = SSR_STATE_RAMPING_UP;
        } else if (output < ssr->current_output) {
            ssr->state = SSR_STATE_RAMPING_DOWN;
        } else {
            ssr->state = (output > 0) ? SSR_STATE_ACTIVE : SSR_STATE_IDLE;
        }
    }
    
    ssr_update_stats(ssr_id);
    
    xSemaphoreGive(ssr_driver.mutex);
    
    return ESP_OK;
}

esp_err_t ssr_set_output_percent(ssr_id_t ssr_id, float percent) {
    if (percent < 0.0f) percent = 0.0f;
    if (percent > 100.0f) percent = 100.0f;
    
    // âœ… Naudoti REFLOW_SSR_MAX_OUTPUT iÅ¡ config
    uint16_t output = (uint16_t)((percent / 100.0f) * REFLOW_SSR_MAX_OUTPUT);
    
    return ssr_set_output(ssr_id, output);
}

uint16_t ssr_get_output(ssr_id_t ssr_id) {
    if (!ssr_driver.initialized || ssr_id >= REFLOW_MAX_PLATES) {
        return 0;
    }
    
    xSemaphoreTake(ssr_driver.mutex, portMAX_DELAY);
    uint16_t output = ssr_driver.ssrs[ssr_id].current_output;
    xSemaphoreGive(ssr_driver.mutex);
    
    return output;
}

float ssr_get_duty_percent(ssr_id_t ssr_id) {
    if (!ssr_driver.initialized || ssr_id >= REFLOW_MAX_PLATES) {
        return 0.0f;
    }
    
    xSemaphoreTake(ssr_driver.mutex, portMAX_DELAY);
    // âœ… PATAISYTA
    float percent = (float)ssr_driver.ssrs[ssr_id].current_output / REFLOW_SSR_MAX_OUTPUT * 100.0f;
    xSemaphoreGive(ssr_driver.mutex);
    
    return percent;
}

esp_err_t ssr_set_ramping(ssr_id_t ssr_id, bool enable) {
    if (!ssr_driver.initialized || ssr_id >= REFLOW_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(ssr_driver.mutex, portMAX_DELAY);
    ssr_driver.ssrs[ssr_id].config.enable_ramping = enable;
    xSemaphoreGive(ssr_driver.mutex);
    
    ESP_LOGI(TAG, "SSR %d ramping %s", ssr_id, enable ? "enabled" : "disabled");
    
    return ESP_OK;
}

esp_err_t ssr_set_ramp_params(ssr_id_t ssr_id, uint16_t step_size,
                               uint32_t interval_ms) {
    if (!ssr_driver.initialized || ssr_id >= REFLOW_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(ssr_driver.mutex, portMAX_DELAY);
    ssr_driver.ssrs[ssr_id].config.ramp_step = step_size;
    xSemaphoreGive(ssr_driver.mutex);
    
    ESP_LOGI(TAG, "SSR %d ramp params: step=%d, interval=%lu ms",
             ssr_id, step_size, interval_ms);
    
    return ESP_OK;
}

esp_err_t ssr_set_max_output(ssr_id_t ssr_id, uint16_t max_output) {
    if (!ssr_driver.initialized || ssr_id >= REFLOW_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    // âœ… PATAISYTA
    if (max_output > REFLOW_SSR_MAX_OUTPUT) {
        max_output = REFLOW_SSR_MAX_OUTPUT;
    }
    
    xSemaphoreTake(ssr_driver.mutex, portMAX_DELAY);
    ssr_driver.ssrs[ssr_id].config.max_output = max_output;
    xSemaphoreGive(ssr_driver.mutex);
    
    ESP_LOGI(TAG, "SSR %d max output set to %d", ssr_id, max_output);
    
    return ESP_OK;
}

esp_err_t ssr_force_off(ssr_id_t ssr_id) {
    if (!ssr_driver.initialized || ssr_id >= REFLOW_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(ssr_driver.mutex, portMAX_DELAY);
    
    ssr_context_t *ssr = &ssr_driver.ssrs[ssr_id];
    
    ssr->current_output = 0;
    ssr->target_output = 0;
    ssr->state = SSR_STATE_OFF;
    ssr_write_pwm(ssr_id, 0);
    
    xSemaphoreGive(ssr_driver.mutex);
    
    ESP_LOGI(TAG, "SSR %d forced OFF", ssr_id);
    
    return ESP_OK;
}

void ssr_emergency_shutdown(void) {
    // Thread-safe, galima kviesti iÅ¡ bet kurio konteksto
    ESP_LOGE(TAG, "âš ï¸  EMERGENCY SHUTDOWN - All SSR OFF âš ï¸");
    
    for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
        // Direct hardware write, bypass mutex (emergency!)
        ledc_set_duty(LEDC_LOW_SPEED_MODE,
                     ssr_driver.ssrs[i].config.pwm_channel, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE,
                        ssr_driver.ssrs[i].config.pwm_channel);
        
        ssr_driver.ssrs[i].emergency_stop = true;
        ssr_driver.ssrs[i].state = SSR_STATE_EMERGENCY_OFF;
        ssr_driver.ssrs[i].current_output = 0;
        ssr_driver.ssrs[i].target_output = 0;
    }
}

ssr_state_t ssr_get_state(ssr_id_t ssr_id) {
    if (!ssr_driver.initialized || ssr_id >= REFLOW_MAX_PLATES) {
        return SSR_STATE_ERROR;
    }
    
    xSemaphoreTake(ssr_driver.mutex, portMAX_DELAY);
    ssr_state_t state = ssr_driver.ssrs[ssr_id].state;
    xSemaphoreGive(ssr_driver.mutex);
    
    return state;
}

esp_err_t ssr_get_stats(ssr_id_t ssr_id, ssr_stats_t *stats) {
    if (!ssr_driver.initialized || ssr_id >= REFLOW_MAX_PLATES || stats == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(ssr_driver.mutex, portMAX_DELAY);
    
    ssr_context_t *ssr = &ssr_driver.ssrs[ssr_id];
    
    stats->state = ssr->state;
    stats->current_output = ssr->current_output;
    stats->target_output = ssr->target_output;
    // âœ… PATAISYTA
    stats->duty_percent = (float)ssr->current_output / REFLOW_SSR_MAX_OUTPUT * 100.0f;
    stats->total_on_time_ms = ssr->total_on_time_ms;
    stats->cycle_count = ssr->cycle_count;
    stats->last_change_ms = ssr->last_change_ms;
    stats->is_active = ssr->is_active;
    
    xSemaphoreGive(ssr_driver.mutex);
    
    return ESP_OK;
}

esp_err_t ssr_reset_stats(ssr_id_t ssr_id) {
    if (!ssr_driver.initialized || ssr_id >= REFLOW_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(ssr_driver.mutex, portMAX_DELAY);
    
    ssr_driver.ssrs[ssr_id].total_on_time_ms = 0;
    ssr_driver.ssrs[ssr_id].cycle_count = 0;
    
    xSemaphoreGive(ssr_driver.mutex);
    
    return ESP_OK;
}

bool ssr_is_active(ssr_id_t ssr_id) {
    if (!ssr_driver.initialized || ssr_id >= REFLOW_MAX_PLATES) {
        return false;
    }
    
    xSemaphoreTake(ssr_driver.mutex, portMAX_DELAY);
    bool active = ssr_driver.ssrs[ssr_id].is_active;
    xSemaphoreGive(ssr_driver.mutex);
    
    return active;
}

esp_err_t ssr_test_pattern(ssr_id_t ssr_id) {
    if (!ssr_driver.initialized || ssr_id >= REFLOW_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    ESP_LOGI(TAG, "Running test pattern on SSR %d", ssr_id);
    
    // Ramp up to 50%
    ssr_set_output_percent(ssr_id, 50.0f);
    vTaskDelay(pdMS_TO_TICKS(5000));
    
    // Down to 25%
    ssr_set_output_percent(ssr_id, 25.0f);
    vTaskDelay(pdMS_TO_TICKS(3000));
    
    // Off
    ssr_set_output(ssr_id, 0);
    
    ESP_LOGI(TAG, "Test pattern complete");
    
    return ESP_OK;
}

const char* ssr_state_to_string(ssr_state_t state) {
    switch(state) {
        case SSR_STATE_UNINITIALIZED: return "Uninitialized";
        case SSR_STATE_OFF: return "Off";
        case SSR_STATE_IDLE: return "Idle";
        case SSR_STATE_RAMPING_UP: return "Ramping Up";
        case SSR_STATE_ACTIVE: return "Active";
        case SSR_STATE_RAMPING_DOWN: return "Ramping Down";
        case SSR_STATE_EMERGENCY_OFF: return "Emergency Off";
        case SSR_STATE_ERROR: return "Error";
        default: return "Unknown";
    }
}

void ssr_deinit(void) {
    if (!ssr_driver.initialized) {
        return;
    }
    
    ESP_LOGI(TAG, "Deinitializing SSR driver");
    
    // IÅ¡jungti visus SSR
    for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
        ssr_force_off(i);
    }
    
    // Sustabdyti ramp task
    if (ssr_driver.ramp_task_handle) {
        vTaskDelete(ssr_driver.ramp_task_handle);
        ssr_driver.ramp_task_handle = NULL;
    }
    
    // IÅ¡trinti mutex
    if (ssr_driver.mutex) {
        vSemaphoreDelete(ssr_driver.mutex);
        ssr_driver.mutex = NULL;
    }
    
    ssr_driver.initialized = false;
}

// ============================================================================
// INTERNAL FUNCTIONS
// ============================================================================

static void ssr_ramp_task(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    ESP_LOGI(TAG, "SSR ramp task started");
    
    while(1) {
        xSemaphoreTake(ssr_driver.mutex, portMAX_DELAY);
        
        for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
            ssr_context_t *ssr = &ssr_driver.ssrs[i];
            
            if (!ssr->config.enable_ramping) {
                continue;
            }
            
            if (ssr->state == SSR_STATE_RAMPING_UP) {
                // Kilti link target
                if (ssr->current_output < ssr->target_output) {
                    uint16_t new_output = ssr->current_output + ssr->config.ramp_step;
                    if (new_output > ssr->target_output) {
                        new_output = ssr->target_output;
                    }
                    ssr->current_output = new_output;
                    ssr_write_pwm(i, new_output);
                    
                    if (ssr->current_output >= ssr->target_output) {
                        ssr->state = SSR_STATE_ACTIVE;
                    }
                }
            } else if (ssr->state == SSR_STATE_RAMPING_DOWN) {
                // Kristi link target
                if (ssr->current_output > ssr->target_output) {
                    int32_t new_output = (int32_t)ssr->current_output - ssr->config.ramp_step;
                    if (new_output < (int32_t)ssr->target_output) {
                        new_output = ssr->target_output;
                    }
                    if (new_output < 0) {
                        new_output = 0;
                    }
                    ssr->current_output = (uint16_t)new_output;
                    ssr_write_pwm(i, ssr->current_output);
                    
                    if (ssr->current_output <= ssr->target_output) {
                        ssr->state = (ssr->current_output > 0) ?
                                    SSR_STATE_ACTIVE : SSR_STATE_IDLE;
                    }
                }
            }
            
            ssr_update_stats(i);
        }
        
        xSemaphoreGive(ssr_driver.mutex);
        
        // âœ… PATAISYTA - naudoti reflow_config.h vertÄ™
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(REFLOW_SSR_RAMP_INTERVAL_MS));
    }
}

static esp_err_t ssr_write_pwm(ssr_id_t ssr_id, uint16_t value) {
    if (ssr_id >= REFLOW_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    ssr_context_t *ssr = &ssr_driver.ssrs[ssr_id];
    
    esp_err_t ret = ledc_set_duty(LEDC_LOW_SPEED_MODE,
                                   ssr->config.pwm_channel,
                                   value);
    if (ret == ESP_OK) {
        ret = ledc_update_duty(LEDC_LOW_SPEED_MODE,
                              ssr->config.pwm_channel);
    }
    
    return ret;
}

static void ssr_update_stats(ssr_id_t ssr_id) {
    ssr_context_t *ssr = &ssr_driver.ssrs[ssr_id];
    
    uint32_t now_ms = esp_timer_get_time() / 1000;
    
    // Update active status
    bool was_active = ssr->is_active;
    ssr->is_active = (ssr->current_output > 0);
    
    // Cycle count
    if (!was_active && ssr->is_active) {
        ssr->cycle_count++;
        ssr->last_on_time_ms = now_ms;
    }
    
    // ON time accumulation
    if (ssr->is_active && was_active) {
        uint32_t delta = now_ms - ssr->last_change_ms;
        ssr->total_on_time_ms += delta;
    }
    
    ssr->last_change_ms = now_ms;
}
