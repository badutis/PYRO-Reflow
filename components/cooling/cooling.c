#include "cooling.h"
#include "reflow_config.h"
#include "esp_log.h"
#include "driver/ledc.h"
#include <string.h>

static const char *TAG = "COOLING";

// ============================================================================
// INTERNAL STATE
// ============================================================================

static struct {
    // Hardware config
    gpio_num_t gpio_pin;
    uint8_t pwm_channel;
    uint16_t max_duty;
    
    // Auto mode thresholds
    float auto_low_temp;
    float auto_high_temp;
    
    // Current state
    cooling_mode_t mode;
    uint16_t current_duty;
    
    bool initialized;
    
} cooling_ctx = {0};

// ============================================================================
// INTERNAL HELPERS
// ============================================================================

/**
 * @brief Apply duty cycle to PWM hardware
 *
 * @param duty Duty cycle (0-4095)
 * @return ESP_OK or error
 */
static esp_err_t apply_duty(uint16_t duty) {
    if (!cooling_ctx.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    
    // Clamp to max
    if (duty > cooling_ctx.max_duty) {
        ESP_LOGW(TAG, "Duty clamped: %d -> %d", duty, cooling_ctx.max_duty);
        duty = cooling_ctx.max_duty;
    }
    
    // Set PWM duty
    esp_err_t ret = ledc_set_duty(LEDC_LOW_SPEED_MODE, cooling_ctx.pwm_channel, duty);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set duty: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ret = ledc_update_duty(LEDC_LOW_SPEED_MODE, cooling_ctx.pwm_channel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update duty: %s", esp_err_to_name(ret));
        return ret;
    }
    
    cooling_ctx.current_duty = duty;
    
    ESP_LOGD(TAG, "Fan duty set: %d / %d (%.1f%%)",
             duty, cooling_ctx.max_duty,
             (float)duty * 100.0f / cooling_ctx.max_duty);
    
    return ESP_OK;
}

// ============================================================================
// PUBLIC API IMPLEMENTATION
// ============================================================================

esp_err_t cooling_init(const cooling_config_t *config) {
    if (cooling_ctx.initialized) {
        ESP_LOGW(TAG, "Already initialized");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Initializing cooling fan...");
    
    // ✅ Use config or defaults from reflow_config.h
    if (config == NULL) {
        // Use defaults from reflow_config.h
        cooling_ctx.gpio_pin = REFLOW_COOLING_FAN_PIN;
        cooling_ctx.pwm_channel = REFLOW_COOLING_FAN_PWM_CHANNEL;
        cooling_ctx.max_duty = (1 << 12) - 1;  // 4095 for 12-bit
        cooling_ctx.auto_low_temp = REFLOW_TEMP_COOLING_THRESHOLD;
        cooling_ctx.auto_high_temp = 80.0f;  // Could be added to config
        
        ESP_LOGI(TAG, "Using default config: pin=%d, channel=%d",
                 cooling_ctx.gpio_pin, cooling_ctx.pwm_channel);
    } else {
        // Use provided config
        cooling_ctx.gpio_pin = config->pin;
        cooling_ctx.pwm_channel = config->pwm_channel;
        cooling_ctx.max_duty = config->max_duty;
        cooling_ctx.auto_low_temp = config->auto_low_temp;
        cooling_ctx.auto_high_temp = config->auto_high_temp;
        
        ESP_LOGI(TAG, "Using custom config: pin=%d, channel=%d",
                 cooling_ctx.gpio_pin, cooling_ctx.pwm_channel);
    }
    
    // ✅ Configure LEDC timer with values from reflow_config.h
    ledc_timer_config_t timer_conf = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = REFLOW_COOLING_PWM_RESOLUTION,
        .timer_num = REFLOW_COOLING_PWM_TIMER,
        .freq_hz = REFLOW_COOLING_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    
    esp_err_t ret = ledc_timer_config(&timer_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure timer: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // ✅ Configure LEDC channel
    ledc_channel_config_t channel_conf = {
        .gpio_num = cooling_ctx.gpio_pin,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = cooling_ctx.pwm_channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = REFLOW_COOLING_PWM_TIMER,
        .duty = 0,  // Start off
        .hpoint = 0
    };
    
    ret = ledc_channel_config(&channel_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure channel: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Initialize state
    cooling_ctx.mode = COOLING_MODE_OFF;
    cooling_ctx.current_duty = 0;
    cooling_ctx.initialized = true;
    
    ESP_LOGI(TAG, "Cooling fan initialized successfully");
    ESP_LOGI(TAG, "  Pin: %d, Channel: %d, Max duty: %d",
             cooling_ctx.gpio_pin, cooling_ctx.pwm_channel, cooling_ctx.max_duty);
    ESP_LOGI(TAG, "  Auto mode: %.1f°C (low) to %.1f°C (high)",
             cooling_ctx.auto_low_temp, cooling_ctx.auto_high_temp);
    
    return ESP_OK;
}

esp_err_t cooling_set_mode(cooling_mode_t mode) {
    if (!cooling_ctx.initialized) {
        ESP_LOGE(TAG, "Not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (mode > COOLING_MODE_AUTO) {
        ESP_LOGE(TAG, "Invalid mode: %d", mode);
        return ESP_ERR_INVALID_ARG;
    }
    
    cooling_ctx.mode = mode;
    
    ESP_LOGI(TAG, "Mode set to: %d", mode);
    
    // Apply mode immediately
    switch(mode) {
        case COOLING_MODE_OFF:
            return cooling_fan_off(), ESP_OK;
        case COOLING_MODE_LOW:
            return cooling_fan_low(), ESP_OK;
        case COOLING_MODE_HIGH:
            return cooling_fan_high(), ESP_OK;
        case COOLING_MODE_AUTO:
            // Auto mode - will be adjusted by cooling_auto_adjust()
            ESP_LOGI(TAG, "Auto mode - speed will adjust based on temperature");
            return ESP_OK;
        default:
            return ESP_ERR_INVALID_ARG;
    }
}

cooling_mode_t cooling_get_mode(void) {
    return cooling_ctx.mode;
}

esp_err_t cooling_set_speed(uint16_t duty) {
    if (!cooling_ctx.initialized) {
        ESP_LOGE(TAG, "Not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Only allow manual speed control when in OFF mode (manual)
    if (cooling_ctx.mode != COOLING_MODE_OFF) {
        ESP_LOGW(TAG, "Cannot set manual speed - fan in mode %d", cooling_ctx.mode);
        return ESP_ERR_INVALID_STATE;
    }
    
    return apply_duty(duty);
}

uint16_t cooling_get_speed(void) {
    if (!cooling_ctx.initialized) {
        return 0;
    }
    return cooling_ctx.current_duty;
}

void cooling_auto_adjust(float current_temp) {
    if (!cooling_ctx.initialized) {
        return;
    }
    
    // Only auto-adjust in AUTO mode
    if (cooling_ctx.mode != COOLING_MODE_AUTO) {
        return;
    }
    
    uint16_t target_duty;
    
    if (current_temp < cooling_ctx.auto_low_temp) {
        // Too cold - fan off
        target_duty = 0;
    } else if (current_temp >= cooling_ctx.auto_high_temp) {
        // Too hot - fan max
        target_duty = cooling_ctx.max_duty;
    } else {
        // Linear interpolation between low and high
        float temp_range = cooling_ctx.auto_high_temp - cooling_ctx.auto_low_temp;
        float temp_fraction = (current_temp - cooling_ctx.auto_low_temp) / temp_range;
        
        // Scale from 25% to 100% duty
        float duty_fraction = 0.25f + (temp_fraction * 0.75f);
        target_duty = (uint16_t)(duty_fraction * cooling_ctx.max_duty);
    }
    
    // Only update if changed significantly (reduce PWM updates)
    uint16_t duty_delta = (target_duty > cooling_ctx.current_duty) ?
                          (target_duty - cooling_ctx.current_duty) :
                          (cooling_ctx.current_duty - target_duty);
    
    if (duty_delta > 100) {  // ~2.5% change threshold
        ESP_LOGD(TAG, "Auto-adjust: %.1f°C -> duty %d (%.1f%%)",
                 current_temp, target_duty,
                 (float)target_duty * 100.0f / cooling_ctx.max_duty);
        
        apply_duty(target_duty);
    }
}

void cooling_fan_off(void) {
    if (cooling_ctx.initialized) {
        apply_duty(0);
        ESP_LOGI(TAG, "Fan OFF");
    }
}

void cooling_fan_low(void) {
    if (cooling_ctx.initialized) {
        uint16_t low_duty = cooling_ctx.max_duty / 4;  // 25%
        apply_duty(low_duty);
        ESP_LOGI(TAG, "Fan LOW (25%%)");
    }
}

void cooling_fan_high(void) {
    if (cooling_ctx.initialized) {
        uint16_t high_duty = (cooling_ctx.max_duty * 3) / 4;  // 75%
        apply_duty(high_duty);
        ESP_LOGI(TAG, "Fan HIGH (75%%)");
    }
}

void cooling_fan_max(void) {
    if (cooling_ctx.initialized) {
        apply_duty(cooling_ctx.max_duty);
        ESP_LOGI(TAG, "Fan MAX (100%%)");
    }
}

bool cooling_is_running(void) {
    if (!cooling_ctx.initialized) {
        return false;
    }
    return cooling_ctx.current_duty > 0;
}

void cooling_deinit(void) {
    if (!cooling_ctx.initialized) {
        return;
    }
    
    ESP_LOGI(TAG, "Deinitializing cooling fan");
    
    // Turn off fan
    cooling_fan_off();
    
    // Stop LEDC channel
    ledc_stop(LEDC_LOW_SPEED_MODE, cooling_ctx.pwm_channel, 0);
    
    cooling_ctx.initialized = false;
}
