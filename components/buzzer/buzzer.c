#include "buzzer.h"
#include "reflow_config.h"  // ✅ Pridėta
#include "esp_log.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include <string.h>

static const char *TAG = "BUZZER";

// ============================================================================
// INTERNAL STATE
// ============================================================================

static struct {
    // Configuration
    buzzer_config_t config;
    
    // State
    bool enabled;
    bool playing;
    uint8_t volume;             // 0-100%
    
    // Auto-stop timer
    TimerHandle_t stop_timer;
    
    bool initialized;
    
} buzzer_ctx = {0};

// ============================================================================
// FORWARD DECLARATIONS
// ============================================================================

static void stop_timer_callback(TimerHandle_t xTimer);
static esp_err_t apply_tone(uint32_t freq, uint32_t duty);

// ============================================================================
// PUBLIC API IMPLEMENTATION
// ============================================================================

esp_err_t buzzer_init(const buzzer_config_t *config) {
    if (buzzer_ctx.initialized) {
        ESP_LOGW(TAG, "Already initialized");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Initializing buzzer...");
    
    // ✅ Use config or defaults from reflow_config.h
    if (config == NULL) {
        buzzer_config_t default_cfg = BUZZER_CONFIG_DEFAULT();
        memcpy(&buzzer_ctx.config, &default_cfg, sizeof(buzzer_config_t));
        
        ESP_LOGI(TAG, "Using default config: pin=%d, channel=%d",
                 buzzer_ctx.config.pin, buzzer_ctx.config.pwm_channel);
    } else {
        memcpy(&buzzer_ctx.config, config, sizeof(buzzer_config_t));
        
        ESP_LOGI(TAG, "Using custom config: pin=%d, channel=%d",
                 buzzer_ctx.config.pin, buzzer_ctx.config.pwm_channel);
    }
    
    // ✅ Validate configuration
    if (buzzer_ctx.config.default_volume > 100) {
        ESP_LOGW(TAG, "Default volume clamped: %lu -> 100",
                 buzzer_ctx.config.default_volume);
        buzzer_ctx.config.default_volume = 100;
    }
    
    // ✅ Configure LEDC timer with values from reflow_config.h
    ledc_timer_config_t timer_conf = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = REFLOW_BUZZER_PWM_RESOLUTION,
        .timer_num = buzzer_ctx.config.pwm_timer,
        .freq_hz = 1000,  // Default, will change per tone
        .clk_cfg = LEDC_AUTO_CLK
    };
    
    esp_err_t ret = ledc_timer_config(&timer_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure timer: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // ✅ Configure LEDC channel
    ledc_channel_config_t channel_conf = {
        .gpio_num = buzzer_ctx.config.pin,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = buzzer_ctx.config.pwm_channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = buzzer_ctx.config.pwm_timer,
        .duty = 0,  // Start silent
        .hpoint = 0
    };
    
    ret = ledc_channel_config(&channel_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure channel: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // ✅ Create stop timer
    buzzer_ctx.stop_timer = xTimerCreate(
        "buzzer_stop",
        pdMS_TO_TICKS(100),
        pdFALSE,  // One-shot
        NULL,
        stop_timer_callback
    );
    
    if (buzzer_ctx.stop_timer == NULL) {
        ESP_LOGE(TAG, "Failed to create timer");
        return ESP_ERR_NO_MEM;
    }
    
    // ✅ Initialize state
    buzzer_ctx.enabled = true;
    buzzer_ctx.playing = false;
    buzzer_ctx.volume = buzzer_ctx.config.default_volume;
    
    buzzer_ctx.initialized = true;
    
    ESP_LOGI(TAG, "Buzzer initialized successfully");
    ESP_LOGI(TAG, "  Pin: %d, Channel: %d, Max duty: %d",
             buzzer_ctx.config.pin,
             buzzer_ctx.config.pwm_channel,
             buzzer_ctx.config.max_duty);
    ESP_LOGI(TAG, "  Volume: %d%%", buzzer_ctx.volume);
    
    // ✅ Test beep
    buzzer_tick();
    
    return ESP_OK;
}

esp_err_t buzzer_tone(uint32_t freq, uint32_t duration_ms) {
    if (!buzzer_ctx.initialized) {
        ESP_LOGE(TAG, "Not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Calculate duty based on current volume
    uint32_t duty = (buzzer_ctx.config.max_duty * buzzer_ctx.volume) / 100;
    
    return buzzer_tone_duty(freq, duty, duration_ms);
}

esp_err_t buzzer_tone_duty(uint32_t freq, uint32_t duty, uint32_t duration_ms) {
    if (!buzzer_ctx.initialized) {
        ESP_LOGE(TAG, "Not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (!buzzer_ctx.enabled) {
        ESP_LOGD(TAG, "Buzzer disabled - ignoring tone");
        return ESP_OK;
    }
    
    // Stop any previous timer
    xTimerStop(buzzer_ctx.stop_timer, 0);
    
    if (freq == 0) {
        // Stop buzzer
        buzzer_stop();
        return ESP_OK;
    }
    
    // Apply tone
    esp_err_t ret = apply_tone(freq, duty);
    if (ret != ESP_OK) {
        return ret;
    }
    
    buzzer_ctx.playing = true;
    
    ESP_LOGD(TAG, "Tone: %lu Hz, duty: %lu, duration: %lu ms", freq, duty, duration_ms);
    
    // Set auto-stop timer if duration specified
    if (duration_ms > 0) {
        xTimerChangePeriod(buzzer_ctx.stop_timer, pdMS_TO_TICKS(duration_ms), 0);
        xTimerStart(buzzer_ctx.stop_timer, 0);
    }
    
    return ESP_OK;
}

esp_err_t buzzer_play_pattern(buzzer_pattern_t pattern) {
    if (!buzzer_ctx.initialized) {
        ESP_LOGE(TAG, "Not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (!buzzer_ctx.enabled) {
        ESP_LOGD(TAG, "Buzzer disabled - ignoring pattern");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Playing pattern: %d", pattern);
    
    esp_err_t ret = ESP_OK;
    
    switch(pattern) {
        case BUZZER_PATTERN_BEEP:
            ret = buzzer_tone(BUZZER_TONE_BEEP, 100);
            break;
            
        case BUZZER_PATTERN_DOUBLE_BEEP:
            ret = buzzer_tone(BUZZER_TONE_BEEP, 100);
            vTaskDelay(pdMS_TO_TICKS(150));
            ret = buzzer_tone(BUZZER_TONE_BEEP, 100);
            break;
            
        case BUZZER_PATTERN_TRIPLE_BEEP:
            for (int i = 0; i < 3; i++) {
                ret = buzzer_tone(BUZZER_TONE_BEEP, 100);
                if (ret != ESP_OK) break;
                vTaskDelay(pdMS_TO_TICKS(150));
            }
            break;
            
        case BUZZER_PATTERN_SUCCESS:
            // Rising tone
            ret = buzzer_tone(BUZZER_TONE_MEDIUM, 100);
            if (ret != ESP_OK) break;
            vTaskDelay(pdMS_TO_TICKS(120));
            ret = buzzer_tone(BUZZER_TONE_HIGH, 200);
            break;
            
        case BUZZER_PATTERN_ERROR:
            // Falling tone with repeats
            for (int i = 0; i < 3; i++) {
                ret = buzzer_tone(BUZZER_TONE_HIGH, 100);
                if (ret != ESP_OK) break;
                vTaskDelay(pdMS_TO_TICKS(120));
                ret = buzzer_tone(BUZZER_TONE_LOW, 100);
                if (ret != ESP_OK) break;
                vTaskDelay(pdMS_TO_TICKS(120));
            }
            break;
            
        case BUZZER_PATTERN_WARNING:
            // Alternating tones
            ret = buzzer_tone(BUZZER_TONE_WARNING, 200);
            if (ret != ESP_OK) break;
            vTaskDelay(pdMS_TO_TICKS(220));
            ret = buzzer_tone(BUZZER_TONE_WARNING + 200, 200);
            break;
            
        case BUZZER_PATTERN_COMPLETE:
            // Profile complete melody (from original Arduino)
            ret = buzzer_tone(BUZZER_TONE_SUCCESS, 2000);
            break;
            
        case BUZZER_PATTERN_EMERGENCY:
            // Loud pulsing alarm
            for (int i = 0; i < 5; i++) {
                // Max volume for emergency
                ret = buzzer_tone_duty(BUZZER_TONE_HIGH, buzzer_ctx.config.max_duty, 200);
                if (ret != ESP_OK) break;
                vTaskDelay(pdMS_TO_TICKS(220));
            }
            break;
            
        case BUZZER_PATTERN_TICK:
            // Very short tick (encoder feedback)
            ret = buzzer_tone(BUZZER_TONE_BEEP, 20);
            break;
            
        default:
            ESP_LOGW(TAG, "Unknown pattern: %d", pattern);
            ret = buzzer_beep(100);
            break;
    }
    
    return ret;
}

esp_err_t buzzer_beep(uint32_t duration_ms) {
    return buzzer_tone(BUZZER_TONE_BEEP, duration_ms);
}

esp_err_t buzzer_tick(void) {
    return buzzer_play_pattern(BUZZER_PATTERN_TICK);
}

void buzzer_stop(void) {
    if (!buzzer_ctx.initialized) {
        return;
    }
    
    // Stop timer
    xTimerStop(buzzer_ctx.stop_timer, 0);
    
    // Stop PWM
    ledc_set_duty(LEDC_LOW_SPEED_MODE, buzzer_ctx.config.pwm_channel, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, buzzer_ctx.config.pwm_channel);
    
    buzzer_ctx.playing = false;
    
    ESP_LOGD(TAG, "Buzzer stopped");
}

bool buzzer_is_playing(void) {
    if (!buzzer_ctx.initialized) {
        return false;
    }
    return buzzer_ctx.playing;
}

esp_err_t buzzer_set_volume(uint8_t volume) {
    if (!buzzer_ctx.initialized) {
        ESP_LOGE(TAG, "Not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (volume > 100) {
        ESP_LOGW(TAG, "Volume clamped: %d -> 100", volume);
        volume = 100;
    }
    
    buzzer_ctx.volume = volume;
    
    ESP_LOGI(TAG, "Volume set to %d%%", volume);
    
    return ESP_OK;
}

uint8_t buzzer_get_volume(void) {
    if (!buzzer_ctx.initialized) {
        return 0;
    }
    return buzzer_ctx.volume;
}

void buzzer_enable(bool enable) {
    if (!buzzer_ctx.initialized) {
        return;
    }
    
    buzzer_ctx.enabled = enable;
    
    if (!enable) {
        buzzer_stop();
    }
    
    ESP_LOGI(TAG, "Buzzer %s", enable ? "enabled" : "disabled");
}

bool buzzer_is_enabled(void) {
    if (!buzzer_ctx.initialized) {
        return false;
    }
    return buzzer_ctx.enabled;
}

void buzzer_deinit(void) {
    if (!buzzer_ctx.initialized) {
        return;
    }
    
    ESP_LOGI(TAG, "Deinitializing buzzer");
    
    buzzer_stop();
    
    if (buzzer_ctx.stop_timer) {
        xTimerDelete(buzzer_ctx.stop_timer, 0);
        buzzer_ctx.stop_timer = NULL;
    }
    
    ledc_stop(LEDC_LOW_SPEED_MODE, buzzer_ctx.config.pwm_channel, 0);
    
    buzzer_ctx.initialized = false;
}

// ============================================================================
// INTERNAL HELPERS
// ============================================================================

static esp_err_t apply_tone(uint32_t freq, uint32_t duty) {
    // Clamp duty to max
    if (duty > buzzer_ctx.config.max_duty) {
        ESP_LOGW(TAG, "Duty clamped: %lu -> %d", duty, buzzer_ctx.config.max_duty);
        duty = buzzer_ctx.config.max_duty;
    }
    
    // Set frequency
    esp_err_t ret = ledc_set_freq(LEDC_LOW_SPEED_MODE, buzzer_ctx.config.pwm_timer, freq);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set frequency: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Set duty cycle
    ret = ledc_set_duty(LEDC_LOW_SPEED_MODE, buzzer_ctx.config.pwm_channel, duty);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set duty: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ret = ledc_update_duty(LEDC_LOW_SPEED_MODE, buzzer_ctx.config.pwm_channel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to update duty: %s", esp_err_to_name(ret));
        return ret;
    }
    
    return ESP_OK;
}

static void stop_timer_callback(TimerHandle_t xTimer) {
    buzzer_stop();
}
