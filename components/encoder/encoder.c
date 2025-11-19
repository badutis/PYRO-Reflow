#include "encoder.h"
#include "reflow_config.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include <string.h>

static const char *TAG = "ENCODER";

// ============================================================================
// ENCODER STATE TABLE
// ============================================================================

// Gray code state machine for reliable quadrature decoding
// Based on: http://www.buxtronix.net/2011/10/rotary-encoders-done-properly.html
static const int8_t encoder_states[16] = {
    0,  // 0000: No change
    -1, // 0001: CCW
    1,  // 0010: CW
    0,  // 0011: Invalid
    1,  // 0100: CW
    0,  // 0101: No change
    0,  // 0110: Invalid
    -1, // 0111: CCW
    -1, // 1000: CCW
    0,  // 1001: Invalid
    0,  // 1010: No change
    1,  // 1011: CW
    0,  // 1100: Invalid
    1,  // 1101: CW
    -1, // 1110: CCW
    0   // 1111: No change
};

// ============================================================================
// INTERNAL STATE
// ============================================================================

static struct {
    // Configuration
    encoder_config_t config;
    
    // Position tracking
    volatile int32_t position;
    int32_t min_position;
    int32_t max_position;
    bool wrap_enabled;
    
    // State machine
    volatile uint8_t encoder_state;
    volatile uint32_t last_rotation_time;  // For debouncing
    
    // Button state
    volatile bool button_pressed;
    volatile uint32_t button_press_time;
    volatile uint32_t button_release_time;
    bool long_press_triggered;
    
    // Statistics
    uint32_t cw_count;
    uint32_t ccw_count;
    uint32_t click_count;
    
    bool initialized;
    
} encoder_ctx = {0};

// ============================================================================
// FORWARD DECLARATIONS
// ============================================================================

static void IRAM_ATTR encoder_a_isr_handler(void *arg);
static void IRAM_ATTR encoder_b_isr_handler(void *arg);
static void IRAM_ATTR button_isr_handler(void *arg);
static void send_event(encoder_event_t event);

// ============================================================================
// PUBLIC API IMPLEMENTATION
// ============================================================================

esp_err_t encoder_init(const encoder_config_t *config) {
    if (encoder_ctx.initialized) {
        ESP_LOGW(TAG, "Already initialized");
        return ESP_OK;
    }
    
    if (config == NULL) {
        ESP_LOGE(TAG, "Config cannot be NULL");
        return ESP_ERR_INVALID_ARG;
    }
    
    if (config->event_queue == NULL) {
        ESP_LOGE(TAG, "Event queue cannot be NULL");
        return ESP_ERR_INVALID_ARG;
    }
    
    ESP_LOGI(TAG, "Initializing encoder...");
    
    // Copy configuration
    memcpy(&encoder_ctx.config, config, sizeof(encoder_config_t));
    
    // Validate pins are input-capable (GPIO 34-39 are input-only on ESP32)
    #if defined(CONFIG_IDF_TARGET_ESP32)
    if (encoder_ctx.config.pin_a < 34 || encoder_ctx.config.pin_a > 39) {
        ESP_LOGW(TAG, "Pin A (%d) is not input-only. Consider using GPIO 34-39",
                 encoder_ctx.config.pin_a);
    }
    if (encoder_ctx.config.pin_b < 34 || encoder_ctx.config.pin_b > 39) {
        ESP_LOGW(TAG, "Pin B (%d) is not input-only. Consider using GPIO 34-39",
                 encoder_ctx.config.pin_b);
    }
    if (encoder_ctx.config.pin_button < 34 || encoder_ctx.config.pin_button > 39) {
        ESP_LOGW(TAG, "Button pin (%d) is not input-only. Consider using GPIO 34-39",
                 encoder_ctx.config.pin_button);
    }
    #endif
    
    // Configure encoder A pin
    gpio_config_t io_conf_a = {
        .pin_bit_mask = (1ULL << encoder_ctx.config.pin_a),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,  // Internal pullup
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE
    };
    
    esp_err_t ret = gpio_config(&io_conf_a);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure pin A: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Configure encoder B pin
    gpio_config_t io_conf_b = {
        .pin_bit_mask = (1ULL << encoder_ctx.config.pin_b),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE
    };
    
    ret = gpio_config(&io_conf_b);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure pin B: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Configure button pin
    gpio_config_t io_conf_btn = {
        .pin_bit_mask = (1ULL << encoder_ctx.config.pin_button),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE
    };
    
    ret = gpio_config(&io_conf_btn);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure button pin: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Install ISR service
    ret = gpio_install_isr_service(0);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        // ESP_ERR_INVALID_STATE means already installed (OK)
        ESP_LOGE(TAG, "Failed to install ISR service: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Add ISR handlers
    ret = gpio_isr_handler_add(encoder_ctx.config.pin_a, encoder_a_isr_handler, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add ISR for pin A: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ret = gpio_isr_handler_add(encoder_ctx.config.pin_b, encoder_b_isr_handler, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add ISR for pin B: %s", esp_err_to_name(ret));
        gpio_isr_handler_remove(encoder_ctx.config.pin_a);
        return ret;
    }
    
    ret = gpio_isr_handler_add(encoder_ctx.config.pin_button, button_isr_handler, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add ISR for button: %s", esp_err_to_name(ret));
        gpio_isr_handler_remove(encoder_ctx.config.pin_a);
        gpio_isr_handler_remove(encoder_ctx.config.pin_b);
        return ret;
    }
    
    // Initialize state
    encoder_ctx.position = 0;
    encoder_ctx.min_position = INT32_MIN;
    encoder_ctx.max_position = INT32_MAX;
    encoder_ctx.wrap_enabled = false;
    
    // Read initial encoder state
    uint8_t a = gpio_get_level(encoder_ctx.config.pin_a);
    uint8_t b = gpio_get_level(encoder_ctx.config.pin_b);
    encoder_ctx.encoder_state = (a << 1) | b;
    
    encoder_ctx.button_pressed = false;
    encoder_ctx.long_press_triggered = false;
    
    encoder_ctx.cw_count = 0;
    encoder_ctx.ccw_count = 0;
    encoder_ctx.click_count = 0;
    
    encoder_ctx.initialized = true;
    
    ESP_LOGI(TAG, "Encoder initialized successfully");
    ESP_LOGI(TAG, "  Pin A: %d, Pin B: %d, Button: %d",
             encoder_ctx.config.pin_a,
             encoder_ctx.config.pin_b,
             encoder_ctx.config.pin_button);
    ESP_LOGI(TAG, "  Debounce: %lu ms, Long press: %lu ms, Rotation debounce: %lu us",
             encoder_ctx.config.debounce_ms,
             encoder_ctx.config.long_press_ms,
             encoder_ctx.config.rotation_debounce_us);
    
    return ESP_OK;
}

int32_t encoder_get_position(void) {
    if (!encoder_ctx.initialized) {
        return 0;
    }
    return encoder_ctx.position;
}

void encoder_set_position(int32_t position) {
    if (!encoder_ctx.initialized) {
        return;
    }
    
    // Apply bounds/wrap
    if (encoder_ctx.wrap_enabled) {
        int32_t range = encoder_ctx.max_position - encoder_ctx.min_position + 1;
        if (range > 0) {
            position = encoder_ctx.min_position +
                      ((position - encoder_ctx.min_position) % range + range) % range;
        }
    } else {
        if (position < encoder_ctx.min_position) {
            position = encoder_ctx.min_position;
        }
        if (position > encoder_ctx.max_position) {
            position = encoder_ctx.max_position;
        }
    }
    
    encoder_ctx.position = position;
    
    ESP_LOGD(TAG, "Position set to: %ld", position);
}

void encoder_set_bounds(int32_t min, int32_t max) {
    if (!encoder_ctx.initialized) {
        return;
    }
    
    if (min > max) {
        ESP_LOGW(TAG, "Invalid bounds: min=%ld > max=%ld", min, max);
        return;
    }
    
    encoder_ctx.min_position = min;
    encoder_ctx.max_position = max;
    
    // Re-clamp current position
    encoder_set_position(encoder_ctx.position);
    
    ESP_LOGI(TAG, "Bounds set: [%ld, %ld]", min, max);
}

void encoder_set_wrap(bool enable) {
    if (!encoder_ctx.initialized) {
        return;
    }
    
    encoder_ctx.wrap_enabled = enable;
    
    ESP_LOGI(TAG, "Wrap %s", enable ? "enabled" : "disabled");
}

void encoder_reset(void) {
    if (!encoder_ctx.initialized) {
        return;
    }
    
    encoder_set_position(0);
    ESP_LOGI(TAG, "Position reset to 0");
}

void encoder_get_stats(uint32_t *cw_count, uint32_t *ccw_count, uint32_t *click_count) {
    if (!encoder_ctx.initialized) {
        if (cw_count) *cw_count = 0;
        if (ccw_count) *ccw_count = 0;
        if (click_count) *click_count = 0;
        return;
    }
    
    if (cw_count) *cw_count = encoder_ctx.cw_count;
    if (ccw_count) *ccw_count = encoder_ctx.ccw_count;
    if (click_count) *click_count = encoder_ctx.click_count;
}

void encoder_reset_stats(void) {
    if (!encoder_ctx.initialized) {
        return;
    }
    
    encoder_ctx.cw_count = 0;
    encoder_ctx.ccw_count = 0;
    encoder_ctx.click_count = 0;
    
    ESP_LOGI(TAG, "Statistics reset");
}

bool encoder_button_is_pressed(void) {
    if (!encoder_ctx.initialized) {
        return false;
    }
    
    return encoder_ctx.button_pressed;
}

void encoder_deinit(void) {
    if (!encoder_ctx.initialized) {
        return;
    }
    
    ESP_LOGI(TAG, "Deinitializing encoder");
    
    // Remove ISR handlers
    gpio_isr_handler_remove(encoder_ctx.config.pin_a);
    gpio_isr_handler_remove(encoder_ctx.config.pin_b);
    gpio_isr_handler_remove(encoder_ctx.config.pin_button);
    
    encoder_ctx.initialized = false;
}

// ============================================================================
// INTERNAL HELPERS
// ============================================================================

static void send_event(encoder_event_t event) {
    if (!encoder_ctx.initialized || encoder_ctx.config.event_queue == NULL) {
        return;
    }
    
    encoder_event_data_t event_data = {
        .event = event,
        .position = encoder_ctx.position,
        .timestamp_ms = esp_timer_get_time() / 1000
    };
    
    // Send from ISR - don't block
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(encoder_ctx.config.event_queue, &event_data, &xHigherPriorityTaskWoken);
    
    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

// ============================================================================
// ISR HANDLERS
// ============================================================================

static void IRAM_ATTR encoder_a_isr_handler(void *arg) {
    uint32_t now = esp_timer_get_time();
    
    // Debouncing - iš config
    if (now - encoder_ctx.last_rotation_time < encoder_ctx.config.rotation_debounce_us) {
        return;
    }
    encoder_ctx.last_rotation_time = now;
    
    // Read both pins
    uint8_t a = gpio_get_level(encoder_ctx.config.pin_a);
    uint8_t b = gpio_get_level(encoder_ctx.config.pin_b);
    
    // Update state machine
    uint8_t new_state = (a << 1) | b;
    uint8_t index = (encoder_ctx.encoder_state << 2) | new_state;
    encoder_ctx.encoder_state = new_state;
    
    int8_t direction = encoder_states[index];
    
    if (direction != 0) {
        // Update position
        int32_t new_position = encoder_ctx.position + direction;
        
        // Apply bounds/wrap
        if (encoder_ctx.wrap_enabled) {
            int32_t range = encoder_ctx.max_position - encoder_ctx.min_position + 1;
            if (range > 0) {
                new_position = encoder_ctx.min_position +
                              ((new_position - encoder_ctx.min_position) % range + range) % range;
            }
        } else {
            if (new_position < encoder_ctx.min_position) {
                new_position = encoder_ctx.min_position;
            }
            if (new_position > encoder_ctx.max_position) {
                new_position = encoder_ctx.max_position;
            }
        }
        
        encoder_ctx.position = new_position;
        
        // Send event and update stats
        if (direction > 0) {
            encoder_ctx.cw_count++;
            send_event(ENCODER_EVENT_CW);
        } else {
            encoder_ctx.ccw_count++;
            send_event(ENCODER_EVENT_CCW);
        }
    }
}

static void IRAM_ATTR encoder_b_isr_handler(void *arg) {
    // Same logic as A pin
    encoder_a_isr_handler(arg);
}

static void IRAM_ATTR button_isr_handler(void *arg) {
    uint32_t now = esp_timer_get_time() / 1000;  // Convert to ms
    uint8_t level = gpio_get_level(encoder_ctx.config.pin_button);
    
    if (level == 0) {
        // Button pressed (active low with pullup)
        
        // Debouncing - iš config
        if (now - encoder_ctx.button_release_time < encoder_ctx.config.debounce_ms) {
            return;  // Debounce
        }
        
        encoder_ctx.button_pressed = true;
        encoder_ctx.button_press_time = now;
        encoder_ctx.long_press_triggered = false;
        
        send_event(ENCODER_EVENT_BUTTON_PRESS);
        
    } else {
        // Button released
        
        // Debouncing - iš config
        if (now - encoder_ctx.button_press_time < encoder_ctx.config.debounce_ms) {
            return;  // Debounce
        }
        
        encoder_ctx.button_pressed = false;
        encoder_ctx.button_release_time = now;
        
        uint32_t press_duration = now - encoder_ctx.button_press_time;
        
        send_event(ENCODER_EVENT_BUTTON_RELEASE);
        
        // Check for long press - iš config
        if (press_duration >= encoder_ctx.config.long_press_ms) {
            if (!encoder_ctx.long_press_triggered) {
                encoder_ctx.long_press_triggered = true;
                send_event(ENCODER_EVENT_BUTTON_LONG);
            }
        } else {
            // Short click
            encoder_ctx.click_count++;
            send_event(ENCODER_EVENT_BUTTON_CLICK);
        }
    }
}
