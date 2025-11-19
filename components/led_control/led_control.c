#include "led_control.h"
#include "reflow_config.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "led_strip.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <string.h>

static const char *TAG = "LED";

// ============================================================================
// INTERNAL STATE
// ============================================================================

static struct {
    led_strip_handle_t strip;              // WS2812B LED strip handle
    led_state_t states[LED_STRIP_NUM_LEDS];// Current state per LED
    led_rgb_t colors[LED_STRIP_NUM_LEDS];  // Current color per LED
    
    // Flash control
    bool flash_on;
    uint32_t last_flash_time_ms;
    uint32_t flash_interval_ms;
    
    // Thread safety
    SemaphoreHandle_t mutex;
    
    bool initialized;
} led_ctx = {
    .flash_interval_ms = 500  // 500ms flash period
};

// ============================================================================
// FORWARD DECLARATIONS
// ============================================================================

static led_rgb_t state_to_color(led_state_t state);
static void update_led_hardware(uint8_t led_index);
static void refresh_strip(void);

// ============================================================================
// PUBLIC API IMPLEMENTATION
// ============================================================================

esp_err_t led_init(void) {
    if (led_ctx.initialized) {
        ESP_LOGW(TAG, "Already initialized");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Initializing WS2812B LED strip...");
    
    // Create mutex
    led_ctx.mutex = xSemaphoreCreateMutex();
    if (led_ctx.mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }
    
    // Configure LED strip (WS2812B on GPIO 27)
    led_strip_config_t strip_config = {
        .strip_gpio_num = REFLOW_LED_DATA_PIN,
        .max_leds = LED_STRIP_NUM_LEDS,
        .led_pixel_format = LED_PIXEL_FORMAT_GRB,  // WS2812B uses GRB order
        .led_model = LED_MODEL_WS2812,
        .flags.invert_out = false,
    };
    
    // Configure RMT (Remote Control) for WS2812B timing
    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,  // 10MHz resolution (100ns tick)
        .flags.with_dma = false,
    };
    
    // Create LED strip
    esp_err_t ret = led_strip_new_rmt_device(&strip_config, &rmt_config, &led_ctx.strip);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create LED strip: %s", esp_err_to_name(ret));
        vSemaphoreDelete(led_ctx.mutex);
        return ret;
    }
    
    // Initialize all LEDs to OFF
    for (int i = 0; i < LED_STRIP_NUM_LEDS; i++) {
        led_ctx.states[i] = LED_STATE_OFF;
        led_ctx.colors[i] = LED_COLOR_OFF;
    }
    
    // Clear strip
    led_strip_clear(led_ctx.strip);
    
    led_ctx.initialized = true;
    led_ctx.last_flash_time_ms = esp_timer_get_time() / 1000;
    
    ESP_LOGI(TAG, "LED strip initialized: %d LEDs on GPIO %d",
             LED_STRIP_NUM_LEDS, REFLOW_LED_DATA_PIN);
    
    // Run test pattern
    led_test_pattern(200);
    
    return ESP_OK;
}

esp_err_t led_deinit(void) {
    if (!led_ctx.initialized) {
        return ESP_OK;
    }
    
    // Turn off all LEDs
    led_all_off();
    
    // Delete LED strip
    if (led_ctx.strip) {
        led_strip_del(led_ctx.strip);
        led_ctx.strip = NULL;
    }
    
    // Delete mutex
    if (led_ctx.mutex) {
        vSemaphoreDelete(led_ctx.mutex);
        led_ctx.mutex = NULL;
    }
    
    led_ctx.initialized = false;
    
    ESP_LOGI(TAG, "LED control deinitialized");
    
    return ESP_OK;
}

void led_update_temperature(uint8_t plate_id, float temperature) {
    if (!led_ctx.initialized || plate_id >= LED_STRIP_NUM_LEDS) {
        return;
    }
    
    led_state_t new_state;
    
    // Determine state based on temperature
    if (temperature < LED_TEMP_COOL) {
        new_state = LED_STATE_COOL;         // Blue
    } else if (temperature < LED_TEMP_WARM) {
        new_state = LED_STATE_WARM;         // Cyan
    } else if (temperature < LED_TEMP_HOT) {
        new_state = LED_STATE_HOT;          // Green
    } else if (temperature < LED_TEMP_VERY_HOT) {
        new_state = LED_STATE_VERY_HOT;     // Yellow
    } else if (temperature < LED_TEMP_CRITICAL) {
        new_state = LED_STATE_CRITICAL;     // Red
    } else {
        new_state = LED_STATE_FLASH_RED;    // Flashing red (>200°C)
    }
    
    led_set_state(plate_id, new_state);
}

void led_set_state(uint8_t plate_id, led_state_t state) {
    if (!led_ctx.initialized || plate_id >= LED_STRIP_NUM_LEDS) {
        return;
    }
    
    xSemaphoreTake(led_ctx.mutex, portMAX_DELAY);
    
    led_ctx.states[plate_id] = state;
    
    // Convert state to color (handle flashing in led_update_flash)
    if (state == LED_STATE_FLASH_RED || state == LED_STATE_FLASH_PURPLE) {
        // Flashing states handled by led_update_flash
        led_ctx.colors[plate_id] = state_to_color(state);
    } else {
        led_ctx.colors[plate_id] = state_to_color(state);
        update_led_hardware(plate_id);
    }
    
    xSemaphoreGive(led_ctx.mutex);
}

void led_set_color(uint8_t plate_id, led_rgb_t color) {
    if (!led_ctx.initialized || plate_id >= LED_STRIP_NUM_LEDS) {
        return;
    }
    
    xSemaphoreTake(led_ctx.mutex, portMAX_DELAY);
    
    led_ctx.colors[plate_id] = color;
    update_led_hardware(plate_id);
    
    xSemaphoreGive(led_ctx.mutex);
}

void led_set_all(led_state_t state) {
    if (!led_ctx.initialized) {
        return;
    }
    
    xSemaphoreTake(led_ctx.mutex, portMAX_DELAY);
    
    for (int i = 0; i < LED_STRIP_NUM_LEDS; i++) {
        led_ctx.states[i] = state;
        led_ctx.colors[i] = state_to_color(state);
        update_led_hardware(i);
    }
    
    xSemaphoreGive(led_ctx.mutex);
}

void led_all_off(void) {
    if (!led_ctx.initialized) {
        return;
    }
    
    xSemaphoreTake(led_ctx.mutex, portMAX_DELAY);
    
    led_strip_clear(led_ctx.strip);
    
    for (int i = 0; i < LED_STRIP_NUM_LEDS; i++) {
        led_ctx.states[i] = LED_STATE_OFF;
        led_ctx.colors[i] = LED_COLOR_OFF;
    }
    
    xSemaphoreGive(led_ctx.mutex);
}

void led_update_flash(void) {
    if (!led_ctx.initialized) {
        return;
    }
    
    uint32_t now_ms = esp_timer_get_time() / 1000;
    
    xSemaphoreTake(led_ctx.mutex, portMAX_DELAY);
    
    // Toggle flash state every flash_interval_ms
    if (now_ms - led_ctx.last_flash_time_ms >= led_ctx.flash_interval_ms) {
        led_ctx.flash_on = !led_ctx.flash_on;
        led_ctx.last_flash_time_ms = now_ms;
        
        // Update any flashing LEDs
        bool needs_refresh = false;
        for (int i = 0; i < LED_STRIP_NUM_LEDS; i++) {
            if (led_ctx.states[i] == LED_STATE_FLASH_RED ||
                led_ctx.states[i] == LED_STATE_FLASH_PURPLE) {
                
                if (led_ctx.flash_on) {
                    led_ctx.colors[i] = state_to_color(led_ctx.states[i]);
                } else {
                    led_ctx.colors[i] = LED_COLOR_OFF;
                }
                update_led_hardware(i);
                needs_refresh = true;
            }
        }
        
        if (needs_refresh) {
            refresh_strip();
        }
    }
    
    xSemaphoreGive(led_ctx.mutex);
}

led_state_t led_get_state(uint8_t plate_id) {
    if (!led_ctx.initialized || plate_id >= LED_STRIP_NUM_LEDS) {
        return LED_STATE_OFF;
    }
    
    xSemaphoreTake(led_ctx.mutex, portMAX_DELAY);
    led_state_t state = led_ctx.states[plate_id];
    xSemaphoreGive(led_ctx.mutex);
    
    return state;
}

esp_err_t led_test_pattern(uint32_t duration_ms) {
    if (!led_ctx.initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    
    ESP_LOGI(TAG, "Running LED test pattern...");
    
    // Test colors in sequence
    led_rgb_t test_colors[] = {
        LED_COLOR_BLUE,
        LED_COLOR_CYAN,
        LED_COLOR_GREEN,
        LED_COLOR_YELLOW,
        LED_COLOR_RED,
        LED_COLOR_PURPLE,
        LED_COLOR_WHITE,
        LED_COLOR_OFF
    };
    
    int num_colors = sizeof(test_colors) / sizeof(test_colors[0]);
    
    for (int c = 0; c < num_colors; c++) {
        xSemaphoreTake(led_ctx.mutex, portMAX_DELAY);
        
        for (int i = 0; i < LED_STRIP_NUM_LEDS; i++) {
            led_ctx.colors[i] = test_colors[c];
            update_led_hardware(i);
        }
        refresh_strip();
        
        xSemaphoreGive(led_ctx.mutex);
        
        vTaskDelay(pdMS_TO_TICKS(duration_ms));
    }
    
    // Turn off
    led_all_off();
    
    ESP_LOGI(TAG, "LED test pattern complete");
    
    return ESP_OK;
}

// ============================================================================
// INTERNAL HELPER FUNCTIONS
// ============================================================================

static led_rgb_t state_to_color(led_state_t state) {
    switch (state) {
        case LED_STATE_OFF:
            return LED_COLOR_OFF;
        case LED_STATE_IDLE:
            return LED_COLOR_WHITE;
        case LED_STATE_COOL:
            return LED_COLOR_BLUE;
        case LED_STATE_WARM:
            return LED_COLOR_CYAN;
        case LED_STATE_HOT:
            return LED_COLOR_GREEN;
        case LED_STATE_VERY_HOT:
            return LED_COLOR_YELLOW;
        case LED_STATE_CRITICAL:
        case LED_STATE_FLASH_RED:
            return LED_COLOR_RED;
        case LED_STATE_ERROR:
        case LED_STATE_FLASH_PURPLE:
            return LED_COLOR_PURPLE;
        default:
            return LED_COLOR_OFF;
    }
}

static void update_led_hardware(uint8_t led_index) {
    if (led_index >= LED_STRIP_NUM_LEDS) {
        return;
    }
    
    led_rgb_t color = led_ctx.colors[led_index];
    
    // Set pixel (note: WS2812B uses GRB order internally, but led_strip handles this)
    led_strip_set_pixel(led_ctx.strip, led_index, color.r, color.g, color.b);
}

static void refresh_strip(void) {
    // Send data to LED strip
    led_strip_refresh(led_ctx.strip);
}
