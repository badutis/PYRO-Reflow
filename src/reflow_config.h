/**
 * @file temp_display.c
 * @brief Temperature Grid Display Implementation
 */

#include "temp_display.h"
#include "reflow_config.h"
#include "u8g2.h"
#include "u8g2_esp32_hal.h"
#include <string.h>
#include <stdio.h>
#include "esp_log.h"

static const char *TAG = "TEMP_DISP";

// ============================================================================
// PRIVATE VARIABLES
// ============================================================================

static u8g2_t u8g2_temp;
static bool initialized = false;

// Current display state
static float current_temps[TEMP_DISPLAY_MAX_PLATES] = {0};
static temp_state_t current_states[TEMP_DISPLAY_MAX_PLATES] = {TEMP_STATE_INIT};
static uint8_t plate_count = TEMP_DISPLAY_MAX_PLATES;
static float target_temp = 0.0f;
static char profile_name[TEMP_DISPLAY_PROFILE_LEN] = "None";
static char state_text[TEMP_DISPLAY_STATE_LEN] = "IDLE";
static uint32_t elapsed_seconds = 0;
static bool error_flags[TEMP_DISPLAY_MAX_PLATES] = {false};

// ============================================================================
// PRIVATE FUNCTIONS
// ============================================================================

/**
 * @brief Convert seconds to MM:SS string
 */
static void format_time(uint32_t seconds, char *buffer, size_t buf_size) {
    uint32_t minutes = seconds / 60;
    uint32_t secs = seconds % 60;
    snprintf(buffer, buf_size, "%02lu:%02lu", minutes, secs);
}

/**
 * @brief Get status character for hotplate
 */
static const char* get_status_char(temp_state_t state, bool error) {
    if (error) return "X";  // Error
    
    switch(state) {
        case TEMP_STATE_OK:
            return "OK";  // Temperature OK
        case TEMP_STATE_DISCONNECTED:
        case TEMP_STATE_SHORT:
        case TEMP_STATE_INVALID:
            return "ER";  // Error
        case TEMP_STATE_INIT:
            return "--";  // Initializing
        default:
            return "??";  // Unknown
    }
}

/**
 * @brief Render the complete temperature grid
 */
static void render_display(void) {
    u8g2_ClearBuffer(&u8g2_temp);
    
    // --- ROW 1: HP1, HP2, HP3 ---
    uint8_t y = 10;  // First row Y position
    
    for (int i = 0; i < 3; i++) {
        uint8_t x = i * 42;  // Column spacing (128 / 3 ≈ 42)
        
        // Label (HP1, HP2, HP3)
        char label[8];
        snprintf(label, sizeof(label), "HP%d:", i + 1);
        u8g2_SetFont(&u8g2_temp, u8g2_font_5x7_tr);
        u8g2_DrawStr(&u8g2_temp, x, y, label);
        
        // Temperature value
        if (i < plate_count) {
            char temp_str[8];
            if (current_states[i] == TEMP_STATE_OK) {
                snprintf(temp_str, sizeof(temp_str), "%.0f", current_temps[i]);
            } else {
                snprintf(temp_str, sizeof(temp_str), "ERR");
            }
            
            u8g2_SetFont(&u8g2_temp, u8g2_font_7x13B_tr);
            u8g2_DrawStr(&u8g2_temp, x, y + 13, temp_str);
            
            // Degree symbol
            u8g2_SetFont(&u8g2_temp, u8g2_font_5x7_tr);
            u8g2_DrawStr(&u8g2_temp, x + 21, y + 10, "o");
            
            // Status indicator
            const char *status = get_status_char(current_states[i], error_flags[i]);
            u8g2_DrawStr(&u8g2_temp, x + 2, y + 22, status);
        } else {
            // Inactive plate
            u8g2_SetFont(&u8g2_temp, u8g2_font_7x13B_tr);
            u8g2_DrawStr(&u8g2_temp, x, y + 13, "---");
        }
    }
    
    // --- ROW 2: HP4, HP5, HP6 ---
    y = 34;  // Second row Y position
    
    for (int i = 3; i < 6; i++) {
        uint8_t x = (i - 3) * 42;
        
        // Label (HP4, HP5, HP6)
        char label[8];
        snprintf(label, sizeof(label), "HP%d:", i + 1);
        u8g2_SetFont(&u8g2_temp, u8g2_font_5x7_tr);
        u8g2_DrawStr(&u8g2_temp, x, y, label);
        
        // Temperature value
        if (i < plate_count) {
            char temp_str[8];
            if (current_states[i] == TEMP_STATE_OK) {
                snprintf(temp_str, sizeof(temp_str), "%.0f", current_temps[i]);
            } else {
                snprintf(temp_str, sizeof(temp_str), "ERR");
            }
            
            u8g2_SetFont(&u8g2_temp, u8g2_font_7x13B_tr);
            u8g2_DrawStr(&u8g2_temp, x, y + 13, temp_str);
            
            // Degree symbol
            u8g2_SetFont(&u8g2_temp, u8g2_font_5x7_tr);
            u8g2_DrawStr(&u8g2_temp, x + 21, y + 10, "o");
            
            // Status indicator
            const char *status = get_status_char(current_states[i], error_flags[i]);
            u8g2_DrawStr(&u8g2_temp, x + 2, y + 22, status);
        } else {
            // Inactive plate
            u8g2_SetFont(&u8g2_temp, u8g2_font_7x13B_tr);
            u8g2_DrawStr(&u8g2_temp, x, y + 13, "---");
        }
    }
    
    // --- DIVIDER LINE ---
    u8g2_DrawHLine(&u8g2_temp, 0, 49, 128);
    
    // --- INFO LINE 1: Target and Time ---
    u8g2_SetFont(&u8g2_temp, u8g2_font_5x7_tr);
    
    char info1[32];
    char time_str[8];
    format_time(elapsed_seconds, time_str, sizeof(time_str));
    snprintf(info1, sizeof(info1), "Tgt:%.0f%c T:%s",
             target_temp, 0xB0, time_str);  // 0xB0 = degree symbol
    u8g2_DrawStr(&u8g2_temp, 2, 58, info1);
    
    // --- INFO LINE 2: Profile and State ---
    char info2[32];
    snprintf(info2, sizeof(info2), "%.8s|%.8s",
             profile_name, state_text);
    u8g2_DrawStr(&u8g2_temp, 2, 64, info2);
    
    u8g2_SendBuffer(&u8g2_temp);
}

// ============================================================================
// PUBLIC API IMPLEMENTATION
// ============================================================================

esp_err_t temp_display_init(void) {
    if (initialized) {
        ESP_LOGW(TAG, "Already initialized");
        return ESP_OK;
    }
    
#if !REFLOW_DISPLAY_TEMP_ENABLED
    ESP_LOGI(TAG, "Temperature display disabled in config");
    return ESP_OK;
#endif
    
    ESP_LOGI(TAG, "Initializing temperature display (0x%02X)...",
             REFLOW_DISPLAY_TEMP_ADDR);
    
    // Initialize U8g2 for SSD1306 128x64 I2C
    // Note: I2C bus should already be initialized by primary display
    u8g2_Setup_ssd1306_i2c_128x64_noname_f(
        &u8g2_temp,
        U8G2_R0,  // No rotation
        u8g2_esp32_i2c_byte_cb,
        u8g2_esp32_gpio_and_delay_cb
    );
    
    // Set I2C address (7-bit shifted to 8-bit)
    u8x8_SetI2CAddress(&u8g2_temp.u8x8, REFLOW_DISPLAY_TEMP_ADDR << 1);
    
    // Initialize display
    u8g2_InitDisplay(&u8g2_temp);
    u8g2_SetPowerSave(&u8g2_temp, 0);  // Wake up display
    
    // Clear and show splash
    u8g2_ClearBuffer(&u8g2_temp);
    u8g2_SetFont(&u8g2_temp, u8g2_font_ncenB10_tr);
    u8g2_DrawStr(&u8g2_temp, 10, 30, "TEMP GRID");
    u8g2_SetFont(&u8g2_temp, u8g2_font_5x7_tr);
    u8g2_DrawStr(&u8g2_temp, 20, 45, "Initializing...");
    u8g2_SendBuffer(&u8g2_temp);
    
    initialized = true;
    ESP_LOGI(TAG, "Temperature display initialized");
    
    return ESP_OK;
}

esp_err_t temp_display_update(const float *temps,
                               const temp_state_t *states,
                               uint8_t count) {
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    
    if (!temps || !states || count == 0 || count > TEMP_DISPLAY_MAX_PLATES) {
        return ESP_ERR_INVALID_ARG;
    }
    
    // Update state
    memcpy(current_temps, temps, count * sizeof(float));
    memcpy(current_states, states, count * sizeof(temp_state_t));
    plate_count = count;
    
    // Render display
    render_display();
    
    return ESP_OK;
}

void temp_display_set_target(float target) {
    target_temp = target;
}

void temp_display_set_profile(const char *profile) {
    if (profile) {
        strncpy(profile_name, profile, TEMP_DISPLAY_PROFILE_LEN - 1);
        profile_name[TEMP_DISPLAY_PROFILE_LEN - 1] = '\0';
    }
}

void temp_display_set_state(const char *state) {
    if (state) {
        strncpy(state_text, state, TEMP_DISPLAY_STATE_LEN - 1);
        state_text[TEMP_DISPLAY_STATE_LEN - 1] = '\0';
    }
}

void temp_display_set_time(uint32_t seconds) {
    elapsed_seconds = seconds;
}

void temp_display_show_error(uint8_t plate_id, const char *error) {
    if (plate_id < TEMP_DISPLAY_MAX_PLATES) {
        error_flags[plate_id] = true;
        ESP_LOGW(TAG, "HP%d error: %s", plate_id + 1, error ? error : "Unknown");
    }
}

void temp_display_clear_errors(void) {
    memset(error_flags, 0, sizeof(error_flags));
}

void temp_display_off(void) {
    if (initialized) {
        u8g2_SetPowerSave(&u8g2_temp, 1);
    }
}

void temp_display_on(void) {
    if (initialized) {
        u8g2_SetPowerSave(&u8g2_temp, 0);
    }
}

bool temp_display_is_initialized(void) {
    return initialized;
}


// ============================================================================
// HARDWARE PINOUT DOCUMENTATION
// ============================================================================

/*
 * ESP32 DevKit V1 Pin Assignment:
 *
 * ┌─────────────────────────────────────────┐
 * │ GPIO  │ Function        │ Notes         │
 * ├───────┼─────────────────┼───────────────┤
 * │ 2     │ Therm Rear      │ ADC2_CH2      │
 * │ 4     │ Therm Front     │ ADC1_CH3      │
 * │ 5     │ SSR Rear        │ PWM           │
 * │ 12    │ LED Front R1    │ Output        │
 * │ 13    │ LED Front G1    │ Output        │
 * │ 14    │ LED Front G2    │ Output        │
 * │ 18    │ SSR Front       │ PWM           │
 * │ 19    │ Cooling Fan     │ PWM           │
 * │ 21    │ I2C SDA         │ Display       │
 * │ 22    │ I2C SCL         │ Display       │
 * │ 23    │ Buzzer          │ PWM           │
 * │ 25    │ LED Rear R2     │ Output        │
 * │ 26    │ LED Rear G2     │ Output        │
 * │ 27    │ LED Front R2    │ Output        │
 * │ 32    │ LED Rear R1     │ Output        │
 * │ 33    │ LED Rear G1     │ Output        │
 * │ 34    │ Encoder B       │ Input only    │
 * │ 35    │ Encoder Button  │ Input only    │
 * │ 36    │ Encoder A       │ Input only    │
 * └───────┴─────────────────┴───────────────┘
 *
 * Reserved/Unavailable:
 * - GPIO 0: Boot mode (pulled up)
 * - GPIO 1: UART TX (debug)
 * - GPIO 3: UART RX (debug)
 * - GPIO 6-11: Flash (do not use!)
 * - GPIO 15: Boot mode (pulled up)
 *
 * Input-only (no pullup/pulldown, no output):
 * - GPIO 34-39
 */

#endif // REFLOW_CONFIG_H
