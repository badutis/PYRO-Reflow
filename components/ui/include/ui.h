#ifndef UI_H
#define UI_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

// ============================================================================
// UI MODES (matching original Arduino)
// ============================================================================

typedef enum {
    UI_MODE_MENU = 0,           // Main menu
    UI_MODE_PROFILE_SELECT,     // Profile selection + plate count
    UI_MODE_PROFILE_RUNNING,    // Profile running with graph
    UI_MODE_CONSTANT_SETUP,     // Constant temp setup
    UI_MODE_CONSTANT_RUNNING,   // Constant temp running
    UI_MODE_TEST,               // Test/diagnostic mode
} ui_mode_t;

// ============================================================================
// UI EVENTS
// ============================================================================

typedef enum {
    UI_EVENT_BUTTON_PRESS,
    UI_EVENT_BUTTON_RELEASE,
    UI_EVENT_ENCODER_CW,
    UI_EVENT_ENCODER_CCW,
    UI_EVENT_ENCODER_BUTTON,
} ui_event_type_t;

// ============================================================================
// MENU ITEMS
// ============================================================================

typedef enum {
    MENU_ITEM_OFF = 0,
    MENU_ITEM_PROFILE,
    MENU_ITEM_CONSTANT,
    MENU_ITEM_TEST,
    MENU_ITEM_COUNT
} menu_item_t;

// ============================================================================
// UI STATE
// ============================================================================

typedef struct {
    ui_mode_t mode;
    menu_item_t selected_menu_item;
    
    // Profile mode state
    uint8_t selected_profile;
    uint8_t selected_plates;
    
    // Constant mode state
    int16_t constant_temp;
    uint16_t constant_duration;
    uint8_t constant_plates;
    
    // Running state
    bool profile_running;
    float current_temps[6];  // Support up to 6 hotplates
    
} ui_state_t;

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Initialize UI system
 */
esp_err_t ui_init(void);

/**
 * @brief Set UI mode with proper transition handling
 *
 * Configures encoder bounds and wrap settings for new mode.
 *
 * @param mode New UI mode
 */
void ui_set_mode(ui_mode_t mode);  // âœ… PRIDÄ–TA

/**
 * @brief Update display (render current screen)
 */
void ui_update_display(void);

/**
 * @brief Update temperature values for display
 */
void ui_update_temperatures(float temp_front, float temp_rear);

/**
 * @brief Update temperature history
 */
void ui_update_temp_history(const float *temps, float setpoint);

/**
 * @brief Clear temperature history
 */
void ui_clear_temp_history(void);

/**
 * @brief Handle UI event (from encoder)
 */
void ui_handle_event(ui_event_type_t event);

/**
 * @brief Get current UI mode
 */
ui_mode_t ui_get_mode(void);

/**
 * @brief Get UI state (for other components)
 */
void ui_get_state(ui_state_t *state);

/**
 * @brief Show message (popup)
 */
void ui_show_message(const char *message, uint32_t duration_ms);

/**
 * @brief Deinitialize UI
 */
void ui_deinit(void);

#endif // UI_H
