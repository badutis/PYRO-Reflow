#include "ui.h"
#include "display.h"
#include "encoder.h"
#include "profile.h"
#include "temp_history.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <string.h>
#include <stdio.h>

static const char *TAG = "UI";

// ============================================================================
// MENU DEFINITIONS (from original Arduino)
// ============================================================================

static const char *MAIN_MENU_ITEMS[] = {
    "Off",
    "Profile",
    "Constant",
    "Test"
};

// ============================================================================
// INTERNAL STATE
// ============================================================================

static struct {
    ui_state_t state;
    
    // Temperature history for graph
    temp_history_t temp_history;
    
    // Message display
    char message_text[64];
    uint32_t message_end_time;
    bool message_active;
    
    // Constant mode sub-state
    uint8_t constant_submode;  // 0=temp, 1=plates, 2=duration, 3=ready
    
    // Profile mode sub-state
    uint8_t profile_submode;  // 0=profile, 1=plates, 2=ready
    
    // Thread safety
    SemaphoreHandle_t mutex;
    
    bool initialized;
    
} ui_ctx = {0};

// ============================================================================
// FORWARD DECLARATIONS
// ============================================================================

static void render_main_menu(void);
static void render_profile_select(void);
static void render_profile_running(void);
static void render_constant_setup(void);
static void render_constant_running(void);
static void render_test_mode(void);

static void handle_menu_event(ui_event_type_t event);
static void handle_profile_select_event(ui_event_type_t event);
static void handle_profile_running_event(ui_event_type_t event);
static void handle_constant_setup_event(ui_event_type_t event);
static void handle_constant_running_event(ui_event_type_t event);
static void handle_test_event(ui_event_type_t event);

// ============================================================================
// PUBLIC API IMPLEMENTATION
// ============================================================================

esp_err_t ui_init(void) {
    if (ui_ctx.initialized) {
        ESP_LOGW(TAG, "Already initialized");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Initializing UI system...");
    
    esp_err_t ret;
    
    // âœ… Initialize temperature history
    ret = temp_history_init(&ui_ctx.temp_history);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init temp history");
        return ret;
    }
    
    // âœ… Initialize display
    ret = display_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Display init failed");
        return ret;
    }
    
    // âœ… Create mutex
    ui_ctx.mutex = xSemaphoreCreateMutex();
    if (ui_ctx.mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }
    
    // âœ… Initialize state
    memset(&ui_ctx.state, 0, sizeof(ui_state_t));
    ui_ctx.state.mode = UI_MODE_MENU;
    ui_ctx.state.selected_menu_item = MENU_ITEM_OFF;
    ui_ctx.state.selected_profile = 0;
    ui_ctx.state.selected_plates = 1;
    ui_ctx.state.constant_temp = 150;
    ui_ctx.state.constant_duration = 300;
    ui_ctx.state.constant_plates = 1;
    ui_ctx.state.profile_running = false;
    
    ui_ctx.message_active = false;
    ui_ctx.constant_submode = 0;
    ui_ctx.profile_submode = 0;
    
    // âœ… Setup encoder for main menu
    encoder_set_bounds(0, MENU_ITEM_COUNT - 1);
    encoder_set_wrap(true);
    encoder_set_position(0);
    
    ui_ctx.initialized = true;
    
    ESP_LOGI(TAG, "UI system initialized successfully");
    
    // âœ… Initial display
    ui_update_display();
    
    return ESP_OK;
}

void ui_set_mode(ui_mode_t mode) {
    if (!ui_ctx.initialized) {
        ESP_LOGE(TAG, "Not initialized");
        return;
    }
    
    xSemaphoreTake(ui_ctx.mutex, portMAX_DELAY);
    
    ui_mode_t old_mode = ui_ctx.state.mode;
    
    if (old_mode == mode) {
        ESP_LOGD(TAG, "Already in mode %d", mode);
        xSemaphoreGive(ui_ctx.mutex);
        return;
    }
    
    ui_ctx.state.mode = mode;
    
    ESP_LOGI(TAG, "Mode transition: %d -> %d", old_mode, mode);
    
    // âœ… Clear temp history when starting new profile
    if (mode == UI_MODE_PROFILE_RUNNING || mode == UI_MODE_CONSTANT_RUNNING) {
        temp_history_clear(&ui_ctx.temp_history);
        ESP_LOGI(TAG, "Temperature history cleared");
    }
    
    // Reset constant mode substate
    if (mode == UI_MODE_CONSTANT_SETUP) {
        ui_ctx.constant_submode = 0;
    }
    
    // Reset profile mode substate
    if (mode == UI_MODE_PROFILE_SELECT) {
        ui_ctx.profile_submode = 0;
    }
    
    xSemaphoreGive(ui_ctx.mutex);
    
    // âœ… Configure encoder for new mode (outside mutex - encoder has its own protection)
    switch(mode) {
        case UI_MODE_MENU:
            encoder_set_bounds(0, MENU_ITEM_COUNT - 1);
            encoder_set_wrap(true);
            encoder_set_position(0);
            ESP_LOGI(TAG, "Encoder: main menu [0-%d]", MENU_ITEM_COUNT - 1);
            break;
            
        case UI_MODE_PROFILE_SELECT:
            encoder_set_bounds(0, profile_get_count() - 1);
            encoder_set_wrap(true);
            encoder_set_position(ui_ctx.state.selected_profile);
            ESP_LOGI(TAG, "Encoder: profile select [0-%d]", profile_get_count() - 1);
            break;
            
        case UI_MODE_PROFILE_RUNNING:
            // Encoder not used during profile run
            ESP_LOGI(TAG, "Profile running - encoder monitoring only");
            break;
            
        case UI_MODE_CONSTANT_SETUP:
            // Start with temperature adjustment
            encoder_set_bounds(50, 250);
            encoder_set_wrap(false);
            encoder_set_position(ui_ctx.state.constant_temp);
            ESP_LOGI(TAG, "Encoder: constant temp [50-250Â°C]");
            break;
            
        case UI_MODE_CONSTANT_RUNNING:
            ESP_LOGI(TAG, "Constant mode running - encoder monitoring only");
            break;
            
        case UI_MODE_TEST:
            ESP_LOGI(TAG, "Test mode active");
            break;
            
        default:
            ESP_LOGW(TAG, "Unknown mode: %d", mode);
            break;
    }
}

void ui_update_display(void) {
    if (!ui_ctx.initialized) {
        return;
    }
    
    xSemaphoreTake(ui_ctx.mutex, portMAX_DELAY);
    
    // âœ… CHECK 1: Auto-return to menu when profile completes
    if (ui_ctx.state.mode == UI_MODE_PROFILE_RUNNING) {
        if (!profile_is_active() && profile_is_complete()) {
            ESP_LOGI(TAG, "Profile completed - returning to menu");
            xSemaphoreGive(ui_ctx.mutex);
            ui_set_mode(UI_MODE_MENU);  // âœ… Use proper setter
            xSemaphoreTake(ui_ctx.mutex, portMAX_DELAY);
        }
    }
    
    // âœ… CHECK 2: Auto-return to menu when constant mode completes
    if (ui_ctx.state.mode == UI_MODE_CONSTANT_RUNNING) {
        if (!profile_is_active() && profile_is_complete()) {
            ESP_LOGI(TAG, "Constant mode completed - returning to menu");
            xSemaphoreGive(ui_ctx.mutex);
            ui_set_mode(UI_MODE_MENU);  // âœ… Use proper setter
            xSemaphoreTake(ui_ctx.mutex, portMAX_DELAY);
        }
    }
    
    display_clear();
    
    // âœ… Check for message overlay
    if (ui_ctx.message_active) {
        uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
        if (now < ui_ctx.message_end_time) {
            // Draw message box
            display_set_draw_color(1);
            display_draw_box(10, 20, 108, 24);
            display_set_draw_color(0);
            display_draw_text(14, 35, ui_ctx.message_text);
            display_set_draw_color(1);
            display_update();
            xSemaphoreGive(ui_ctx.mutex);
            return;
        } else {
            ui_ctx.message_active = false;
        }
    }
    
    // âœ… Render based on mode
    switch (ui_ctx.state.mode) {
        case UI_MODE_MENU:
            render_main_menu();
            break;
        case UI_MODE_PROFILE_SELECT:
            render_profile_select();
            break;
        case UI_MODE_PROFILE_RUNNING:
            render_profile_running();
            break;
        case UI_MODE_CONSTANT_SETUP:
            render_constant_setup();
            break;
        case UI_MODE_CONSTANT_RUNNING:
            render_constant_running();
            break;
        case UI_MODE_TEST:
            render_test_mode();
            break;
        default:
            ESP_LOGW(TAG, "Unknown mode: %d", ui_ctx.state.mode);
            break;
    }
    
    display_update();
    
    xSemaphoreGive(ui_ctx.mutex);
}

void ui_update_temp_history(const float *temps, float setpoint) {
    if (!ui_ctx.initialized || temps == NULL) {
        return;
    }
    
    xSemaphoreTake(ui_ctx.mutex, portMAX_DELAY);
    temp_history_add(&ui_ctx.temp_history, temps, setpoint);
    xSemaphoreGive(ui_ctx.mutex);
}

void ui_clear_temp_history(void) {
    if (!ui_ctx.initialized) {
        return;
    }
    
    xSemaphoreTake(ui_ctx.mutex, portMAX_DELAY);
    temp_history_clear(&ui_ctx.temp_history);
    xSemaphoreGive(ui_ctx.mutex);
    
    ESP_LOGI(TAG, "Temperature history cleared");
}

void ui_update_temperatures(float temp_front, float temp_rear) {
    if (!ui_ctx.initialized) {
        return;
    }
    
    xSemaphoreTake(ui_ctx.mutex, portMAX_DELAY);
    ui_ctx.state.current_temps[0] = temp_front;
    ui_ctx.state.current_temps[1] = temp_rear;
    xSemaphoreGive(ui_ctx.mutex);
}

void ui_handle_event(ui_event_type_t event) {
    if (!ui_ctx.initialized) {
        return;
    }
    
    xSemaphoreTake(ui_ctx.mutex, portMAX_DELAY);
    
    // âœ… Route event to current mode handler
    switch (ui_ctx.state.mode) {
        case UI_MODE_MENU:
            handle_menu_event(event);
            break;
        case UI_MODE_PROFILE_SELECT:
            handle_profile_select_event(event);
            break;
        case UI_MODE_PROFILE_RUNNING:
            handle_profile_running_event(event);
            break;
        case UI_MODE_CONSTANT_SETUP:
            handle_constant_setup_event(event);
            break;
        case UI_MODE_CONSTANT_RUNNING:
            handle_constant_running_event(event);
            break;
        case UI_MODE_TEST:
            handle_test_event(event);
            break;
        default:
            ESP_LOGW(TAG, "Unknown mode for event: %d", ui_ctx.state.mode);
            break;
    }
    
    xSemaphoreGive(ui_ctx.mutex);
}

ui_mode_t ui_get_mode(void) {
    if (!ui_ctx.initialized) {
        return UI_MODE_MENU;
    }
    
    xSemaphoreTake(ui_ctx.mutex, portMAX_DELAY);
    ui_mode_t mode = ui_ctx.state.mode;
    xSemaphoreGive(ui_ctx.mutex);
    
    return mode;
}

void ui_get_state(ui_state_t *state) {
    if (!ui_ctx.initialized || state == NULL) {
        return;
    }
    
    xSemaphoreTake(ui_ctx.mutex, portMAX_DELAY);
    memcpy(state, &ui_ctx.state, sizeof(ui_state_t));
    xSemaphoreGive(ui_ctx.mutex);
}

void ui_show_message(const char *message, uint32_t duration_ms) {
    if (!ui_ctx.initialized || message == NULL) {
        return;
    }
    
    xSemaphoreTake(ui_ctx.mutex, portMAX_DELAY);
    
    strncpy(ui_ctx.message_text, message, sizeof(ui_ctx.message_text) - 1);
    ui_ctx.message_text[sizeof(ui_ctx.message_text) - 1] = '\0';
    
    uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
    ui_ctx.message_end_time = now + duration_ms;
    ui_ctx.message_active = true;
    
    xSemaphoreGive(ui_ctx.mutex);
    
    ESP_LOGI(TAG, "Message: %s (%lu ms)", message, duration_ms);
}

void ui_deinit(void) {
    if (!ui_ctx.initialized) {
        return;
    }
    
    ESP_LOGI(TAG, "Deinitializing UI");
    
    display_deinit();
    
    if (ui_ctx.mutex) {
        vSemaphoreDelete(ui_ctx.mutex);
        ui_ctx.mutex = NULL;
    }
    
    ui_ctx.initialized = false;
}

// ============================================================================
// RENDERING FUNCTIONS
// ============================================================================

static void render_main_menu(void) {
    // Title
    display_set_font(u8g2_font_ncenB08_tr);
    display_draw_text(20, 10, "REFLOW CONTROLLER");
    
    // Menu items
    display_set_font(u8g2_font_6x10_tf);
    for (int i = 0; i < MENU_ITEM_COUNT; i++) {
        uint8_t y = 25 + (i * 10);
        
        // Draw cursor
        if (i == ui_ctx.state.selected_menu_item) {
            display_draw_text(5, y, ">");
        }
        
        display_draw_text(15, y, MAIN_MENU_ITEMS[i]);
    }
    
    // Show temperatures at bottom
    display_draw_text_f(0, 64, "F:%.0fC R:%.0fC",
                       ui_ctx.state.current_temps[0],
                       ui_ctx.state.current_temps[1]);
}

static void render_profile_select(void) {
    display_set_font(u8g2_font_ncenB08_tr);
    display_draw_text(10, 10, "SELECT PROFILE");
    
    // Show selected profile
    const char *profile_name = profile_get_name(ui_ctx.state.selected_profile);
    display_set_font(u8g2_font_6x10_tf);
    
    // Profile line - highlight if in profile selection mode
    if (ui_ctx.profile_submode == 0) {
        display_draw_text(2, 25, ">");  // Cursor
    }
    display_draw_text_f(10, 25, "Profile: %s", profile_name);
    
    // Plate count line - highlight if in plate selection mode
    if (ui_ctx.profile_submode == 1) {
        display_draw_text(2, 40, ">");  // Cursor
    }
    display_draw_text_f(10, 40, "Plates: %d", ui_ctx.state.selected_plates);
    
    // Instructions based on submode
    if (ui_ctx.profile_submode == 0) {
        display_draw_text(5, 55, "Rotate: Change");
        display_draw_text(5, 64, "BTN: Next  LONG: Exit");
    } else if (ui_ctx.profile_submode == 1) {
        display_draw_text(5, 55, "Rotate: 1-6");
        display_draw_text(5, 64, "BTN: Start LONG: Back");
    }
}

static void render_profile_running(void) {
    profile_status_t status;
    profile_get_status(&status);
    
    // Title bar
    display_set_font(u8g2_font_6x10_tf);
    const char *name = profile_get_name(status.profile_id);
    display_draw_text(0, 8, name);
    
    // Time remaining
    uint32_t remaining = status.total_duration - status.elapsed_seconds;
    display_draw_text_f(90, 8, "%03lu", remaining);
    
    // âœ… Draw temperature graph (10 to 48 = 38 pixels height)
    display_draw_profile_graph(0, 10, 128, 38,
                                &ui_ctx.temp_history,
                                25.0f,   // min temp
                                250.0f); // max temp
    
    // Current temps + setpoint
    display_draw_text_f(0, 58, "SP:%.0f F:%.0f R:%.0f",
                       status.current_setpoint,
                       ui_ctx.state.current_temps[0],
                       ui_ctx.state.current_temps[1]);
    
    // Stop hint
    display_draw_text(0, 64, "HOLD: Stop");
}

static void render_constant_setup(void) {
    display_set_font(u8g2_font_ncenB08_tr);
    display_draw_text(10, 10, "CONSTANT TEMP");
    
    display_set_font(u8g2_font_6x10_tf);
    
    // âœ… Show which parameter is being edited
    const char *cursor = ">";
    
    // Temperature
    if (ui_ctx.constant_submode == 0) {
        display_draw_text(0, 25, cursor);
    }
    display_draw_text_f(10, 25, "Temp: %dC", ui_ctx.state.constant_temp);
    
    // Plates
    if (ui_ctx.constant_submode == 1) {
        display_draw_text(0, 37, cursor);
    }
    display_draw_text_f(10, 37, "Plates: %d", ui_ctx.state.constant_plates);
    
    // Duration
    if (ui_ctx.constant_submode == 2) {
        display_draw_text(0, 49, cursor);
    }
    display_draw_text_f(10, 49, "Time: %ds", ui_ctx.state.constant_duration);
    
    // Instructions
    if (ui_ctx.constant_submode == 3) {
        display_draw_text(0, 64, "> PRESS TO START");
    } else {
        display_draw_text(5, 64, "BTN: Next");
    }
}

static void render_constant_running(void) {
    display_set_font(u8g2_font_ncenB08_tr);
    display_draw_text(10, 10, "RUNNING");
    
    display_set_font(u8g2_font_6x10_tf);
    display_draw_text_f(5, 25, "Target: %dC", ui_ctx.state.constant_temp);
    display_draw_text_f(5, 40, "F: %.0fC", ui_ctx.state.current_temps[0]);
    display_draw_text_f(5, 55, "R: %.0fC", ui_ctx.state.current_temps[1]);
    
    display_draw_text(5, 64, "HOLD: Stop");
}

static void render_test_mode(void) {
    display_set_font(u8g2_font_ncenB08_tr);
    display_draw_text(20, 10, "TEST MODE");
    
    display_set_font(u8g2_font_6x10_tf);
    display_draw_text_f(5, 30, "Front: %.1fC", ui_ctx.state.current_temps[0]);
    display_draw_text_f(5, 45, "Rear:  %.1fC", ui_ctx.state.current_temps[1]);
    
    display_draw_text(5, 64, "BTN: Exit");
}

// ============================================================================
// EVENT HANDLERS
// ============================================================================

static void handle_menu_event(ui_event_type_t event) {
    switch(event) {
        case UI_EVENT_ENCODER_CW:
        case UI_EVENT_ENCODER_CCW:
            // Update selection from encoder position
            ui_ctx.state.selected_menu_item = encoder_get_position();
            ESP_LOGD(TAG, "Menu item: %d", ui_ctx.state.selected_menu_item);
            break;
            
        case UI_EVENT_ENCODER_BUTTON:
            // Select menu item
            ESP_LOGI(TAG, "Menu selected: %d", ui_ctx.state.selected_menu_item);
            
            switch(ui_ctx.state.selected_menu_item) {
                case MENU_ITEM_OFF:
                    // Do nothing
                    ESP_LOGI(TAG, "Off selected - no action");
                    break;
                    
                case MENU_ITEM_PROFILE:
                    ui_ctx.state.mode = UI_MODE_PROFILE_SELECT;
                    encoder_set_bounds(0, profile_get_count() - 1);
                    encoder_set_wrap(true);
                    encoder_set_position(0);
                    ESP_LOGI(TAG, "Entered profile select mode");
                    break;
                    
                case MENU_ITEM_CONSTANT:
                    ui_ctx.state.mode = UI_MODE_CONSTANT_SETUP;
                    ui_ctx.constant_submode = 0;  // Start with temp
    ui_ctx.profile_submode = 0;
                    encoder_set_bounds(50, 250);
                    encoder_set_wrap(false);
                    encoder_set_position(ui_ctx.state.constant_temp);
                    ESP_LOGI(TAG, "Entered constant setup mode");
                    break;
                    
                case MENU_ITEM_TEST:
                    ui_ctx.state.mode = UI_MODE_TEST;
                    ESP_LOGI(TAG, "Entered test mode");
                    break;
                    
                default:
                    ESP_LOGW(TAG, "Unknown menu item: %d", ui_ctx.state.selected_menu_item);
                    break;
            }
            break;
            
        default:
            break;
    }
}

static void handle_profile_select_event(ui_event_type_t event) {
    switch(event) {
        case UI_EVENT_ENCODER_CW:
        case UI_EVENT_ENCODER_CCW:
            // Update active parameter based on submode
            if (ui_ctx.profile_submode == 0) {
                // Profile selection
                ui_ctx.state.selected_profile = encoder_get_position();
                ESP_LOGD(TAG, "Selected profile: %d", ui_ctx.state.selected_profile);
            } else if (ui_ctx.profile_submode == 1) {
                // Plate count selection
                ui_ctx.state.selected_plates = encoder_get_position();
                ESP_LOGD(TAG, "Selected plates: %d", ui_ctx.state.selected_plates);
            }
            break;
            
        case UI_EVENT_ENCODER_BUTTON:
            if (ui_ctx.profile_submode == 0) {
                // Move from profile selection to plate selection
                ui_ctx.profile_submode = 1;
                encoder_set_bounds(1, REFLOW_MAX_PLATES);
                encoder_set_wrap(false);
                encoder_set_position(ui_ctx.state.selected_plates);
                ESP_LOGI(TAG, "Profile selected, now select plates");
            } else if (ui_ctx.profile_submode == 1) {
                // Start profile
                ESP_LOGI(TAG, "Starting profile %d with %d plates",
                         ui_ctx.state.selected_profile,
                         ui_ctx.state.selected_plates);
                
                // Reset submode for next time
                ui_ctx.profile_submode = 0;
                
                // Transition to running mode
                ui_ctx.state.mode = UI_MODE_PROFILE_RUNNING;
                ui_ctx.state.profile_running = true;
                
                // main.c will detect this transition and call handle_profile_start()
            }
            break;
            
        default:
            break;
    }
}

static void handle_profile_running_event(ui_event_type_t event) {
    // Only button long press to stop (handled in main.c)
}

static void handle_constant_setup_event(ui_event_type_t event) {
    switch(event) {
        case UI_EVENT_ENCODER_CW:
        case UI_EVENT_ENCODER_CCW:
            // âœ… Update active parameter based on submode
            switch(ui_ctx.constant_submode) {
                case 0: // Temperature
                    ui_ctx.state.constant_temp = encoder_get_position();
                    ESP_LOGD(TAG, "Const temp: %d", ui_ctx.state.constant_temp);
                    break;
                    
                case 1: // Plates
                    ui_ctx.state.constant_plates = encoder_get_position();
                    ESP_LOGD(TAG, "Const plates: %d", ui_ctx.state.constant_plates);
                    break;
                    
                case 2: // Duration
                    ui_ctx.state.constant_duration = encoder_get_position();
                    ESP_LOGD(TAG, "Const duration: %d", ui_ctx.state.constant_duration);
                    break;
                    
                case 3: // Ready to start
                    // Encoder not used
                    break;
            }
            break;
            
        case UI_EVENT_ENCODER_BUTTON:
            if (ui_ctx.constant_submode < 3) {
                // âœ… Move to next parameter
                ui_ctx.constant_submode++;
                
                ESP_LOGI(TAG, "Const setup: advancing to submode %d", ui_ctx.constant_submode);
                
                // âœ… Reconfigure encoder for next parameter
                switch(ui_ctx.constant_submode) {
                    case 1: // Plates
                        encoder_set_bounds(1, 2);
                        encoder_set_wrap(false);
                        encoder_set_position(ui_ctx.state.constant_plates);
                        break;
                        
                    case 2: // Duration
                        encoder_set_bounds(10, 600);  // 10s to 10min
                        encoder_set_wrap(false);
                        encoder_set_position(ui_ctx.state.constant_duration);
                        break;
                        
                    case 3: // Ready to start
                        // No encoder needed - just show "Press to start"
                        ESP_LOGI(TAG, "Ready to start: %dC, %d plates, %ds",
                                 ui_ctx.state.constant_temp,
                                 ui_ctx.state.constant_plates,
                                 ui_ctx.state.constant_duration);
                        break;
                }
            } else {
                // âœ… Start button pressed (submode 3)
                ESP_LOGI(TAG, "Starting constant mode: %dC, %d plates, %ds",
                         ui_ctx.state.constant_temp,
                         ui_ctx.state.constant_plates,
                         ui_ctx.state.constant_duration);
                
                // Transition to running mode
                ui_ctx.state.mode = UI_MODE_CONSTANT_RUNNING;
                ui_ctx.constant_submode = 0;  // Reset for next time
    ui_ctx.profile_submode = 0;
                
                // main.c will detect this transition and call handle_constant_start()
            }
            break;
            
        default:
            break;
    }
}

static void handle_constant_running_event(ui_event_type_t event) {
    // Only button long press to stop (handled in main.c)
}

static void handle_test_event(ui_event_type_t event) {
    if (event == UI_EVENT_ENCODER_BUTTON) {
        // Exit test mode
        ESP_LOGI(TAG, "Exiting test mode");
        ui_ctx.state.mode = UI_MODE_MENU;
        encoder_set_bounds(0, MENU_ITEM_COUNT - 1);
        encoder_set_wrap(true);
        encoder_set_position(0);
    }
}
