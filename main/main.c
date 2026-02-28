// ============================================================================
// REFLOW CONTROLLER - MAIN APPLICATION
// ============================================================================
//
// ESP32-based reflow soldering station controller with:
// - Dual-zone temperature control (expandable to more zones)
// - PID-based heating control
// - Multiple reflow profiles (lead-free, leaded, custom)
// - Safety monitoring and emergency shutdown
// - OLED display with rotary encoder UI
// - Real-time temperature graphing
//
// Hardware:
// - ESP32 (dual-core)
// - 2x K-type thermocouples with MAX6675 (or thermistors with ADC)
// - 2x SSR for heating element control
// - Cooling fan with PWM control
// - 128x64 OLED display (I2C)
// - Rotary encoder with push button
// - Buzzer for audio feedback
// - RGB LEDs for status indication
//
// Architecture:
// - Core 1: Real-time tasks (safety, temperature, PID control)
// - Core 0: UI tasks (display, encoder, profile management)
// - FreeRTOS for task scheduling and synchronization
// - Modular component design with clean APIs
//
// ============================================================================

// ============================================================================
// REFLOW CONTROLLER - MAIN APPLICATION
// ============================================================================
//
// ESP32-based reflow soldering station controller with:
// - Dual-zone temperature control (expandable to more zones)
// - PID-based heating control
// - Multiple reflow profiles (lead-free, leaded, custom)
// - Safety monitoring and emergency shutdown
// - OLED display with rotary encoder UI
// - Real-time temperature graphing
//
// Hardware:
// - ESP32 (dual-core)
// - 2x K-type thermocouples with MAX6675 (or thermistors with ADC)
// - 2x SSR for heating element control
// - Cooling fan with PWM control
// - 128x64 OLED display (I2C)
// - Rotary encoder with push button
// - Buzzer for audio feedback
// - RGB LEDs for status indication
//
// Architecture:
// - Core 1: Real-time tasks (safety, temperature, PID control)
// - Core 0: UI tasks (display, encoder, profile management)
// - FreeRTOS for task scheduling and synchronization
// - Modular component design with clean APIs
//
// ============================================================================

// ============================================================================
// INCLUDES
// ============================================================================

#include "reflow_config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"

#include "temperature.h"
#include "pid.h"
#include "profile.h"
#include "ui.h"
#include "display.h"
#include "temp_display.h"
#include "buzzer.h"
#include "safety.h"
#include "ssr.h"
#include "cooling.h"
#include "led_control.h"
#include "encoder.h"

static const char *TAG = "REFLOW";

// ============================================================================
// TASK PRIORITIES & STACK SIZES
// ============================================================================

#define PRIORITY_CRITICAL 5
#define PRIORITY_HIGH 4
#define PRIORITY_NORMAL 3
#define PRIORITY_LOW 2
#define PRIORITY_IDLE 1

#define STACK_SIZE_SMALL 2048
#define STACK_SIZE_MEDIUM 4096
#define STACK_SIZE_LARGE 8192

// ============================================================================
// QUEUES & SYNCHRONIZATION
// ============================================================================

static QueueHandle_t temp_queue = NULL;
static QueueHandle_t ui_event_queue = NULL;
static SemaphoreHandle_t profile_mutex = NULL;

// ============================================================================
// TASK HANDLES
// ============================================================================

static TaskHandle_t safety_task_handle = NULL;
static TaskHandle_t temp_task_handle = NULL;
static TaskHandle_t pid_task_handle = NULL;
static TaskHandle_t ui_task_handle = NULL;
static TaskHandle_t profile_task_handle = NULL;
static TaskHandle_t temp_display_task_handle = NULL;  // Temperature grid display

// ============================================================================
// SYSTEM STATE
// ============================================================================

static volatile bool system_running = true;
static volatile bool emergency_stop = false;

// ============================================================================
// DATA STRUCTURES
// ============================================================================

typedef struct {
    float temps[REFLOW_MAX_PLATES];                    // Temperature readings (Â°C)
    uint16_t raw_adc[REFLOW_MAX_PLATES];               // Raw ADC values
    temp_sensor_state_t states[REFLOW_MAX_PLATES];     // Sensor states
    uint32_t timestamp;                                 // Reading timestamp (ms)
} temp_reading_t;

// ============================================================================
// FORWARD DECLARATIONS
// ============================================================================

static void system_shutdown(void);
static void handle_profile_start(void);
static void handle_profile_stop(void);
static void handle_constant_start(void);
static void handle_constant_stop(void);
static void emergency_shutdown_callback(safety_error_t error);

// ============================================================================
// TASK 1: Safety monitor (Core 1, Highest Priority)
// ============================================================================
//
// Monitors system safety conditions:
// - Temperature sensor health
// - Temperature limits
// - SSR output verification
// - System watchdog
//
// Runs at REFLOW_SAFETY_CHECK_INTERVAL_MS (100ms default)
//
// ============================================================================

void safety_monitor_task(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    temp_reading_t reading;
    
    // Register with Hardware Watchdog
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    
    ESP_LOGI(TAG, "Safety monitor task started on core %d", xPortGetCoreID());
    ESP_LOGI(TAG, "Safety task registered with HW Watchdog");
    
    while(system_running) {
        // Feed the watchdog - tell TWDT this task is alive
        esp_task_wdt_reset();
        
        if (xQueuePeek(temp_queue, &reading, 0) == pdTRUE) {
            
            // Check temperatures with safety system
            safety_check_temperatures(reading.temps, REFLOW_MAX_PLATES, reading.states);
            
            // Check SSR health
            uint16_t ssr_outputs[REFLOW_MAX_PLATES];
            for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
                ssr_outputs[i] = ssr_get_output(i);
            }
            safety_check_ssr_health(ssr_outputs, REFLOW_MAX_PLATES, reading.temps);
            
            // Feed watchdog (software, in safety.c)
            safety_feed_watchdog();
        }
        
        if (emergency_stop) {
            ESP_LOGE(TAG, "Emergency stop triggered - shutting down");
            ui_show_message("EMERGENCY STOP!", 0);
            system_shutdown();
            break;
        }
        
        
        // Update flashing LED states (for FLASH_RED, FLASH_PURPLE)
        led_update_flash();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(REFLOW_SAFETY_CHECK_INTERVAL_MS));
    }
    
    // Unregister from watchdog before exiting
    esp_task_wdt_delete(NULL);
    
    ESP_LOGW(TAG, "Safety monitor task exiting");
    vTaskDelete(NULL);
}

// ============================================================================
// TASK 2: Temperature reading (Core 1, High Priority)
// ============================================================================
//
// Reads temperature sensors and updates LEDs:
// - Multi-sample ADC reading
// - Sliding window filtering
// - Sensor fault detection
// - LED status updates
//
// Runs at REFLOW_TEMP_READ_INTERVAL_MS (200ms default)
//
// ============================================================================

void temperature_task(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    temp_reading_t reading;
    
    ESP_LOGI(TAG, "Temperature task started on core %d", xPortGetCoreID());
    
    while(system_running) {
        reading.timestamp = xTaskGetTickCount();
        
        // Read all sensors
        for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
            reading.temps[i] = temp_read((temp_sensor_id_t)i);
            reading.raw_adc[i] = temp_get_adc((temp_sensor_id_t)i);
            reading.states[i] = temp_get_state((temp_sensor_id_t)i);
            
            // Update LEDs based on temperature (if sensor OK)
            if (reading.states[i] == TEMP_STATE_OK) {
                led_update_temperature(i, reading.temps[i]);
            } else {
                // Sensor error - flash purple LED (error)
                led_set_state(i, LED_STATE_FLASH_PURPLE);
                
                ESP_LOGW(TAG, "Sensor %d error: state=%d",
                         i, reading.states[i]);
            }
        }
        
        // Send to queue
        if (xQueueSend(temp_queue, &reading, 0) != pdTRUE) {
            // Queue full, drop oldest
            temp_reading_t dummy;
            xQueueReceive(temp_queue, &dummy, 0);
            xQueueSend(temp_queue, &reading, 0);
        }
        
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(REFLOW_TEMP_READ_INTERVAL_MS));
    }
    
    ESP_LOGW(TAG, "Temperature task exiting");
    vTaskDelete(NULL);
}

// ============================================================================
// TASK 3: PID control and SSR management (Core 1, High Priority)
// ============================================================================
//
// Controls heating elements via PID:
// - Receives temperature readings from queue
// - Computes PID output for each zone
// - Updates SSR duty cycles
// - Manages cooling fan
//
// Update rate: REFLOW_TEMP_READ_INTERVAL_MS (queue-driven, 200ms default)
//
// ============================================================================

void pid_control_task(void *pvParameters) {
    pid_controller_t pid[REFLOW_MAX_PLATES];
    temp_reading_t reading;
    bool pid_initialized = false;
    
    // Register with Hardware Watchdog
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    
    ESP_LOGI(TAG, "PID control task started on core %d", xPortGetCoreID());
    ESP_LOGI(TAG, "PID task registered with HW Watchdog");
    
    while(system_running) {
        // Feed the watchdog
        esp_task_wdt_reset();
        
        if (xQueueReceive(temp_queue, &reading, portMAX_DELAY) == pdTRUE) {
            
            // Update cooling fan (auto mode) - find max temperature
            float max_temp = reading.temps[0];
            for (int i = 1; i < REFLOW_MAX_PLATES; i++) {
                if (reading.temps[i] > max_temp) {
                    max_temp = reading.temps[i];
                }
            }
            cooling_auto_adjust(max_temp);
            
            if (profile_is_active()) {
                
                if (!pid_initialized) {
                    ESP_LOGI(TAG, "Initializing PID controllers");
                    
                    pid_params_t params = profile_get_pid_params();
                    
                    // Initialize all PID controllers
                    for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
                        pid_init(&pid[i], params.kp, params.ki, params.kd);
                        pid_set_limits(&pid[i], params.max_integral, params.max_output);
                    }
                    pid_initialized = true;
                    
                    cooling_set_mode(COOLING_MODE_AUTO);
                }
                
                float setpoint = profile_get_current_setpoint();
                uint8_t active_plates = profile_get_plate_count();
                
                // Control only active plates
                for (int i = 0; i < active_plates && i < REFLOW_MAX_PLATES; i++) {
                    if (reading.states[i] != TEMP_STATE_OK) {
                        ssr_set_output(i, 0);
                        ESP_LOGW(TAG, "Plate %d SSR OFF - sensor error", i);
                        continue;
                    }
                    
                    pid_set_setpoint(&pid[i], setpoint);
                    float output = pid_compute(&pid[i], reading.temps[i]);
                    
                    ssr_set_output(i, (uint16_t)output);
                    safety_register_ssr_output(i, (uint16_t)output);
                }
                
                // Explicitly turn OFF inactive plates
                for (int i = active_plates; i < REFLOW_MAX_PLATES; i++) {
                    ssr_set_output(i, 0);
                    safety_register_ssr_output(i, 0);
                }
                
            } else {
                if (pid_initialized) {
                    ESP_LOGI(TAG, "Profile stopped - resetting PID");
                    pid_initialized = false;
                    
                    // Reset all PIDs
                    for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
                        pid_reset(&pid[i]);
                    }
                    
                    cooling_set_mode(COOLING_MODE_AUTO);
                }
                
                // Turn off all SSRs
                for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
                    ssr_set_output(i, 0);
                }
            }
        }
    }
    
    // Cleanup - turn off all
    for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
        ssr_set_output(i, 0);
    }
    cooling_fan_off();
    
    // Unregister from watchdog before exiting
    esp_task_wdt_delete(NULL);
    
    ESP_LOGW(TAG, "PID control task exiting");
    vTaskDelete(NULL);
}

// ============================================================================
// TASK 4: UI and encoder handling (Core 0, Low Priority)
// ============================================================================
//
// Handles user interface:
// - Display updates
// - Encoder rotation and button events
// - Menu navigation
// - Profile start/stop
//
// Runs at REFLOW_UI_REFRESH_RATE_MS (100ms default)
//
// ============================================================================

void ui_task(void *pvParameters) {
    encoder_event_data_t encoder_event;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    temp_reading_t current_temps;
    
    ESP_LOGI(TAG, "UI task started on core %d", xPortGetCoreID());
    
    while(system_running) {
        // Update temperatures for display
        if (xQueuePeek(temp_queue, &current_temps, 0) == pdTRUE) {
            ui_update_temperatures(current_temps.temps[0], current_temps.temps[1]);
            
            // If profile is running, update temp history
            if (profile_is_active()) {
                float setpoint = profile_get_current_setpoint();
                ui_update_temp_history(current_temps.temps, setpoint);
            }
        }
        
        // Update display
        ui_update_display();
        
        // Handle encoder events
        while (xQueueReceive(ui_event_queue, &encoder_event, 0) == pdTRUE) {
            
            ESP_LOGD(TAG, "Encoder event: %d, position: %ld",
                     encoder_event.event, encoder_event.position);
            
            // Get current UI state ONCE (more efficient)
            ui_state_t ui_state;
            ui_get_state(&ui_state);
            ui_mode_t current_mode = ui_state.mode;
            
            switch(encoder_event.event) {
                case ENCODER_EVENT_CW:
                    ui_handle_event(UI_EVENT_ENCODER_CW);
                    
                    // Subtle tick feedback for rotation
                    buzzer_tick();
                    
                    ESP_LOGD(TAG, "Encoder CW -> position %ld", encoder_event.position);
                    break;
                    
                case ENCODER_EVENT_CCW:
                    ui_handle_event(UI_EVENT_ENCODER_CCW);
                    
                    // Subtle tick feedback for rotation
                    buzzer_tick();
                    
                    ESP_LOGD(TAG, "Encoder CCW -> position %ld", encoder_event.position);
                    break;
                    
                case ENCODER_EVENT_BUTTON_PRESS:
                    // Just notify UI and log
                    ui_handle_event(UI_EVENT_BUTTON_PRESS);
                    ESP_LOGI(TAG, "Button pressed");
                    break;
                    
                case ENCODER_EVENT_BUTTON_RELEASE:
                    ui_handle_event(UI_EVENT_BUTTON_RELEASE);
                    ESP_LOGI(TAG, "Button released");
                    break;
                    
                case ENCODER_EVENT_BUTTON_CLICK:
                    // Short press - execute action
                    ESP_LOGI(TAG, "Button clicked at position %ld", encoder_event.position);
                    
                    // Click feedback
                    buzzer_beep(REFLOW_BUZZER_BEEP_MS);
                    
                    // Store mode BEFORE ui_handle_event (it may change mode!)
                    ui_mode_t mode_before_event = current_mode;
                    
                    // Handle UI event (may change mode)
                    ui_handle_event(UI_EVENT_ENCODER_BUTTON);
                    
                    // Get NEW state after event
                    ui_get_state(&ui_state);
                    
                    // Check if we transitioned to running mode
                    if (mode_before_event == UI_MODE_PROFILE_SELECT &&
                        ui_state.mode == UI_MODE_PROFILE_RUNNING) {
                        // Profile was just started
                        handle_profile_start();
                    } else if (mode_before_event == UI_MODE_CONSTANT_SETUP &&
                               ui_state.mode == UI_MODE_CONSTANT_RUNNING) {
                        // Constant mode was just started
                        handle_constant_start();
                    }
                    break;
                    
                case ENCODER_EVENT_BUTTON_LONG:
                    // Long press - encoder.c already calculated timing
                    ESP_LOGW(TAG, "Button LONG PRESS");
                    
                    // Warning feedback
                    buzzer_play_pattern(BUZZER_PATTERN_WARNING);
                    
                    // Long press actions based on current mode
                    if (current_mode == UI_MODE_PROFILE_RUNNING) {
                        ESP_LOGI(TAG, "Stopping profile (long press)");
                        handle_profile_stop();
                        ui_show_message("ABORTED", REFLOW_MESSAGE_DEFAULT_MS);
                        
                        // Return to menu using proper setter
                        ui_set_mode(UI_MODE_MENU);
                        
                    } else if (current_mode == UI_MODE_CONSTANT_RUNNING) {
                        ESP_LOGI(TAG, "Stopping constant mode (long press)");
                        handle_constant_stop();
                        ui_show_message("STOPPED", REFLOW_MESSAGE_DEFAULT_MS);
                        
                        // Return to menu using proper setter
                        ui_set_mode(UI_MODE_MENU);
                        
                    } else if (current_mode == UI_MODE_PROFILE_SELECT ||
                               current_mode == UI_MODE_CONSTANT_SETUP) {
                        ESP_LOGI(TAG, "Exiting setup mode (long press)");
                        ui_show_message("CANCELLED", REFLOW_MESSAGE_SHORT_MS);
                        
                        // Return to menu using proper setter
                        ui_set_mode(UI_MODE_MENU);
                    }
                    break;
                    
                default:
                    ESP_LOGW(TAG, "Unknown encoder event: %d", encoder_event.event);
                    break;
            }
        }
        
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(REFLOW_UI_REFRESH_RATE_MS));
    }
    
    ESP_LOGW(TAG, "UI task exiting");
    vTaskDelete(NULL);
}

// ============================================================================
// TASK 5: Profile manager (Core 0, Normal Priority)
// ============================================================================
//
// Manages reflow profile execution:
// - Updates profile state machine
// - Tracks profile progress
// - Handles profile completion
//
// Runs at REFLOW_PROFILE_UPDATE_INTERVAL_MS (1000ms default)
//
// ============================================================================

void profile_manager_task(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    ESP_LOGI(TAG, "Profile manager task started on core %d", xPortGetCoreID());
    
    while(system_running) {
        if (profile_is_active()) {
            xSemaphoreTake(profile_mutex, portMAX_DELAY);
            profile_update();
            xSemaphoreGive(profile_mutex);
            
            if (profile_is_complete()) {
                ESP_LOGI(TAG, "Profile completed successfully");
                profile_stop();
                
                // Play completion sound
                buzzer_play_pattern(BUZZER_PATTERN_COMPLETE);
                
                // LED celebration - blink green 3 times (all LEDs)
                for (int i = 0; i < 3; i++) {
                    for (int led = 0; led < REFLOW_MAX_PLATES; led++) {
                        led_set_state(led, LED_STATE_HOT);
                    }
                    vTaskDelay(pdMS_TO_TICKS(REFLOW_LED_CELEBRATION_ON_MS));
                    
                    led_all_off();
                    vTaskDelay(pdMS_TO_TICKS(REFLOW_LED_CELEBRATION_OFF_MS));
                }
                
                // Final green (success) - all LEDs
                for (int led = 0; led < REFLOW_MAX_PLATES; led++) {
                    led_set_state(led, LED_STATE_HOT);
                }
                
                ui_show_message("COMPLETE!", REFLOW_MESSAGE_LONG_MS);
                
                // UI will handle mode transition automatically
            }
        }
        
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(REFLOW_PROFILE_UPDATE_INTERVAL_MS));
    }
    
    ESP_LOGW(TAG, "Profile manager task exiting");
    vTaskDelete(NULL);
}

// ============================================================================
// TASK 6: Temperature display (Core 0, Low Priority)
// ============================================================================
//
// Updates secondary OLED display with temperature grid:
// - Shows all 6 hotplate temperatures
// - Displays status indicators (OK, ER, --)
// - Shows target temperature and elapsed time
// - Updates profile name and state
//
// Runs at REFLOW_DISPLAY_TEMP_UPDATE_MS (200ms default)
//
// ============================================================================

void temp_display_task(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    temp_reading_t reading;
    uint32_t profile_start_time = 0;
    bool profile_was_active = false;
    
    ESP_LOGI(TAG, "Temperature display task started on core %d", xPortGetCoreID());
    
    while(system_running) {
        // Get latest temperature reading
        if (xQueuePeek(temp_queue, &reading, 0) == pdTRUE) {
            
            // Update temperature grid with all 6 plates
            temp_display_update(reading.temps, reading.states, REFLOW_MAX_PLATES);
            
            // Update profile information if running
            if (profile_is_active()) {
                // Track profile start time
                if (!profile_was_active) {
                    profile_start_time = xTaskGetTickCount() * portTICK_PERIOD_MS / 1000;
                    profile_was_active = true;
                    ESP_LOGI(TAG, "Profile started - tracking time");
                }
                
                // Calculate elapsed time
                uint32_t current_time = xTaskGetTickCount() * portTICK_PERIOD_MS / 1000;
                uint32_t elapsed = current_time - profile_start_time;
                temp_display_set_time(elapsed);
                
                // Get profile info using mutex
                xSemaphoreTake(profile_mutex, portMAX_DELAY);
                
                // Get target temperature (use first active plate's setpoint)
                uint8_t active_plates = profile_get_plate_count();
                if (active_plates > 0) {
                    float setpoint = profile_get_current_setpoint();
                    temp_display_set_target(setpoint);
                }
                
                // Get profile name
                const char *profile_name = "Unknown";
                if (profile_get_current_profile_id() != PROFILE_ID_NONE) {
                    profile_name = profile_get_name(profile_get_current_profile_id());
                }
                temp_display_set_profile(profile_name);
                
                // Set state based on profile phase
                // TODO: Get actual phase from profile.c if available
                temp_display_set_state("REFLOW");
                
                xSemaphoreGive(profile_mutex);
                
            } else {
                // No profile running
                if (profile_was_active) {
                    ESP_LOGI(TAG, "Profile stopped");
                    profile_was_active = false;
                }
                
                temp_display_set_profile("None");
                temp_display_set_state("IDLE");
                temp_display_set_target(0.0f);
                temp_display_set_time(0);
            }
            
            // Check for sensor errors
            for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
                if (reading.states[i] != TEMP_STATE_OK) {
                    temp_display_show_error(i, "Sensor");
                } else {
                    // Clear error for this plate if it was set
                    // (temp_display clears errors on next update with OK state)
                }
            }
        }
        
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(REFLOW_DISPLAY_TEMP_UPDATE_MS));
    }
    
    ESP_LOGW(TAG, "Temperature display task exiting");
    vTaskDelete(NULL);
}

// ============================================================================
// EMERGENCY SHUTDOWN CALLBACK
// ============================================================================

static void emergency_shutdown_callback(safety_error_t error) {
    ESP_LOGE(TAG, "EMERGENCY CALLBACK TRIGGERED: %s", 
             safety_error_to_string(error));
    
    // Suspend temperature display task immediately
    if (temp_display_task_handle) {
        vTaskSuspend(temp_display_task_handle);
        ESP_LOGW(TAG, "Temperature display task suspended");
    }
    
    // Trigger full system shutdown
    system_shutdown();
}

// ============================================================================
// HELPER FUNCTIONS
// ============================================================================

static void system_shutdown(void) {
    ESP_LOGW(TAG, "System shutdown initiated");
    
    system_running = false;
    
    // Turn off all heating
    ssr_emergency_shutdown();
    
    // Stop profile if active
    if (profile_is_active()) {
        profile_stop();
    }
    
    // Turn on cooling to max
    cooling_fan_max();
    
    // Emergency alarm
    buzzer_play_pattern(BUZZER_PATTERN_EMERGENCY);

    if (temp_display_task_handle) {
        vTaskSuspend(temp_display_task_handle);
    }
    if (ui_task_handle) {
        vTaskSuspend(ui_task_handle);
    }
    
    // Show emergency message on main UI
    ui_show_message("EMERGENCY STOP", 0);
    
    // Flash red LEDs - all plates
    ESP_LOGE(TAG, "EMERGENCY - FLASHING RED LEDS ");
    
    for (int i = 0; i < 10; i++) {
        led_all_off();
        vTaskDelay(pdMS_TO_TICKS(REFLOW_LED_BLINK_FAST_MS));
        
        for (int led = 0; led < REFLOW_MAX_PLATES; led++) {
            led_set_state(led, LED_STATE_CRITICAL);
        }
        vTaskDelay(pdMS_TO_TICKS(REFLOW_LED_BLINK_FAST_MS));
    }
    
    // Leave in flashing state - all plates
    for (int led = 0; led < REFLOW_MAX_PLATES; led++) {
        led_set_state(led, LED_STATE_FLASH_RED);
    }
    
    ESP_LOGW(TAG, "System shutdown complete");
}

static void handle_profile_start(void) {
    ui_state_t ui_state;
    ui_get_state(&ui_state);
    
    ESP_LOGI(TAG, "Starting profile: %d with %d plates",
             ui_state.selected_profile, ui_state.selected_plates);
    
    // Validate profile
    if (!profile_validate(ui_state.selected_profile)) {
        ESP_LOGE(TAG, "Invalid profile!");
        ui_show_message("INVALID PROFILE", REFLOW_MESSAGE_DEFAULT_MS);
        buzzer_play_pattern(BUZZER_PATTERN_ERROR);
        
        // LED feedback - ERROR (all plates)
        for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
            led_set_state(i, LED_STATE_FLASH_RED);
        }
        vTaskDelay(pdMS_TO_TICKS(REFLOW_MESSAGE_SHORT_MS));
        
        ui_set_mode(UI_MODE_PROFILE_SELECT);
        return;
    }
    
    // Clear temperature history before starting
    ui_clear_temp_history();
    
    // Start profile
    esp_err_t ret = profile_start(ui_state.selected_profile, ui_state.selected_plates);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start profile: %s", esp_err_to_name(ret));
        ui_show_message("START FAILED", REFLOW_MESSAGE_DEFAULT_MS);
        buzzer_play_pattern(BUZZER_PATTERN_ERROR);
        
        // LED feedback - ERROR (all plates)
        for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
            led_set_state(i, LED_STATE_FLASH_RED);
        }
        vTaskDelay(pdMS_TO_TICKS(REFLOW_MESSAGE_SHORT_MS));
        
        ui_set_mode(UI_MODE_PROFILE_SELECT);
        return;
    }
    
    const char *name = profile_get_name(ui_state.selected_profile);
    ESP_LOGI(TAG, "Profile started: %s", name);
    ui_show_message("STARTING...", REFLOW_MESSAGE_DEFAULT_MS);
    
    // Success feedback
    buzzer_play_pattern(BUZZER_PATTERN_SUCCESS);
    
    // LED feedback - AMBER (heating up) - all plates
    for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
        led_set_state(i, LED_STATE_VERY_HOT);
    }
}

static void handle_profile_stop(void) {
    ESP_LOGI(TAG, "Stopping profile");
    
    profile_stop();
    
    // Emergency cooling
    cooling_fan_max();
    
    // Turn off all SSRs
    for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
        ssr_set_output(i, 0);
    }
    
    ESP_LOGI(TAG, "Profile stopped");
}

static void handle_constant_start(void) {
    ui_state_t ui_state;
    ui_get_state(&ui_state);
    
    ESP_LOGI(TAG, "Starting constant mode: %dC, %d plates, %ds",
             ui_state.constant_temp,
             ui_state.constant_plates,
             ui_state.constant_duration);
    
    // Validate parameters
    if (ui_state.constant_temp < REFLOW_CONSTANT_TEMP_MIN ||
        ui_state.constant_temp > REFLOW_CONSTANT_TEMP_MAX) {
        ESP_LOGE(TAG, "Invalid temperature: %d", ui_state.constant_temp);
        ui_show_message("INVALID TEMP", REFLOW_MESSAGE_DEFAULT_MS);
        buzzer_play_pattern(BUZZER_PATTERN_ERROR);
        
        for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
            led_set_state(i, LED_STATE_FLASH_RED);
        }
        vTaskDelay(pdMS_TO_TICKS(REFLOW_MESSAGE_SHORT_MS));
        
        ui_set_mode(UI_MODE_CONSTANT_SETUP);
        return;
    }
    
    if (ui_state.constant_duration < REFLOW_CONSTANT_DURATION_MIN ||
        ui_state.constant_duration > REFLOW_CONSTANT_DURATION_MAX) {
        ESP_LOGE(TAG, "Invalid duration: %d", ui_state.constant_duration);
        ui_show_message("INVALID TIME", REFLOW_MESSAGE_DEFAULT_MS);
        buzzer_play_pattern(BUZZER_PATTERN_ERROR);
        
        for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
            led_set_state(i, LED_STATE_FLASH_RED);
        }
        vTaskDelay(pdMS_TO_TICKS(REFLOW_MESSAGE_SHORT_MS));
        
        ui_set_mode(UI_MODE_CONSTANT_SETUP);
        return;
    }
    
    // Clear temperature history
    ui_clear_temp_history();
    
    // Start constant mode with new API
    esp_err_t ret = profile_start_constant(
        (float)ui_state.constant_temp,
        ui_state.constant_duration,
        ui_state.constant_plates
    );
    
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start constant mode: %s", esp_err_to_name(ret));
        ui_show_message("START FAILED", REFLOW_MESSAGE_DEFAULT_MS);
        buzzer_play_pattern(BUZZER_PATTERN_ERROR);
        
        for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
            led_set_state(i, LED_STATE_FLASH_RED);
        }
        vTaskDelay(pdMS_TO_TICKS(REFLOW_MESSAGE_SHORT_MS));
        
        ui_set_mode(UI_MODE_CONSTANT_SETUP);
        return;
    }
    
    ESP_LOGI(TAG, "Constant mode started successfully");
    ui_show_message("STARTING...", REFLOW_MESSAGE_DEFAULT_MS);
    
    // Success feedback
    buzzer_play_pattern(BUZZER_PATTERN_SUCCESS);
    
    for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
        led_set_state(i, LED_STATE_VERY_HOT);
    }
}

static void handle_constant_stop(void) {
    ESP_LOGI(TAG, "Stopping constant mode");
    
    // Stop profile
    profile_stop();
    
    // Emergency cooling
    cooling_fan_max();
    
    // Turn off all SSRs
    for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
        ssr_set_output(i, 0);
    }
    
    ESP_LOGI(TAG, "Constant mode stopped");
}

// ============================================================================
// MAIN
// ============================================================================

void app_main(void) {
    ESP_LOGI(TAG, "===========================================");
    ESP_LOGI(TAG, "Reflow Controller v%d.%d Starting...",
             REFLOW_HW_VERSION_MAJOR, REFLOW_HW_VERSION_MINOR);
    ESP_LOGI(TAG, "===========================================");
    
    esp_err_t ret;
    
    // ========================================
    // STEP 1: Initialize components
    // ========================================
    
    // 1. Temperature system - 6 hotplates
    temp_sensor_config_t temp_configs[REFLOW_MAX_PLATES] = {
        {
            .adc_pin = REFLOW_THERMISTOR_HP1_PIN,
            .name = "HP1",
            .offset_calibration = 0.0f,
            .gain_calibration = 1.0f
        },
        {
            .adc_pin = REFLOW_THERMISTOR_HP2_PIN,
            .name = "HP2",
            .offset_calibration = 0.0f,
            .gain_calibration = 1.0f
        },
        {
            .adc_pin = REFLOW_THERMISTOR_HP3_PIN,
            .name = "HP3",
            .offset_calibration = 0.0f,
            .gain_calibration = 1.0f
        },
        {
            .adc_pin = REFLOW_THERMISTOR_HP4_PIN,
            .name = "HP4",
            .offset_calibration = 0.0f,
            .gain_calibration = 1.0f
        },
        {
            .adc_pin = REFLOW_THERMISTOR_HP5_PIN,
            .name = "HP5",
            .offset_calibration = 0.0f,
            .gain_calibration = 1.0f
        },
        {
            .adc_pin = REFLOW_THERMISTOR_HP6_PIN,
            .name = "HP6",
            .offset_calibration = 0.0f,
            .gain_calibration = 1.0f
        }
    };
    
    ret = temp_init(temp_configs, REFLOW_MAX_PLATES);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Temperature init failed: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "Temperature system initialized");
    
    // 2. SSR driver
    ret = ssr_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SSR init failed: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "SSR driver initialized");
    
    // 3. Cooling fan - uses defaults from reflow_config.h
    ret = cooling_init(NULL);  // NULL = use defaults
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Cooling init failed: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "Cooling fan initialized");
    
    // 4. Buzzer
    ret = buzzer_init(NULL);  // NULL = use defaults
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Buzzer init failed: %s", esp_err_to_name(ret));
        // Continue anyway - non-critical
    } else {
        ESP_LOGI(TAG, "Buzzer initialized");
    }
    
    // 5. LED control
    ret = led_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "LED init failed: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "LED control initialized");
    
    // Show "booting" status during init - all LEDs
    for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
        led_set_state(i, LED_STATE_VERY_HOT);
    }
    
    // 6. Display (BEFORE UI!)
    ret = display_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Display init failed: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "Display initialized");
    

    // 6b. Temperature grid display (secondary OLED)
#if REFLOW_DISPLAY_TEMP_ENABLED
    ESP_LOGI(TAG, "Initializing temperature display...");
    ret = temp_display_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Temperature display init failed - continuing without it");
    } else {
        ESP_LOGI(TAG, "Temperature display initialized");
    }
#else
    ESP_LOGI(TAG, "Temperature display disabled in config");
#endif

    // Display shows version, let it be visible
    vTaskDelay(pdMS_TO_TICKS(REFLOW_BOOT_SPLASH_MS));
    
    // 7. Safety system
    safety_config_t safety_cfg = SAFETY_CONFIG_DEFAULT();
    safety_cfg.on_critical = emergency_shutdown_callback;
    safety_cfg.on_error = NULL;  // Optional: pridėti error callback
    safety_cfg.sound_alarms = true;

    ret = safety_init(&safety_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Safety init failed: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, " Safety system initialized");
    
    // 8. Profile manager
    ret = profile_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Profile init failed: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, " Profile manager initialized");
    
    // ========================================
    // STEP 2: Create queues and mutexes
    // ========================================
    
    temp_queue = xQueueCreate(10, sizeof(temp_reading_t));
    if (temp_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create temp_queue");
        return;
    }
    
    // Create UI event queue FIRST
    ui_event_queue = xQueueCreate(20, sizeof(encoder_event_data_t));
    if (ui_event_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create ui_event_queue");
        return;
    }
    
    profile_mutex = xSemaphoreCreateMutex();
    if (profile_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create profile_mutex");
        return;
    }
    
    ESP_LOGI(TAG, " Queues and mutexes created");
    
    // ========================================
    // STEP 3: Initialize encoder (after queue!)
    // ========================================
    
    encoder_config_t encoder_cfg = ENCODER_CONFIG_DEFAULT(ui_event_queue);
    ret = encoder_init(&encoder_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Encoder init failed: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, " Encoder initialized");
    
    // Set initial bounds for main menu
    encoder_set_bounds(0, 3);  // 4 menu items (0-3)
    encoder_set_wrap(true);
    
    // ========================================
    // STEP 4: Initialize UI (after display & encoder!)
    // ========================================
    
    ret = ui_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UI init failed: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "UI system initialized");
    
    // ========================================
    // STEP 5: Create tasks
    // ========================================
    
    BaseType_t task_ret;
    
    // Safety monitor (Core 1, highest priority)
    task_ret = xTaskCreatePinnedToCore(
        safety_monitor_task,
        "safety",
        STACK_SIZE_MEDIUM,
        NULL,
        PRIORITY_CRITICAL,
        &safety_task_handle,
        1
    );
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create safety task");
        return;
    }
    
    // Temperature reading (Core 1, high priority)
    task_ret = xTaskCreatePinnedToCore(
        temperature_task,
        "temp",
        STACK_SIZE_MEDIUM,
        NULL,
        PRIORITY_HIGH,
        &temp_task_handle,
        1
    );
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create temperature task");
        return;
    }
    
    // PID control (Core 1, high priority)
    task_ret = xTaskCreatePinnedToCore(
        pid_control_task,
        "pid",
        STACK_SIZE_MEDIUM,
        NULL,
        PRIORITY_HIGH,
        &pid_task_handle,
        1
    );
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create PID task");
        return;
    }
    
    // UI (Core 0, low priority)
    task_ret = xTaskCreatePinnedToCore(
        ui_task,
        "ui",
        STACK_SIZE_LARGE,
        NULL,
        PRIORITY_LOW,
        &ui_task_handle,
        0
    );
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create UI task");
        return;
    }
    
    // Profile manager (Core 0, normal priority)
    task_ret = xTaskCreatePinnedToCore(
        profile_manager_task,
        "profile",
        STACK_SIZE_MEDIUM,
        NULL,
        PRIORITY_NORMAL,
        &profile_task_handle,
        0
    );
    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create profile task");
        return;
    }
    
    
    // Temperature display (Core 0, low priority) - if enabled
#if REFLOW_DISPLAY_TEMP_ENABLED
    if (temp_display_is_initialized()) {
        task_ret = xTaskCreatePinnedToCore(
            temp_display_task,
            "temp_disp",
            STACK_SIZE_MEDIUM,
            NULL,
            PRIORITY_LOW,
            &temp_display_task_handle,
            0
        );
        if (task_ret != pdPASS) {
            ESP_LOGE(TAG, "Failed to create temperature display task");
            // Continue anyway - non-critical
        } else {
            ESP_LOGI(TAG, "Temperature display task created");
        }
    }
#endif
    
    ESP_LOGI(TAG, "All tasks created successfully");
    ESP_LOGI(TAG, "===========================================");
    ESP_LOGI(TAG, "System ready. Free heap: %lu bytes", esp_get_free_heap_size());
    ESP_LOGI(TAG, "===========================================");
    
    // ========================================
    // STEP 6: Initialize Hardware Watchdog (TWDT)
    // ========================================
        
        ESP_LOGI(TAG, "Initializing Hardware Watchdog (TWDT)...");
        
        esp_task_wdt_config_t twdt_config = {
            .timeout_ms = REFLOW_HW_WATCHDOG_TIMEOUT_MS,
            .idle_core_mask = (1 << 0) | (1 << 1),    // Monitor both cores
            .trigger_panic = true,                     // Reset on timeout
        };
        
        ESP_ERROR_CHECK(esp_task_wdt_init(&twdt_config));
        ESP_LOGI(TAG, "Hardware Watchdog active (%d ms timeout)",
                 REFLOW_HW_WATCHDOG_TIMEOUT_MS);
        
        // Register main task with watchdog
        ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
        ESP_LOGI(TAG, "Main task registered with HW Watchdog");
        
        ESP_LOGI(TAG, "===========================================");
        ESP_LOGI(TAG, "System ready. Free heap: %lu bytes", esp_get_free_heap_size());
        ESP_LOGI(TAG, "===========================================");
        ESP_LOGI(TAG, "SAFETY: Pull-down resistors (10k) required on SSR pins!");
        ESP_LOGI(TAG, "SSR pins: HP1=%d, HP2=%d, HP3=%d, HP4=%d, HP5=%d, HP6=%d",
         REFLOW_SSR_HP1_PIN, REFLOW_SSR_HP2_PIN, REFLOW_SSR_HP3_PIN,
         REFLOW_SSR_HP4_PIN, REFLOW_SSR_HP5_PIN, REFLOW_SSR_HP6_PIN);
        ESP_LOGI(TAG, "===========================================");
        
    
    // Boot complete - green LEDs (all plates)
    for (int i = 0; i < REFLOW_MAX_PLATES; i++) {
        led_set_state(i, LED_STATE_HOT);
    }
    
    // Main loop - periodic stats
    while(1) {
        esp_task_wdt_reset();
        
        vTaskDelay(pdMS_TO_TICKS(REFLOW_STATS_LOG_INTERVAL_MS));
        
        uint32_t cw, ccw, clicks;
        encoder_get_stats(&cw, &ccw, &clicks);
        
        ESP_LOGI(TAG, "Stats: CW=%lu CCW=%lu Clicks=%lu Pos=%ld",
                 cw, ccw, clicks, encoder_get_position());
        
        ESP_LOGI(TAG, "Memory: free=%lu min=%lu",
                 esp_get_free_heap_size(),
                 esp_get_minimum_free_heap_size());
        
        // Profile memory stats
        if (profile_is_active()) {
            uint32_t allocated;
            char profile_name[32];
            if (profile_get_memory_stats(&allocated, profile_name) == ESP_OK) {
                ESP_LOGI(TAG, "Profile '%s': %lu bytes allocated",
                         profile_name, allocated);
            }
        }
    }
}


// **Hardware Safety Requirements:**
//
// ### KRITIŠKKAI SVARBU - Pull-down rezistoriai:**
//
// SSR Control Pins (PCB schematic):
//
//GPIO 18 (Front SSR) â”€â”€â”¬â”€â”€â†’ SSR Control
//                      â”‚
//                     10kÎ©
//                      â”‚
//                     GND
//
// GPIO 5 (Rear SSR) â”€â”€â”€â”¬â”€â”€â†’ SSR Control
//                       â”‚
//                      10kÎ©
//                       â”‚
//                      GND
//
//
// **KodÄ—l bÅ«tina:**
// - ESP32 reset'o metu GPIO pinai tampa floating (nei HIGH, nei LOW)
// - Be pull-down, SSR gali atsitiktinai Ä¯sijungti nuo triukÅ¡mÅ³
// - 10kÎ© rezistorius garantuoja SSR=OFF reset'o metu
//
// ## **Watchdog veikimo principas:**
//
// Normal Operation:
// â”œâ”€ Safety task feeds watchdog every 100ms
// â”œâ”€ PID task feeds watchdog every 200ms
// â””â”€ Main task feeds watchdog every 10s
// Result: System runs normally
//
// Task Hangs (e.g. infinite loop):
// â”œâ”€ Safety task hangs â†’ no feed for 3000ms
// â”œâ”€ TWDT timeout reached (3s)
// â”œâ”€ ESP32 triggers hardware reset
// â”œâ”€ All GPIO pins go to default state (input/floating)
// â”œâ”€ Pull-down resistors force SSR=OFF
// â””â”€ System reboots and restarts safely
