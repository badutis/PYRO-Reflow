#include "profile.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <string.h>
#include <math.h>

static const char *TAG = "PROFILE";

// ============================================================================
// PREDEFINED PROFILES (from original Arduino code)
// ============================================================================

static const reflow_profile_t BUILTIN_PROFILES[] = {
    {
        .name = "Chipquik 165 T5",
        .slot_count = 8,
        .cooling_slot = 7,
        .min_temp_display = 25.0f,
        .max_temp_display = 170.0f,
        .done_temp = 30.0f,
        .pid_params = {.kp = 24.0f, .ki = 0.0f, .kd = 0.0f, .max_integral = 20.0f, .max_output = 1500.0f},
        .slots = {
            {5, 45.0f},
            {40, 45.0f},
            {130, 90.0f},
            {220, 130.0f},
            {250, 138.0f},
            {280, 165.0f},
            {310, 138.0f},
            {580, 24.0f}
        }
    },
    {
        .name = "Loc MP218 Fast",
        .slot_count = 6,
        .cooling_slot = 5,
        .min_temp_display = 25.0f,
        .max_temp_display = 200.0f,
        .done_temp = 30.0f,
        .pid_params = {.kp = 24.0f, .ki = 0.0f, .kd = 0.0f, .max_integral = 20.0f, .max_output = 1500.0f},
        .slots = {
            {125, 110.0f},
            {190, 130.0f},
            {210, 138.0f},
            {240, 165.0f},
            {270, 138.0f},
            {360, 24.0f}
        }
    },
    {
        .name = "High Temp T3",
        .slot_count = 7,
        .cooling_slot = 7,
        .min_temp_display = 25.0f,
        .max_temp_display = 220.0f,
        .done_temp = 30.0f,
        .pid_params = {.kp = 24.0f, .ki = 0.0f, .kd = 0.0f, .max_integral = 20.0f, .max_output = 1500.0f},
        .slots = {
            {90, 90.0f},
            {180, 130.0f},
            {210, 165.0f},
            {240, 210.0f},
            {270, 170.0f},
            {300, 170.0f},
            {360, 24.0f}
        }
    },
    {
        .name = "Demo Quick",
        .slot_count = 6,
        .cooling_slot = 5,
        .min_temp_display = 25.0f,
        .max_temp_display = 200.0f,
        .done_temp = 30.0f,
        .pid_params = {.kp = 24.0f, .ki = 0.0f, .kd = 0.0f, .max_integral = 20.0f, .max_output = 1500.0f},
        .slots = {
            {30, 110.0f},
            {45, 130.0f},
            {60, 138.0f},
            {70, 165.0f},
            {80, 138.0f},
            {128, 24.0f}
        }
    },
    {
        .name = "Low Temp Test",
        .slot_count = 3,
        .cooling_slot = 3,
        .min_temp_display = 25.0f,
        .max_temp_display = 100.0f,
        .done_temp = 30.0f,
        .pid_params = {.kp = 24.0f, .ki = 0.0f, .kd = 0.0f, .max_integral = 20.0f, .max_output = 1500.0f},
        .slots = {
            {60, 40.0f},
            {120, 50.0f},
            {180, 25.0f}
        }
    },
    {
        .name = "SAC305 Standard",
        .slot_count = 7,
        .cooling_slot = 6,
        .min_temp_display = 25.0f,
        .max_temp_display = 250.0f,
        .done_temp = 30.0f,
        .pid_params = {.kp = 24.0f, .ki = 0.0f, .kd = 0.0f, .max_integral = 20.0f, .max_output = 1500.0f},
        .slots = {
            {90, 150.0f},    // Preheat to 150C (90s)
            {180, 180.0f},   // Soak start at 180C (180s total)
            {210, 200.0f},   // Soak end at 200C (210s)
            {240, 245.0f},   // Reflow peak 245C (240s)
            {270, 200.0f},   // Cooling start (270s)
            {300, 150.0f},   // Cool down (300s)
            {450, 40.0f}     // Safe temperature (450s)
        }
    },
    {
        .name = "Leaded 63/37",
        .slot_count = 6,
        .cooling_slot = 5,
        .min_temp_display = 25.0f,
        .max_temp_display = 220.0f,
        .done_temp = 30.0f,
        .pid_params = {.kp = 24.0f, .ki = 0.0f, .kd = 0.0f, .max_integral = 20.0f, .max_output = 1500.0f},
        .slots = {
            {60, 100.0f},    // Preheat to 100C (60s)
            {120, 150.0f},   // Soak at 150C (120s)
            {150, 190.0f},   // Above melting point 183C (150s)
            {180, 190.0f},   // Hold at 190C (180s)
            {210, 150.0f},   // Cooling (210s)
            {300, 40.0f}     // Safe temperature (300s)
        }
    }
};

#define BUILTIN_PROFILE_COUNT (sizeof(BUILTIN_PROFILES) / sizeof(reflow_profile_t))

// ============================================================================
// INTERNAL STATE
// ============================================================================

static struct {
    // Initialization
    bool initialized;
    
    // Current execution
    bool active;
    bool complete;
    bool aborted;
    uint8_t current_profile_id;
    uint8_t plate_count;
    
    // State tracking
    profile_state_t state;
    uint32_t start_time_ms;
    uint32_t elapsed_seconds;
    uint8_t current_slot;
    float current_setpoint;
    bool cooling_active;
    
    // Active profile data (copy for constant mode)
    reflow_profile_t active_profile_data;
    bool is_constant_mode;
    
    // Pre-calculated setpoints
    float *setpoints_per_second;
    uint16_t setpoint_count;
    uint32_t total_duration;
    
    // Thread safety
    SemaphoreHandle_t mutex;
    
} profile_ctx = {0};

// Forward declarations
static float interpolate_setpoint(const reflow_profile_t *profile, uint32_t seconds);
static void free_setpoints(void);
static esp_err_t calculate_setpoints_internal(void);

// ============================================================================
// PUBLIC API IMPLEMENTATION
// ============================================================================

esp_err_t profile_init(void) {
    if (profile_ctx.initialized) {
        ESP_LOGW(TAG, "Already initialized");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "Initializing profile manager...");
    
    // Create mutex
    profile_ctx.mutex = xSemaphoreCreateMutex();
    if (profile_ctx.mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }
    
    // Initialize state
    profile_ctx.active = false;
    profile_ctx.complete = false;
    profile_ctx.aborted = false;
    profile_ctx.state = PROFILE_STATE_IDLE;
    profile_ctx.current_profile_id = 0;
    profile_ctx.plate_count = 1;
    
    profile_ctx.initialized = true;
    
    ESP_LOGI(TAG, "Profile manager initialized with %d profiles", BUILTIN_PROFILE_COUNT);
    
    // Log available profiles
    for (int i = 0; i < BUILTIN_PROFILE_COUNT; i++) {
        ESP_LOGI(TAG, "  [%d] %s (%d slots, %ds)",
                 i,
                 BUILTIN_PROFILES[i].name,
                 BUILTIN_PROFILES[i].slot_count,
                 BUILTIN_PROFILES[i].slots[BUILTIN_PROFILES[i].slot_count - 1].time_seconds);
    }
    
    return ESP_OK;
}

uint8_t profile_get_count(void) {
    return BUILTIN_PROFILE_COUNT;
}

const char* profile_get_name(uint8_t profile_id) {
    if (profile_id >= BUILTIN_PROFILE_COUNT) {
        return NULL;
    }
    
    return BUILTIN_PROFILES[profile_id].name;
}

esp_err_t profile_get_info(uint8_t profile_id, reflow_profile_t *profile) {
    if (!profile_ctx.initialized || profile == NULL || profile_id >= BUILTIN_PROFILE_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    
    memcpy(profile, &BUILTIN_PROFILES[profile_id], sizeof(reflow_profile_t));
    
    return ESP_OK;
}

esp_err_t profile_start(uint8_t profile_id, uint8_t plate_count) {
    if (!profile_ctx.initialized) {
        ESP_LOGE(TAG, "Profile system not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (profile_id >= PROFILE_COUNT) {
        ESP_LOGE(TAG, "Invalid profile ID: %d", profile_id);
        return ESP_ERR_INVALID_ARG;
    }
    
    if (plate_count == 0 || plate_count > REFLOW_MAX_PLATES) {
        ESP_LOGE(TAG, "Invalid plate count: %d", plate_count);
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    
    if (profile_ctx.active) {
        ESP_LOGW(TAG, "Profile already active");
        xSemaphoreGive(profile_ctx.mutex);
        return ESP_ERR_INVALID_STATE;
    }
    
    // CRITICAL: Free any existing setpoints before starting new profile
    free_setpoints();
    
    // Copy profile to working memory
    memcpy(&profile_ctx.active_profile_data,
           &BUILTIN_PROFILES[profile_id],
           sizeof(reflow_profile_t));
    
    profile_ctx.is_constant_mode = false;
    profile_ctx.current_profile_id = profile_id;  // Store profile ID
    
    // Calculate setpoints
    esp_err_t ret = calculate_setpoints_internal();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to calculate setpoints: %s", esp_err_to_name(ret));
        xSemaphoreGive(profile_ctx.mutex);
        return ret;
    }
    
    // Initialize profile state
    profile_ctx.active = true;
    profile_ctx.plate_count = plate_count;
    profile_ctx.state = PROFILE_STATE_RUNNING;
    profile_ctx.start_time_ms = esp_timer_get_time() / 1000;
    profile_ctx.elapsed_seconds = 0;
    profile_ctx.current_slot = 0;
    profile_ctx.current_setpoint = profile_ctx.setpoints_per_second[0];
    
    xSemaphoreGive(profile_ctx.mutex);
    
    ESP_LOGI(TAG, "Profile started: %s (%d plates)",
             profile_ctx.active_profile_data.name, plate_count);
    ESP_LOGI(TAG, "Free heap: %lu bytes", esp_get_free_heap_size());
    
    return ESP_OK;
}


esp_err_t profile_start_constant(float target_temp, uint32_t duration_sec, uint8_t plate_count) {
    if (!profile_ctx.initialized) {
        ESP_LOGE(TAG, "Profile system not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Validate parameters
    if (target_temp < REFLOW_CONSTANT_TEMP_MIN || target_temp > REFLOW_CONSTANT_TEMP_MAX) {
        ESP_LOGE(TAG, "Invalid temperature: %.1f (must be %.0f-%.0fÂ°C)",
                 target_temp, REFLOW_CONSTANT_TEMP_MIN, REFLOW_CONSTANT_TEMP_MAX);
        return ESP_ERR_INVALID_ARG;
    }
    
    if (duration_sec < REFLOW_CONSTANT_DURATION_MIN || duration_sec > REFLOW_CONSTANT_DURATION_MAX) {
        ESP_LOGE(TAG, "Invalid duration: %lu (must be %d-%d seconds)",
                 duration_sec, REFLOW_CONSTANT_DURATION_MIN, REFLOW_CONSTANT_DURATION_MAX);
        return ESP_ERR_INVALID_ARG;
    }
    
    if (plate_count == 0 || plate_count > REFLOW_MAX_PLATES) {
        ESP_LOGE(TAG, "Invalid plate count: %d", plate_count);
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    
    if (profile_ctx.active) {
        ESP_LOGW(TAG, "Profile already active");
        xSemaphoreGive(profile_ctx.mutex);
        return ESP_ERR_INVALID_STATE;
    }
    
    // CRITICAL: Free any existing setpoints before starting new profile
    free_setpoints();
    
    // Build dynamic profile in active_profile_data
    reflow_profile_t *prof = &profile_ctx.active_profile_data;
    memset(prof, 0, sizeof(reflow_profile_t));
    
    // Profile name
    snprintf(prof->name, sizeof(prof->name), "Constant %.0fÂ°C", target_temp);
    
    // Display limits
    prof->min_temp_display = 20.0f;
    prof->max_temp_display = target_temp + 30.0f;
    prof->done_temp = REFLOW_CONSTANT_DONE_TEMP;
    
    // PID parameters from config
    prof->pid_params.kp = REFLOW_PID_DEFAULT_KP;
    prof->pid_params.ki = REFLOW_PID_DEFAULT_KI;
    prof->pid_params.kd = REFLOW_PID_DEFAULT_KD;
    prof->pid_params.max_integral = REFLOW_PID_DEFAULT_MAX_INTEGRAL;
    prof->pid_params.max_output = REFLOW_PID_DEFAULT_MAX_OUTPUT;
    
    // Calculate ramp time based on target temperature
    float ramp_rate;
    if (target_temp <= 150.0f) {
        ramp_rate = REFLOW_CONSTANT_RAMP_RATE_LOW;
    } else if (target_temp <= 250.0f) {
        ramp_rate = REFLOW_CONSTANT_RAMP_RATE_MEDIUM;
    } else {
        ramp_rate = REFLOW_CONSTANT_RAMP_RATE_HIGH;
    }
    
    float temp_delta = target_temp - 25.0f;
    uint16_t ramp_time = (uint16_t)(temp_delta / ramp_rate);
    if (ramp_time < 10) ramp_time = 10;
    
    // Build slots: Start â†’ Ramp â†’ Hold â†’ Cooldown
    prof->slots[0].time_seconds = 0;
    prof->slots[0].target_temp = 25.0f;
    
    prof->slots[1].time_seconds = ramp_time;
    prof->slots[1].target_temp = target_temp;
    
    prof->slots[2].time_seconds = ramp_time + duration_sec;
    prof->slots[2].target_temp = target_temp;
    
    prof->slots[3].time_seconds = ramp_time + duration_sec + REFLOW_CONSTANT_COOLDOWN_TIME;
    prof->slots[3].target_temp = REFLOW_CONSTANT_DONE_TEMP;
    
    prof->slot_count = 4;
    prof->cooling_slot = 3;
    
    profile_ctx.is_constant_mode = true;
    profile_ctx.current_profile_id = 0xFF;  // Invalid ID for constant mode
    
    // Calculate setpoints
    esp_err_t ret = calculate_setpoints_internal();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to calculate setpoints: %s", esp_err_to_name(ret));
        xSemaphoreGive(profile_ctx.mutex);
        return ret;
    }
    
    // Initialize profile state
    profile_ctx.active = true;
    profile_ctx.plate_count = plate_count;
    profile_ctx.state = PROFILE_STATE_RUNNING;
    profile_ctx.start_time_ms = esp_timer_get_time() / 1000;
    profile_ctx.elapsed_seconds = 0;
    profile_ctx.current_slot = 0;
    profile_ctx.current_setpoint = profile_ctx.setpoints_per_second[0];
    
    xSemaphoreGive(profile_ctx.mutex);
    
    ESP_LOGI(TAG, "Constant mode started: %.1fÂ°C for %lus (%d plates)",
             target_temp, duration_sec, plate_count);
    ESP_LOGI(TAG, "Profile: Ramp(%ds) â†’ Hold(%lus) â†’ Cool(%ds)",
             ramp_time, duration_sec, REFLOW_CONSTANT_COOLDOWN_TIME);
    ESP_LOGI(TAG, "Free heap: %lu bytes", esp_get_free_heap_size());
    
    return ESP_OK;
}

void profile_stop(void) {
    if (!profile_ctx.initialized) {
        return;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    
    if (!profile_ctx.active) {
        xSemaphoreGive(profile_ctx.mutex);
        return;
    }
    
    ESP_LOGI(TAG, "Stopping profile: %s", profile_ctx.active_profile_data.name);
    
    profile_ctx.active = false;
    profile_ctx.state = PROFILE_STATE_IDLE;
    
    // CRITICAL: Free setpoints memory
    free_setpoints();
    
    xSemaphoreGive(profile_ctx.mutex);
    
    ESP_LOGI(TAG, "Profile stopped");
    ESP_LOGI(TAG, "Free heap: %lu bytes", esp_get_free_heap_size());
}

void profile_emergency_stop(void) {
    // Emergency - no mutex wait, direct write
    ESP_LOGE(TAG, "EMERGENCY STOP");
    
    profile_ctx.active = false;
    profile_ctx.aborted = true;
    profile_ctx.state = PROFILE_STATE_ABORTED;
}

void profile_update(void) {
    if (!profile_ctx.initialized || !profile_ctx.active) {
        return;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    
    // Calculate elapsed time
    uint32_t now_ms = esp_timer_get_time() / 1000;
    profile_ctx.elapsed_seconds = (now_ms - profile_ctx.start_time_ms) / 1000;
    
    const reflow_profile_t *profile = &BUILTIN_PROFILES[profile_ctx.current_profile_id];
    
    // Check if completed
    if (profile_ctx.elapsed_seconds >= profile_ctx.total_duration) {
        // Check if we're in cooling phase and temp is low enough
        if (profile_ctx.current_slot >= (profile->slot_count - 1)) {
            // We're in last slot (cooling), check if done
            // This would need actual temperature feedback
            profile_ctx.complete = true;
            profile_ctx.state = PROFILE_STATE_COMPLETE;
            profile_ctx.active = false;
            
            ESP_LOGI(TAG, "Profile completed!");
            xSemaphoreGive(profile_ctx.mutex);
            return;
        }
    }
    
    // Update current setpoint from pre-calculated array
    if (profile_ctx.elapsed_seconds < profile_ctx.total_duration) {
        profile_ctx.current_setpoint =
            profile_ctx.setpoints_per_second[profile_ctx.elapsed_seconds];
    }
    
    // Update current slot
    for (int i = 0; i < profile->slot_count; i++) {
        if (profile_ctx.elapsed_seconds <= profile->slots[i].time_seconds) {
            profile_ctx.current_slot = i;
            break;
        }
    }
    
    // Check if should start cooling
    if (!profile_ctx.cooling_active &&
        profile_ctx.current_slot >= profile->cooling_slot) {
        profile_ctx.cooling_active = true;
        profile_ctx.state = PROFILE_STATE_COOLING;
        ESP_LOGI(TAG, "Starting cooling phase");
    }
    
    xSemaphoreGive(profile_ctx.mutex);
}

bool profile_is_active(void) {
    if (!profile_ctx.initialized) {
        return false;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    bool active = profile_ctx.active;
    xSemaphoreGive(profile_ctx.mutex);
    
    return active;
}

bool profile_is_complete(void) {
    if (!profile_ctx.initialized) {
        return false;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    bool complete = profile_ctx.complete;
    xSemaphoreGive(profile_ctx.mutex);
    
    return complete;
}

float profile_get_current_setpoint(void) {
    if (!profile_ctx.initialized) {
        return 0.0f;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    float setpoint = profile_ctx.current_setpoint;
    xSemaphoreGive(profile_ctx.mutex);
    
    return setpoint;
}

pid_params_t profile_get_pid_params(void) {
    pid_params_t params = {
        .kp = REFLOW_PID_DEFAULT_KP,
        .ki = REFLOW_PID_DEFAULT_KI,
        .kd = REFLOW_PID_DEFAULT_KD,
        .max_integral = REFLOW_PID_DEFAULT_MAX_INTEGRAL,
        .max_output = REFLOW_PID_DEFAULT_MAX_OUTPUT
    };
    
    if (!profile_ctx.initialized) {
        return params;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    
    if (profile_ctx.active) {
        // PATAISYTA: Always use active_profile_data
        // Works for both built-in and constant mode
        params = profile_ctx.active_profile_data.pid_params;
        
        ESP_LOGD(TAG, "PID params: Kp=%.2f Ki=%.2f Kd=%.2f (mode: %s)",
                 params.kp, params.ki, params.kd,
                 profile_ctx.is_constant_mode ? "Constant" : "Built-in");
    }
    
    xSemaphoreGive(profile_ctx.mutex);
    
    return params;
}

uint8_t profile_get_plate_count(void) {
    if (!profile_ctx.initialized) {
        return 0;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    
    uint8_t count = 0;
    if (profile_ctx.active) {
        count = profile_ctx.plate_count;
    }
    
    xSemaphoreGive(profile_ctx.mutex);
    
    return count;
}

uint8_t profile_get_current_profile_id(void) {
    if (!profile_ctx.initialized || !profile_ctx.active) {
        return PROFILE_ID_NONE;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    uint8_t id = profile_ctx.current_profile_id;
    xSemaphoreGive(profile_ctx.mutex);
    
    return id;
}

esp_err_t profile_get_status(profile_status_t *status) {
    if (!profile_ctx.initialized || status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    
    status->profile_id = profile_ctx.current_profile_id;
    status->state = profile_ctx.state;
    status->start_time_ms = profile_ctx.start_time_ms;
    status->elapsed_seconds = profile_ctx.elapsed_seconds;
    status->total_duration = profile_ctx.total_duration;
    status->current_slot = profile_ctx.current_slot;
    status->current_setpoint = profile_ctx.current_setpoint;
    status->cooling_active = profile_ctx.cooling_active;
    
    xSemaphoreGive(profile_ctx.mutex);
    
    return ESP_OK;
}

bool profile_should_cool(void) {
    if (!profile_ctx.initialized) {
        return false;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    bool should_cool = profile_ctx.cooling_active;
    xSemaphoreGive(profile_ctx.mutex);
    
    return should_cool;
}

float profile_calculate_setpoint_at(uint8_t profile_id, uint32_t seconds) {
    if (profile_id >= BUILTIN_PROFILE_COUNT) {
        return 0.0f;
    }
    
    return interpolate_setpoint(&BUILTIN_PROFILES[profile_id], seconds);
}

bool profile_validate(uint8_t profile_id) {
    if (profile_id >= BUILTIN_PROFILE_COUNT) {
        return false;
    }
    
    const reflow_profile_t *profile = &BUILTIN_PROFILES[profile_id];
    
    // Check slot count
    if (profile->slot_count == 0 || profile->slot_count > PROFILE_MAX_SLOTS) {
        ESP_LOGE(TAG, "Invalid slot count: %d", profile->slot_count);
        return false;
    }
    
    // Check time sequence (must be increasing)
    for (int i = 1; i < profile->slot_count; i++) {
        if (profile->slots[i].time_seconds <= profile->slots[i-1].time_seconds) {
            ESP_LOGE(TAG, "Invalid time sequence at slot %d", i);
            return false;
        }
    }
    
    // Check temperature limits
    for (int i = 0; i < profile->slot_count; i++) {
        if (profile->slots[i].target_temp < 0.0f ||
            profile->slots[i].target_temp > 250.0f) {
            ESP_LOGE(TAG, "Invalid temperature at slot %d: %.1f",
                     i, profile->slots[i].target_temp);
            return false;
        }
    }
    
    return true;
}

void profile_deinit(void) {
    if (!profile_ctx.initialized) {
        return;
    }
    
    ESP_LOGI(TAG, "Deinitializing profile system");
    
    // Stop any active profile
    if (profile_ctx.active) {
        profile_stop();
    }
    
    // Free setpoints memory if still allocated
    free_setpoints();
    
    // Delete mutex
    if (profile_ctx.mutex) {
        vSemaphoreDelete(profile_ctx.mutex);
        profile_ctx.mutex = NULL;
    }
    
    profile_ctx.initialized = false;
    
    ESP_LOGI(TAG, "Profile system deinitialized");
    ESP_LOGI(TAG, "Free heap: %lu bytes", esp_get_free_heap_size());
}

esp_err_t profile_get_memory_stats(uint32_t *allocated, char *profile_name) {
    if (!profile_ctx.initialized || allocated == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    xSemaphoreTake(profile_ctx.mutex, portMAX_DELAY);
    
    if (!profile_ctx.active) {
        *allocated = 0;
        if (profile_name) {
            strncpy(profile_name, "None", 32);
        }
        xSemaphoreGive(profile_ctx.mutex);
        return ESP_ERR_INVALID_STATE;
    }
    
    *allocated = profile_ctx.setpoint_count * sizeof(float);
    
    if (profile_name) {
        strncpy(profile_name, profile_ctx.active_profile_data.name, 32);
        profile_name[31] = '\0';
    }
    
    xSemaphoreGive(profile_ctx.mutex);
    
    return ESP_OK;
}

// ============================================================================
// INTERNAL HELPER FUNCTIONS
// ============================================================================

static float interpolate_setpoint(const reflow_profile_t *profile, uint32_t seconds) {
    // Find which slot we're in
    uint8_t slot = 0;
    for (int i = 0; i < profile->slot_count; i++) {
        if (seconds <= profile->slots[i].time_seconds) {
            slot = i;
            break;
        }
    }
    
    // If before first slot, use first slot temp
    if (slot == 0 && seconds < profile->slots[0].time_seconds) {
        float start_temp = 25.0f;  // Assume room temperature start
        float end_temp = profile->slots[0].target_temp;
        float duration = profile->slots[0].time_seconds;
        
        return start_temp + (end_temp - start_temp) * ((float)seconds / duration);
    }
    
    // Get start and end points for interpolation
    uint16_t start_time = (slot > 0) ? profile->slots[slot - 1].time_seconds : 0;
    uint16_t end_time = profile->slots[slot].time_seconds;
    float start_temp = (slot > 0) ? profile->slots[slot - 1].target_temp : 25.0f;
    float end_temp = profile->slots[slot].target_temp;
    
    // Linear interpolation
    uint16_t slot_duration = end_time - start_time;
    if (slot_duration == 0) {
        return end_temp;
    }
    
    uint32_t time_in_slot = seconds - start_time;
    float ratio = (float)time_in_slot / (float)slot_duration;
    
    return start_temp + (end_temp - start_temp) * ratio;
}

// Helper function to safely free setpoints memory
static void free_setpoints(void) {
    if (profile_ctx.setpoints_per_second != NULL) {
        free(profile_ctx.setpoints_per_second);
        profile_ctx.setpoints_per_second = NULL;
        profile_ctx.setpoint_count = 0;
        ESP_LOGD(TAG, "Setpoints memory freed");
    }
}

// Internal helper to calculate setpoints from active_profile_data
static esp_err_t calculate_setpoints_internal(void) {
    reflow_profile_t *prof = &profile_ctx.active_profile_data;
    
    if (prof->slot_count == 0) {
        ESP_LOGE(TAG, "Cannot calculate setpoints: no slots");
        return ESP_ERR_INVALID_ARG;
    }
    
    // âœ… CRITICAL: Free old setpoints before allocating new ones
    free_setpoints();
    
    // Get total profile time
    uint16_t total_time = prof->slots[prof->slot_count - 1].time_seconds;
    
    if (total_time == 0) {
        ESP_LOGE(TAG, "Cannot calculate setpoints: zero duration");
        return ESP_ERR_INVALID_ARG;
    }
    
    // Allocate setpoint array
    profile_ctx.setpoint_count = total_time;
    profile_ctx.setpoints_per_second = malloc(total_time * sizeof(float));
    
    if (profile_ctx.setpoints_per_second == NULL) {
        ESP_LOGE(TAG, "Failed to allocate setpoint array (%d bytes)",
                 total_time * sizeof(float));
        return ESP_ERR_NO_MEM;
    }
    
    ESP_LOGI(TAG, "Allocated %d bytes for %d setpoints",
             total_time * sizeof(float), total_time);
    
    // Calculate linear interpolation between slots
    for (uint16_t sec = 0; sec < total_time; sec++) {
        // Find which slot this second belongs to
        uint8_t slot_idx = 0;
        for (uint8_t i = 0; i < prof->slot_count - 1; i++) {
            if (sec >= prof->slots[i].time_seconds &&
                sec < prof->slots[i + 1].time_seconds) {
                slot_idx = i;
                break;
            }
        }
        
        // Linear interpolation between slots
        uint16_t slot_start_time = prof->slots[slot_idx].time_seconds;
        uint16_t slot_end_time = prof->slots[slot_idx + 1].time_seconds;
        float slot_start_temp = prof->slots[slot_idx].target_temp;
        float slot_end_temp = prof->slots[slot_idx + 1].target_temp;
        
        uint16_t slot_duration = slot_end_time - slot_start_time;
        uint16_t time_in_slot = sec - slot_start_time;
        
        if (slot_duration > 0) {
            float progress = (float)time_in_slot / (float)slot_duration;
            profile_ctx.setpoints_per_second[sec] =
                slot_start_temp + (slot_end_temp - slot_start_temp) * progress;
        } else {
            profile_ctx.setpoints_per_second[sec] = slot_start_temp;
        }
    }
    
    ESP_LOGI(TAG, "Calculated %d setpoints successfully", profile_ctx.setpoint_count);
    
    return ESP_OK;
}
