#include "reflow_config.h"
#include "temp_history.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <string.h>

static const char *TAG = "TEMP_HIST";

esp_err_t temp_history_init(temp_history_t *history) {
    if (history == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    memset(history, 0, sizeof(temp_history_t));
    history->start_time_ms = esp_timer_get_time() / 1000;
    history->last_update_ms = history->start_time_ms;
    
    ESP_LOGI(TAG, "Temperature history initialized");
    
    return ESP_OK;
}

void temp_history_clear(temp_history_t *history) {
    if (history == NULL) return;
    
    memset(history->temps, 0, sizeof(history->temps));
    memset(history->setpoints, 0, sizeof(history->setpoints));
    history->current_index = 0;
    history->point_count = 0;
    history->buffer_full = false;
    history->start_time_ms = esp_timer_get_time() / 1000;
    history->last_update_ms = history->start_time_ms;
    
    ESP_LOGD(TAG, "Temperature history cleared");
}

void temp_history_add(temp_history_t *history, const float *temps, float setpoint) {
    if (history == NULL || temps == NULL) return;
    
    uint32_t now_ms = esp_timer_get_time() / 1000;
    history->last_update_ms = now_ms;
    
    // Store temperatures for all sensors
    for (int i = 0; i < TEMP_HISTORY_SENSORS; i++) {
        history->temps[i][history->current_index] = temps[i];
    }
    
    // Store setpoint
    history->setpoints[history->current_index] = setpoint;
    
    // Increment index
    history->current_index++;
    
    if (history->current_index >= TEMP_HISTORY_MAX_POINTS) {
        history->current_index = 0;
        history->buffer_full = true;
    }
    
    // Update point count
    if (!history->buffer_full) {
        history->point_count = history->current_index;
    } else {
        history->point_count = TEMP_HISTORY_MAX_POINTS;
    }
}

float temp_history_get_temp(const temp_history_t *history, uint8_t sensor_id, uint16_t index) {
    if (history == NULL || sensor_id >= TEMP_HISTORY_SENSORS || index >= history->point_count) {
        return 0.0f;
    }
    
    // Calculate actual index in circular buffer
    uint16_t actual_index;
    if (history->buffer_full) {
        actual_index = (history->current_index + index) % TEMP_HISTORY_MAX_POINTS;
    } else {
        actual_index = index;
    }
    
    return history->temps[sensor_id][actual_index];
}

float temp_history_get_setpoint(const temp_history_t *history, uint16_t index) {
    if (history == NULL || index >= history->point_count) {
        return 0.0f;
    }
    
    // Calculate actual index in circular buffer
    uint16_t actual_index;
    if (history->buffer_full) {
        actual_index = (history->current_index + index) % TEMP_HISTORY_MAX_POINTS;
    } else {
        actual_index = index;
    }
    
    return history->setpoints[actual_index];
}

uint16_t temp_history_get_count(const temp_history_t *history) {
    if (history == NULL) return 0;
    return history->point_count;
}

bool temp_history_is_full(const temp_history_t *history) {
    if (history == NULL) return false;
    return history->buffer_full;
}

uint32_t temp_history_get_elapsed_seconds(const temp_history_t *history) {
    if (history == NULL) return 0;
    uint32_t now_ms = esp_timer_get_time() / 1000;
    return (now_ms - history->start_time_ms) / 1000;
}
