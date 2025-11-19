#include "pid.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <math.h>
#include <string.h>

static const char *TAG = "PID";

// Default values
#define DEFAULT_MIN_OUTPUT 0.0f
#define DEFAULT_MAX_OUTPUT 4095.0f
#define DEFAULT_MAX_INTEGRAL 1000.0f
#define DEFAULT_DERIVATIVE_FILTER 0.0f

// ============================================================================
// PUBLIC API IMPLEMENTATION
// ============================================================================

void pid_init(pid_controller_t *pid, float kp, float ki, float kd) {
    if (pid == NULL) {
        ESP_LOGE(TAG, "PID pointer is NULL");
        return;
    }
    
    // Clear structure
    memset(pid, 0, sizeof(pid_controller_t));
    
    // Set gains
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    
    // Set default limits
    pid->max_integral = DEFAULT_MAX_INTEGRAL;
    pid->min_output = DEFAULT_MIN_OUTPUT;
    pid->max_output = DEFAULT_MAX_OUTPUT;
    
    // Initialize state
    pid->setpoint = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->last_time_ms = esp_timer_get_time() / 1000;
    pid->update_count = 0;
    pid->last_output = 0.0f;
    
    // Default configuration
    pid->derivative_on_measurement = false;
    pid->derivative_filter_coef = DEFAULT_DERIVATIVE_FILTER;
    pid->filtered_derivative = 0.0f;
    
    ESP_LOGD(TAG, "PID initialized: Kp=%.2f, Ki=%.2f, Kd=%.2f", kp, ki, kd);
}

void pid_set_limits(pid_controller_t *pid, float max_integral, float max_output) {
    if (pid == NULL) return;
    
    pid->max_integral = max_integral;
    pid->max_output = max_output;
    
    ESP_LOGD(TAG, "PID limits: integral=%.2f, output=%.2f",
             max_integral, max_output);
}

void pid_set_output_limits(pid_controller_t *pid, float min_output, float max_output) {
    if (pid == NULL) return;
    
    pid->min_output = min_output;
    pid->max_output = max_output;
}

void pid_set_setpoint(pid_controller_t *pid, float setpoint) {
    if (pid == NULL) return;
    
    pid->setpoint = setpoint;
}

float pid_compute(pid_controller_t *pid, float measured_value) {
    if (pid == NULL) {
        ESP_LOGE(TAG, "PID pointer is NULL");
        return 0.0f;
    }
    
    // Calculate time delta (dt)
    uint32_t current_time_ms = esp_timer_get_time() / 1000;
    uint32_t dt_ms = current_time_ms - pid->last_time_ms;
    
    // Sanity check - jei per ilgas arba per trumpas interval
    if (dt_ms == 0) {
        // Per greitas kvietimas, skip
        return pid->last_output;
    }
    if (dt_ms > 10000) {
        // Per ilgas timeout (>10s), reset timing
        ESP_LOGW(TAG, "Long dt detected: %lu ms, resetting", dt_ms);
        pid->last_time_ms = current_time_ms;
        return pid->last_output;
    }
    
    float dt_sec = (float)dt_ms / 1000.0f;
    pid->last_time_ms = current_time_ms;
    
    // Calculate error
    float error = pid->setpoint - measured_value;
    
    // ========================================
    // PROPORTIONAL TERM
    // ========================================
    float p_term = pid->kp * error;
    
    // ========================================
    // INTEGRAL TERM (with anti-windup)
    // ========================================
    pid->integral += error * dt_sec;
    
    // Anti-windup: Clamp integral
    if (pid->integral > pid->max_integral) {
        pid->integral = pid->max_integral;
    } else if (pid->integral < -pid->max_integral) {
        pid->integral = -pid->max_integral;
    }
    
    float i_term = pid->ki * pid->integral;
    
    // ========================================
    // DERIVATIVE TERM
    // ========================================
    float derivative;
    
    if (pid->derivative_on_measurement) {
        // Derivative on measurement (recommended for setpoint changes)
        // Avoids "derivative kick"
        static float last_measurement = 0.0f;
        derivative = -(measured_value - last_measurement) / dt_sec;
        last_measurement = measured_value;
    } else {
        // Derivative on error (traditional)
        derivative = (error - pid->last_error) / dt_sec;
    }
    
    // Optional: Low-pass filter on derivative
    if (pid->derivative_filter_coef > 0.0f) {
        pid->filtered_derivative = pid->filtered_derivative * pid->derivative_filter_coef +
                                   derivative * (1.0f - pid->derivative_filter_coef);
        derivative = pid->filtered_derivative;
    }
    
    float d_term = pid->kd * derivative;
    
    // ========================================
    // TOTAL OUTPUT
    // ========================================
    float output = p_term + i_term + d_term;
    
    // Clamp output to limits
    if (output > pid->max_output) {
        output = pid->max_output;
    } else if (output < pid->min_output) {
        output = pid->min_output;
    }
    
    // Check for NaN (safety)
    if (isnan(output) || isinf(output)) {
        ESP_LOGE(TAG, "PID output is NaN/Inf! Resetting...");
        pid_reset(pid);
        output = 0.0f;
    }
    
    // Update state
    pid->last_error = error;
    pid->last_output = output;
    pid->update_count++;
    
    // Debug logging (every 10th call)
    if (pid->update_count % 10 == 0) {
        ESP_LOGD(TAG, "PID: SP=%.1f PV=%.1f E=%.1f P=%.1f I=%.1f D=%.1f Out=%.1f",
                 pid->setpoint, measured_value, error,
                 p_term, i_term, d_term, output);
    }
    
    return output;
}

void pid_reset(pid_controller_t *pid) {
    if (pid == NULL) return;
    
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->filtered_derivative = 0.0f;
    pid->last_output = 0.0f;
    pid->update_count = 0;
    pid->last_time_ms = esp_timer_get_time() / 1000;
    
    ESP_LOGI(TAG, "PID reset");
}

float pid_get_last_output(pid_controller_t *pid) {
    return (pid != NULL) ? pid->last_output : 0.0f;
}

float pid_get_last_error(pid_controller_t *pid) {
    return (pid != NULL) ? pid->last_error : 0.0f;
}

float pid_get_integral(pid_controller_t *pid) {
    return (pid != NULL) ? pid->integral : 0.0f;
}

void pid_set_gains(pid_controller_t *pid, float kp, float ki, float kd) {
    if (pid == NULL) return;
    
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    
    ESP_LOGI(TAG, "PID gains updated: Kp=%.2f, Ki=%.2f, Kd=%.2f", kp, ki, kd);
}

void pid_set_derivative_on_measurement(pid_controller_t *pid, bool enable) {
    if (pid == NULL) return;
    
    pid->derivative_on_measurement = enable;
    
    ESP_LOGI(TAG, "Derivative on measurement: %s", enable ? "enabled" : "disabled");
}

void pid_set_derivative_filter(pid_controller_t *pid, float filter_coef) {
    if (pid == NULL) return;
    
    if (filter_coef < 0.0f) filter_coef = 0.0f;
    if (filter_coef > 1.0f) filter_coef = 1.0f;
    
    pid->derivative_filter_coef = filter_coef;
}

void pid_set_integral(pid_controller_t *pid, float integral) {
    if (pid == NULL) return;
    
    pid->integral = integral;
    
    // Enforce limits
    if (pid->integral > pid->max_integral) {
        pid->integral = pid->max_integral;
    } else if (pid->integral < -pid->max_integral) {
        pid->integral = -pid->max_integral;
    }
}
