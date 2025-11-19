#ifndef PID_H
#define PID_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

// ============================================================================
// PID CONTROLLER
// ============================================================================

/**
 * PID Controller struktūra
 *
 * Implementuoja klasikinį PID algoritmą:
 * output = Kp*e(t) + Ki*∫e(t)dt + Kd*de(t)/dt
 *
 * Su:
 * - Anti-windup (integral limiting)
 * - Output limiting
 * - Derivative filtering (optional)
 */
typedef struct {
    // PID gains
    float kp;                   // Proportional gain
    float ki;                   // Integral gain
    float kd;                   // Derivative gain
    
    // Limits
    float max_integral;         // Anti-windup limit
    float min_output;           // Minimum output
    float max_output;           // Maximum output
    
    // Setpoint
    float setpoint;
    
    // Internal state
    float last_error;           // Previous error (for derivative)
    float integral;             // Accumulated integral
    uint32_t last_time_ms;      // Last update time
    
    // Statistics
    uint32_t update_count;      // How many times computed
    float last_output;          // Last computed output
    
    // Configuration
    bool derivative_on_measurement; // true = derivative on PV, false = on error
    float derivative_filter_coef;   // Low-pass filter for derivative (0-1)
    float filtered_derivative;      // Filtered derivative value
    
} pid_controller_t;

/**
 * PID parametrai (naudojamas profile'iuose)
 */
typedef struct {
    float kp;
    float ki;
    float kd;
    float max_integral;
    float max_output;
} pid_params_t;

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Inicializuoti PID controller
 *
 * @param pid Pointer į PID struktūrą
 * @param kp Proportional gain
 * @param ki Integral gain
 * @param kd Derivative gain
 */
void pid_init(pid_controller_t *pid, float kp, float ki, float kd);

/**
 * @brief Nustatyti output ir integral limitus
 *
 * @param pid PID controller
 * @param max_integral Maximum integral value (anti-windup)
 * @param max_output Maximum output value
 */
void pid_set_limits(pid_controller_t *pid, float max_integral, float max_output);

/**
 * @brief Nustatyti output range (min ir max)
 *
 * @param pid PID controller
 * @param min_output Minimum output
 * @param max_output Maximum output
 */
void pid_set_output_limits(pid_controller_t *pid, float min_output, float max_output);

/**
 * @brief Nustatyti setpoint (tikslinę reikšmę)
 *
 * @param pid PID controller
 * @param setpoint Norima reikšmė
 */
void pid_set_setpoint(pid_controller_t *pid, float setpoint);

/**
 * @brief Apskaičiuoti PID output
 *
 * Tai pagrindinė funkcija - kviečiama reguliariai su nauja measured_value
 *
 * @param pid PID controller
 * @param measured_value Išmatuota reikšmė (process variable)
 * @return float PID output (limitd by min/max_output)
 */
float pid_compute(pid_controller_t *pid, float measured_value);

/**
 * @brief Reset PID state (integral, derivative, errors)
 *
 * Naudojama pradedant naują kontrolės ciklą
 *
 * @param pid PID controller
 */
void pid_reset(pid_controller_t *pid);

/**
 * @brief Gauti paskutinį output
 */
float pid_get_last_output(pid_controller_t *pid);

/**
 * @brief Gauti paskutinę error reikšmę
 */
float pid_get_last_error(pid_controller_t *pid);

/**
 * @brief Gauti integral reikšmę
 */
float pid_get_integral(pid_controller_t *pid);

/**
 * @brief Nustatyti gains runtime
 */
void pid_set_gains(pid_controller_t *pid, float kp, float ki, float kd);

/**
 * @brief Enable derivative on measurement (vietoj error)
 *
 * Derivative-on-measurement sumažina "derivative kick" kai keičiasi setpoint
 */
void pid_set_derivative_on_measurement(pid_controller_t *pid, bool enable);

/**
 * @brief Nustatyti derivative filtering
 *
 * @param pid PID controller
 * @param filter_coef Filter koeficientas (0.0 = no filter, 1.0 = max filter)
 */
void pid_set_derivative_filter(pid_controller_t *pid, float filter_coef);

/**
 * @brief Manually set integral value (advanced use)
 */
void pid_set_integral(pid_controller_t *pid, float integral);

#endif // PID_H
