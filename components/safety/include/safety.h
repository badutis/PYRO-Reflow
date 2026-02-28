#ifndef SAFETY_H
#define SAFETY_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "profile.h"
#include "cooling.h"

// ============================================================================
// SAFETY LIMITS & THRESHOLDS
// ============================================================================

// Temperatūros limitai
#define SAFETY_TEMP_MAX_CRITICAL    220.0f   // Absoliutus maksimumas (emergency shutdown)
#define SAFETY_TEMP_MAX_WARNING     200.0f   // Warning riba
#define SAFETY_TEMP_MAX_NORMAL      195.0f   // Normalus profilio maksimumas
#define SAFETY_TEMP_MIN_AMBIENT     15.0f    // Minimali aplinkos temperatūra
#define SAFETY_TEMP_MAX_AMBIENT     40.0f    // Maksimali aplinkos temperatūra

// Temperatūros kilimo greičio limitai
#define SAFETY_TEMP_RATE_MAX        5.0f     // °C/s maksimalus kilimas
#define SAFETY_TEMP_RATE_MIN        -2.0f    // °C/s maksimalus kritimas (normalus cooling)

// Sensoriaus klaidos tolerancija
#define SAFETY_SENSOR_DIFF_MAX      15.0f    // Maksimalus skirtumas tarp sensorių (°C)
#define SAFETY_SENSOR_TIMEOUT_MS    5000     // Max laikas be naujo skaitymo

// SSR safety
#define SAFETY_SSR_MAX_DUTY         95       // Maksimalus SSR duty cycle (%)
#define SAFETY_SSR_STUCK_TIME_MS    30000    // Laikas aptikti užstrigusį SSR

// Watchdog
#define SAFETY_WATCHDOG_TIMEOUT_MS  10000    // 10s watchdog timeout

// ============================================================================
// SAFETY STATES
// ============================================================================

typedef enum {
    SAFETY_STATE_UNINITIALIZED = 0,
    SAFETY_STATE_OK,                    // Viskas OK
    SAFETY_STATE_WARNING,               // Warning būsena (galima tęsti)
    SAFETY_STATE_ERROR,                 // Klaida (reikia sustoti)
    SAFETY_STATE_CRITICAL,              // Kritinė (emergency shutdown)
    SAFETY_STATE_EMERGENCY_STOP,        // Emergency stop aktyvuotas
    SAFETY_STATE_COOLING_DOWN,          // Aušinimas po stop
    SAFETY_STATE_SAFE                   // Saugiai atvėso
} safety_state_t;

typedef enum {
    SAFETY_ERROR_NONE = 0,
    SAFETY_ERROR_TEMP_OVERHEAT,         // Per aukšta temperatūra
    SAFETY_ERROR_TEMP_RATE_EXCEED,      // Per greitas kilimas
    SAFETY_ERROR_SENSOR_FAILURE,        // Sensoriaus gedimas
    SAFETY_ERROR_SENSOR_MISMATCH,       // Per didelis skirtumas tarp sensorių
    SAFETY_ERROR_SENSOR_TIMEOUT,        // Nėra naujų skaitymo
    SAFETY_ERROR_SSR_FAILURE,           // SSR gedimas
    SAFETY_ERROR_SSR_STUCK_ON,          // SSR užstrigęs ON
    SAFETY_ERROR_COOLING_FAN_FAILURE,   // Ventiliatoriaus gedimas
    SAFETY_ERROR_WATCHDOG_TIMEOUT,      // Watchdog timeout
    SAFETY_ERROR_PROFILE_INVALID,       // Neteisingas profilis
    SAFETY_ERROR_SYSTEM_FAULT,          // Bendrinė sistemos klaida
} safety_error_t;

// ============================================================================
// SAFETY CONFIGURATION
// ============================================================================

typedef struct {
    // Hardware pins
    gpio_num_t emergency_stop_pin;      // Hardware emergency stop button (active low)
    gpio_num_t buzzer_pin;              // Buzzer for alarms
    gpio_num_t status_led_pin;          // Status LED
    
    // Limits (galima override default'us)
    float temp_max_critical;
    float temp_max_warning;
    float temp_rate_max;
    float sensor_diff_max;
    
    // Behavior
    bool enable_watchdog;               // Ar naudoti watchdog
    bool enable_auto_recovery;          // Ar bandyti auto recovery po error
    bool sound_alarms;                  // Ar leisti garsinius signalus
    
    // Callbacks (optional)
    void (*on_warning)(safety_error_t error);
    void (*on_error)(safety_error_t error);
    void (*on_critical)(safety_error_t error);
    void (*on_recovery)(void);
} safety_config_t;

// Default konfigūracija
#define SAFETY_CONFIG_DEFAULT() { \
    .emergency_stop_pin = GPIO_NUM_NC, \
    .buzzer_pin = GPIO_NUM_23, \
    .status_led_pin = GPIO_NUM_NC, \
    .temp_max_critical = SAFETY_TEMP_MAX_CRITICAL, \
    .temp_max_warning = SAFETY_TEMP_MAX_WARNING, \
    .temp_rate_max = SAFETY_TEMP_RATE_MAX, \
    .sensor_diff_max = SAFETY_SENSOR_DIFF_MAX, \
    .enable_watchdog = true, \
    .enable_auto_recovery = false, \
    .sound_alarms = true, \
    .on_warning = NULL, \
    .on_error = NULL, \
    .on_critical = NULL, \
    .on_recovery = NULL \
}

// ============================================================================
// SAFETY STATISTICS
// ============================================================================

typedef struct {
    safety_state_t current_state;
    safety_error_t last_error;
    uint32_t warning_count;
    uint32_t error_count;
    uint32_t critical_count;
    uint32_t emergency_stops;
    uint32_t last_error_time_ms;
    uint32_t uptime_seconds;
    bool watchdog_triggered;
} safety_stats_t;

// ============================================================================
// PUBLIC API
// ============================================================================

/**
 * @brief Inicializuoti safety sistemą
 *
 * @param config Safety konfigūracija (NULL = default)
 * @return ESP_OK arba klaidos kodas
 */
esp_err_t safety_init(const safety_config_t *config);

/**
 * @brief Patikrinti temperatūras ir atnaujinti safety būseną
 *
 * Turi būti kviečiama reguliariai (pvz. kas 100ms iš safety task)
 *
 * @param temps Temperatūrų masyvas
 * @param count Temperatūrų skaičius
 * @param sensor_states Sensorių būsenų masyvas
 * @return Dabartinė safety būsena
 */
safety_state_t safety_check_temperatures(const float *temps, uint8_t count,
                                         const void *sensor_states);

/**
 * @brief Patikrinti SSR output ir aptikti gedimus
 *
 * @param ssr_outputs SSR output masyvas (0-4095)
 * @param count SSR skaičius
 * @param actual_temps Faktinės temperatūros
 * @return true jei OK, false jei problema
 */
bool safety_check_ssr_health(const uint16_t *ssr_outputs, uint8_t count,
                              const float *actual_temps);

/**
 * @brief Feed watchdog (reset timer)
 *
 * Turi būti kviečiama reguliariai iš critical tasks
 */
void safety_feed_watchdog(void);

/**
 * @brief EMERGENCY SHUTDOWN - išjungia viską
 *
 * Thread-safe, galima kviesti iš bet kurio konteksto
 * Išjungia SSR, sustabdo profilį, įjungia aušinimą
 */
void safety_emergency_shutdown(void);

/**
 * @brief Soft stop - sustabdo operaciją, bet neišjungia sistemos
 */
void safety_soft_stop(void);

/**
 * @brief Patikrinti ar sistema safe būsenoje
 *
 * @return true jei galima pradėti profile, false jei ne
 */
bool safety_is_safe_to_start(void);

/**
 * @brief Gauti dabartinę safety būseną
 */
safety_state_t safety_get_state(void);

/**
 * @brief Gauti paskutinę klaidą
 */
safety_error_t safety_get_last_error(void);

/**
 * @brief Gauti safety statistiką
 */
esp_err_t safety_get_stats(safety_stats_t *stats);

/**
 * @brief Reset error būseną (bandyti recovery)
 *
 * Galima tik jei sistema atvėso ir sąlygos safe
 */
esp_err_t safety_reset_error(void);

/**
 * @brief Gauti error aprašymą (human-readable)
 */
const char* safety_error_to_string(safety_error_t error);

/**
 * @brief Gauti state aprašymą
 */
const char* safety_state_to_string(safety_state_t state);

/**
 * @brief Užregistruoti SSR išvestį (logging/monitoring)
 */
void safety_register_ssr_output(uint8_t ssr_id, uint16_t output);

/**
 * @brief Test funkcija - simulate emergency
 */
void safety_test_emergency(void);

/**
 * @brief Deinitialize safety sistema
 */
void safety_deinit(void);

#endif // SAFETY_H
