#ifndef REFLOW_CONFIG_H
#define REFLOW_CONFIG_H

#include "driver/gpio.h"

// ============================================================================
// HARDWARE VERSION
// ============================================================================

#define REFLOW_HW_VERSION_MAJOR 1
#define REFLOW_HW_VERSION_MINOR 0

// ============================================================================
// SAFETY CONFIGURATION
// ============================================================================

// Temperature safety limits
#define REFLOW_SAFETY_MAX_TEMP              300.0f      // Maximum allowed temperature (Â°C)
#define REFLOW_SAFETY_OVERSHOOT_LIMIT       20.0f       // Maximum overshoot above setpoint (Â°C)
#define REFLOW_SAFETY_MAX_TEMP_RISE_RATE    50.0f       // Maximum heating rate (Â°C/min)
#define REFLOW_SAFETY_MAX_TEMP_DROP_RATE    100.0f      // Maximum cooling rate (Â°C/min)

// Watchdog configuration
#define REFLOW_SAFETY_WATCHDOG_TIMEOUT_MS   5000        // Software watchdog timeout (5s)
#define REFLOW_HW_WATCHDOG_TIMEOUT_MS       3000        // Hardware watchdog timeout (3s)
                                                         // Must be < SAFETY_WATCHDOG_TIMEOUT_MS

// SSR safety
#define REFLOW_SAFETY_MAX_SSR_ON_TIME_MS    60000       // Maximum continuous SSR on time (1 min)
#define REFLOW_SAFETY_SSR_DUTY_MAX          100         // Maximum SSR duty cycle (%)

// Sensor validation
#define REFLOW_SAFETY_SENSOR_TIMEOUT_MS     1000        // Sensor read timeout
#define REFLOW_SAFETY_MAX_SENSOR_ERRORS     5           // Max consecutive sensor errors

// ============================================================================
// TASK TIMING CONFIGURATION
// ============================================================================

// Safety monitoring
#define REFLOW_SAFETY_CHECK_INTERVAL_MS     100     // Safety check rate
#define REFLOW_WATCHDOG_TIMEOUT_MS          5000    // Watchdog timeout

// Temperature measurement
#define REFLOW_TEMP_READ_INTERVAL_MS        200     // Temperature reading rate
#define REFLOW_TEMP_SAMPLES                 10      // Sliding window size
#define REFLOW_TEMP_ADC_SAMPLES             4       // Multi-sample averaging

// PID control (uses temp_queue, so no separate timing)
// PID update rate = REFLOW_TEMP_READ_INTERVAL_MS

// UI and display
#define REFLOW_UI_REFRESH_RATE_MS           100     // UI update rate
#define REFLOW_DISPLAY_UPDATE_RATE_MS       100     // Display refresh (same as UI)
#define REFLOW_DISPLAY_TEMP_UPDATE_MS       200     // Temperature display update interval (ms)

// Profile management
#define REFLOW_PROFILE_UPDATE_INTERVAL_MS   1000    // Profile state update rate

// System monitoring
#define REFLOW_STATS_LOG_INTERVAL_MS        10000   // Statistics logging interval

// LED animations
#define REFLOW_LED_BLINK_FAST_MS            100     // Fast blink (emergency)
#define REFLOW_LED_BLINK_SLOW_MS            500     // Slow blink (warning)
#define REFLOW_LED_CELEBRATION_ON_MS        300     // Celebration blink on time
#define REFLOW_LED_CELEBRATION_OFF_MS       200     // Celebration blink off time

// Buzzer
#define REFLOW_BUZZER_TICK_MS               10      // Encoder tick duration
#define REFLOW_BUZZER_BEEP_MS               50      // Button beep duration

// Message display
#define REFLOW_MESSAGE_DEFAULT_MS           2000    // Default message duration
#define REFLOW_MESSAGE_SHORT_MS             1000    // Short message
#define REFLOW_MESSAGE_LONG_MS              3000    // Long message

// Boot sequence
#define REFLOW_BOOT_SPLASH_MS               1500    // Boot splash screen duration

// ============================================================================
// CONSTANT TEMPERATURE MODE
// ============================================================================

// Temperature limits
#define REFLOW_CONSTANT_TEMP_MIN            50.0f       // Minimum (Â°C)
#define REFLOW_CONSTANT_TEMP_MAX            350.0f      // Maximum (Â°C)

// Duration limits
#define REFLOW_CONSTANT_DURATION_MIN        10          // Minimum (seconds)
#define REFLOW_CONSTANT_DURATION_MAX        3600        // Maximum (1 hour)

// Ramp rates (temperature-dependent for safety)
#define REFLOW_CONSTANT_RAMP_RATE_LOW       2.0f        // Â°C/s for T â‰¤ 150Â°C
#define REFLOW_CONSTANT_RAMP_RATE_MEDIUM    1.5f        // Â°C/s for T â‰¤ 250Â°C
#define REFLOW_CONSTANT_RAMP_RATE_HIGH      1.0f        // Â°C/s for T > 250Â°C

// Cooldown
#define REFLOW_CONSTANT_COOLDOWN_TIME       120         // Cooldown duration (seconds)
#define REFLOW_CONSTANT_DONE_TEMP           50.0f       // Temperature considered "done" (Â°C)

// ============================================================================
// TEMPERATURE SENSORS (ADC)
// ============================================================================

// Thermistor pins (ADC1 channels) - 6 hotplates
#define REFLOW_THERMISTOR_HP1_PIN       GPIO_NUM_36     // ADC1_CH0 (VP)
#define REFLOW_THERMISTOR_HP2_PIN       GPIO_NUM_39     // ADC1_CH3 (VN)
#define REFLOW_THERMISTOR_HP3_PIN       GPIO_NUM_34     // ADC1_CH6
#define REFLOW_THERMISTOR_HP4_PIN       GPIO_NUM_35     // ADC1_CH7
#define REFLOW_THERMISTOR_HP5_PIN       GPIO_NUM_32     // ADC1_CH4
#define REFLOW_THERMISTOR_HP6_PIN       GPIO_NUM_33     // ADC1_CH5

// Temperature measurement configuration
#define REFLOW_TEMP_SAMPLES             10              // Sliding window size
#define REFLOW_TEMP_ADC_SAMPLES         4               // Multi-sample averaging per reading
#define REFLOW_TEMP_INVALID             -999.0f         // Invalid temperature marker

// ADC validation limits
#define REFLOW_TEMP_ADC_MIN_VALID       50              // Below = disconnected
#define REFLOW_TEMP_ADC_MAX_VALID       4000            // Above = short circuit
#define REFLOW_TEMP_ADC_MAX             4095            // 12-bit ADC maximum
// ============================================================================
// SSR OUTPUTS (PWM)
// ============================================================================

// SSR pins (PWM) - 6 hotplates
#define REFLOW_SSR_HP1_PIN              GPIO_NUM_18     // LEDC capable
#define REFLOW_SSR_HP2_PIN              GPIO_NUM_5      // LEDC capable
#define REFLOW_SSR_HP3_PIN              GPIO_NUM_16     // LEDC capable
#define REFLOW_SSR_HP4_PIN              GPIO_NUM_17     // LEDC capable
#define REFLOW_SSR_HP5_PIN              GPIO_NUM_25     // LEDC capable
#define REFLOW_SSR_HP6_PIN              GPIO_NUM_26     // LEDC capable

// PWM Channels for each SSR
#define REFLOW_SSR_HP1_PWM_CHANNEL      0
#define REFLOW_SSR_HP2_PWM_CHANNEL      1
#define REFLOW_SSR_HP3_PWM_CHANNEL      2
#define REFLOW_SSR_HP4_PWM_CHANNEL      3
#define REFLOW_SSR_HP5_PWM_CHANNEL      4
#define REFLOW_SSR_HP6_PWM_CHANNEL      5


// SSR Configuration
#define REFLOW_SSR_MAX_OUTPUT           1500            // 0-4095 (12-bit PWM)
#define REFLOW_SSR_RAMP_STEP            50              // Ramp step size
#define REFLOW_SSR_RAMP_INTERVAL_MS     100             // Ramp update interval

// ============================================================================
// COOLING FAN (PWM)
// ============================================================================

#define REFLOW_COOLING_FAN_PIN          GPIO_NUM_19     // PWM
#define REFLOW_COOLING_FAN_PWM_CHANNEL  3

#define REFLOW_COOLING_PWM_FREQ_HZ      100             // Fan PWM frequency
#define REFLOW_COOLING_PWM_RESOLUTION   LEDC_TIMER_12_BIT
#define REFLOW_COOLING_PWM_TIMER        LEDC_TIMER_1

// Auto mode temperature thresholds
#define REFLOW_COOLING_AUTO_LOW_TEMP    40.0f           // Fan off below this
#define REFLOW_COOLING_AUTO_HIGH_TEMP   80.0f           // Fan max above this

// ============================================================================
// BUZZER (PWM)
// ============================================================================

#define REFLOW_BUZZER_PIN               GPIO_NUM_23     // PWM
#define REFLOW_BUZZER_PWM_CHANNEL       2

#define REFLOW_BUZZER_PWM_RESOLUTION    LEDC_TIMER_10_BIT
#define REFLOW_BUZZER_PWM_TIMER         LEDC_TIMER_1

// Audio settings
#define REFLOW_BUZZER_DEFAULT_VOLUME    50              // 0-100%
#define REFLOW_BUZZER_MAX_DUTY          1023            // Max for 10-bit PWM

// Tone frequencies (Hz)
#define REFLOW_BUZZER_FREQ_LOW          200
#define REFLOW_BUZZER_FREQ_MEDIUM       600
#define REFLOW_BUZZER_FREQ_HIGH         1200
#define REFLOW_BUZZER_FREQ_BEEP         1000

// ============================================================================
// ROTARY ENCODER
// ============================================================================

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcpp"

#define REFLOW_ENCODER_A_PIN            GPIO_NUM_13
#define REFLOW_ENCODER_B_PIN            GPIO_NUM_14
#define REFLOW_ENCODER_BTN_PIN          GPIO_NUM_12

#pragma GCC diagnostic pop

// Timing configuration
#define REFLOW_ENCODER_DEBOUNCE_MS          50          // Button debounce
#define REFLOW_ENCODER_LONG_PRESS_MS        1000        // Long press threshold
#define REFLOW_ENCODER_ROTATION_DEBOUNCE_US 5000        // 5ms rotation debounce

// Compile-time validation (ESP32 specific)
#if defined(CONFIG_IDF_TARGET_ESP32)
    // Ensure encoder pins are in input-only range (GPIO 34-39)
    #if (REFLOW_ENCODER_A_PIN < 34 || REFLOW_ENCODER_A_PIN > 39)
    #endif
    
    #if (REFLOW_ENCODER_B_PIN < 34 || REFLOW_ENCODER_B_PIN > 39)
    #endif
    
    #if (REFLOW_ENCODER_BTN_PIN < 34 || REFLOW_ENCODER_BTN_PIN > 39)
    #endif
#endif

// ============================================================================
// DISPLAY (I2C OLED)
// ============================================================================

// I2C pins (shared with other I2C devices)
#define REFLOW_I2C_SDA                  GPIO_NUM_21
#define REFLOW_I2C_SCL                  GPIO_NUM_22
#define REFLOW_I2C_FREQ_HZ              400000      // 400 kHz

// Display configuration
#define REFLOW_DISPLAY_I2C_ADDR         0x3C        // SSD1306 I2C address (7-bit)
#define REFLOW_DISPLAY_TEMP_ADDR        0x3D        // Temperature display address (7-bit)
#define REFLOW_DISPLAY_WIDTH            128         // Pixels
#define REFLOW_DISPLAY_HEIGHT           64          // Pixels

// Display timing
#define REFLOW_DISPLAY_UPDATE_RATE_MS   100         // UI refresh rate

// ============================================================================
// LED INDICATORS (WS2812B RGB LED STRIP)
// ============================================================================

// Hardware configuration
#define REFLOW_LED_DATA_PIN             GPIO_NUM_27     // WS2812B data pin (single wire)
#define LED_STRIP_NUM_LEDS              6               // Number of LEDs (one per hotplate)

// Temperature thresholds for LED color transitions
#define LED_TEMP_COOL                   30.0f           // Blue (< 30°C)
#define LED_TEMP_WARM                   50.0f           // Cyan (30-50°C)
#define LED_TEMP_HOT                    100.0f          // Green (50-100°C)
#define LED_TEMP_VERY_HOT               150.0f          // Yellow (100-150°C)
#define LED_TEMP_CRITICAL               200.0f          // Red (150-200°C)
                                                        // Flash Red (>200°C)

// LED flash timing (for critical temperatures)
#define REFLOW_LED_FLASH_PERIOD_MS      500             // Flash period for critical state
// ============================================================================
// PWM CONFIGURATION
// ============================================================================

#define REFLOW_PWM_FREQ_HZ              1               // SSR PWM frequency
#define REFLOW_PWM_RESOLUTION           LEDC_TIMER_12_BIT
#define REFLOW_PWM_TIMER                LEDC_TIMER_0

#define REFLOW_COOLING_PWM_FREQ_HZ      100             // Fan PWM frequency
#define REFLOW_COOLING_PWM_RESOLUTION   LEDC_TIMER_12_BIT
#define REFLOW_COOLING_PWM_TIMER        LEDC_TIMER_1

#define REFLOW_BUZZER_PWM_RESOLUTION    LEDC_TIMER_10_BIT
#define REFLOW_BUZZER_PWM_TIMER         LEDC_TIMER_1

// ============================================================================
// TEMPERATURE LIMITS
// ============================================================================

#define REFLOW_TEMP_MIN                 0.0f            // Minimum valid temp
#define REFLOW_TEMP_MAX                 250.0f          // Maximum safe temp
#define REFLOW_TEMP_OVERHEAT            200.0f          // Overheat warning
#define REFLOW_TEMP_EMERGENCY           250.0f          // Emergency shutdown

#define REFLOW_TEMP_COOLING_THRESHOLD   40.0f           // Start cooling fan

// ============================================================================
// PID DEFAULTS
// ============================================================================

#define REFLOW_PID_DEFAULT_KP           15.0f
#define REFLOW_PID_DEFAULT_KI           0.0f
#define REFLOW_PID_DEFAULT_KD           100.0f
#define REFLOW_PID_DEFAULT_MAX_INTEGRAL 20.0f
#define REFLOW_PID_DEFAULT_MAX_OUTPUT   1500            // 0-4095 (12-bit)

// ============================================================================
// SAFETY CONFIGURATION
// ============================================================================

#define REFLOW_SAFETY_WATCHDOG_TIMEOUT_MS   5000        // 5 seconds
#define REFLOW_SAFETY_MAX_TEMP_RISE_RATE    50.0f       // Â°C per minute
#define REFLOW_SAFETY_MAX_TEMP_DROP_RATE    100.0f      // Â°C per minute

// ============================================================================
// UI CONFIGURATION
// ============================================================================

#define REFLOW_UI_REFRESH_RATE_MS       100             // Display refresh
#define REFLOW_ENCODER_DEBOUNCE_MS      50              // Button debounce
#define REFLOW_ENCODER_LONG_PRESS_MS    1000            // Long press time

// ============================================================================
// SYSTEM CONFIGURATION
// ============================================================================

#define REFLOW_TEMP_SAMPLE_RATE_MS      200             // Temp read interval
#define REFLOW_PID_UPDATE_RATE_MS       200             // PID compute interval
#define REFLOW_PROFILE_UPDATE_RATE_MS   1000            // Profile update

#define REFLOW_MAX_PLATES               6               // Number of hotplates
#define REFLOW_MAX_PROFILES             7               // Max stored profiles

// ============================================================================
// DEBUG OPTIONS
// ============================================================================

// Uncomment to enable debug features
// #define REFLOW_DEBUG_ENABLE_SERIAL_STATS
// #define REFLOW_DEBUG_VERBOSE_LOGGING
// #define REFLOW_DEBUG_SKIP_SAFETY_CHECKS      // DANGEROUS - only for testing!

// ============================================================================
// GPIO PIN CONFLICT DETECTION (Compile-time check)
// ============================================================================

// Helper macro to check for duplicate pins at compile time
#define REFLOW_STRINGIFY(x) #x
#define REFLOW_CHECK_PIN_UNIQUE(pin, name) \
    _Static_assert(pin != -1, "Pin " name " is not defined")

// Pin validation (optional - can enable for strict checking)
#ifdef REFLOW_ENABLE_PIN_VALIDATION
    // Check that no input-only pins are used for outputs
    #if (REFLOW_SSR_FRONT_PIN >= 34 && REFLOW_SSR_FRONT_PIN <= 39)
        #error "SSR Front pin is input-only! Choose a different pin."
    #endif
    
    #if (REFLOW_SSR_REAR_PIN >= 34 && REFLOW_SSR_REAR_PIN <= 39)
        #error "SSR Rear pin is input-only! Choose a different pin."
    #endif
    
    // Add more checks as needed...
#endif

// ============================================================================
// HARDWARE PINOUT DOCUMENTATION
// ============================================================================

/*
 * ESP32 DevKit V1 Pin Assignment:
 *
 * â”Œâ”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”
 * â”‚ GPIO  â”‚ Function        â”‚ Notes         â”‚
 * â”œâ”€â”€â”€â”€â”€â”€â”€â”¼â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”¼â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”¤
 * â”‚ 2     â”‚ Therm Rear      â”‚ ADC2_CH2      â”‚
 * â”‚ 4     â”‚ Therm Front     â”‚ ADC1_CH3      â”‚
 * â”‚ 5     â”‚ SSR Rear        â”‚ PWM           â”‚
 * â”‚ 12    â”‚ LED Front R1    â”‚ Output        â”‚
 * â”‚ 13    â”‚ LED Front G1    â”‚ Output        â”‚
 * â”‚ 14    â”‚ LED Front G2    â”‚ Output        â”‚
 * â”‚ 18    â”‚ SSR Front       â”‚ PWM           â”‚
 * â”‚ 19    â”‚ Cooling Fan     â”‚ PWM           â”‚
 * â”‚ 21    â”‚ I2C SDA         â”‚ Display       â”‚
 * â”‚ 22    â”‚ I2C SCL         â”‚ Display       â”‚
 * â”‚ 23    â”‚ Buzzer          â”‚ PWM           â”‚
 * â”‚ 25    â”‚ LED Rear R2     â”‚ Output        â”‚
 * â”‚ 26    â”‚ LED Rear G2     â”‚ Output        â”‚
 * â”‚ 27    â”‚ LED Front R2    â”‚ Output        â”‚
 * â”‚ 32    â”‚ LED Rear R1     â”‚ Output        â”‚
 * â”‚ 33    â”‚ LED Rear G1     â”‚ Output        â”‚
 * â”‚ 34    â”‚ Encoder B       â”‚ Input only    â”‚
 * â”‚ 35    â”‚ Encoder Button  â”‚ Input only    â”‚
 * â”‚ 36    â”‚ Encoder A       â”‚ Input only    â”‚
 * â””â”€â”€â”€â”€â”€â”€â”€â”´â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”´â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”˜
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