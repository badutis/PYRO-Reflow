idf_component_register(
    SRCS 
        "main.c"
        "led_control.c"
        "temperature.c"
        "ssr.c"
        "pid.c"
        "safety.c"
        "cooling.c"
        "buzzer.c"
        "encoder.c"
	"temp_display.c"
        "display.c"
        "ui.c"
        "profile.c"
        "thermistor_table.c"
        "temp_history.c"
        "u8g2_esp32_hal.c"
    INCLUDE_DIRS 
        "."
    REQUIRES 
        driver       # GPIO, LEDC, ADC, I2C
        led_strip    # ← WS2812B support
        esp_adc      # ADC calibration
        esp_timer    # High-res timers
)