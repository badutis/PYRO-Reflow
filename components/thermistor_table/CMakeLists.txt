idf_component_register(
    SRCS 
        "temperature.c"
        "temp_history.c"
    INCLUDE_DIRS "include"
    REQUIRES 
        "driver"
        "esp_adc"
        "esp_timer"
)