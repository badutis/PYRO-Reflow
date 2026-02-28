idf_component_register(
    SRCS 
        "thermistor_table.c"
        "temp_history.c"
    INCLUDE_DIRS "include"
    REQUIRES 
        driver
        esp_adc
        esp_timer
        reflow_config
)