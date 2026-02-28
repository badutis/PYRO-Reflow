idf_component_register(
    SRCS "temp_display.c"
    INCLUDE_DIRS "include"
    REQUIRES 
        driver
        log
        temperature
        U8g2
        reflow_config
)