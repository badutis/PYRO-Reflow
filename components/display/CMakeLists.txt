idf_component_register(
    SRCS "display.c"
    INCLUDE_DIRS "include"
    REQUIRES 
        driver
        temperature
        reflow_config
        U8g2
)