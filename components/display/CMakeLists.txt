idf_component_register(
    SRCS "display.c"
    INCLUDE_DIRS "include"
    REQUIRES 
        "driver"
        "u8g2"
        "temperature"
)