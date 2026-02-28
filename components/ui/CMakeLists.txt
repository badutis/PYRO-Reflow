idf_component_register(
    SRCS "ui.c"
    INCLUDE_DIRS "include"
    REQUIRES 
        display
        encoder
        profile
        temperature
        driver
        reflow_config
)