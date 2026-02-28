idf_component_register(
    SRCS "ssr.c"
    INCLUDE_DIRS "include"
    REQUIRES
        driver
        esp_timer
        reflow_config
)
