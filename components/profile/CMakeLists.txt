idf_component_register(
    SRCS "profile.c"
    INCLUDE_DIRS "include"
    REQUIRES 
        esp_timer
        nvs_flash
        reflow_config
        pid_controller
)