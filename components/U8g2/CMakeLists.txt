file(GLOB U8G2_SOURCES "csrc/*.c")

idf_component_register(
    SRCS ${U8G2_SOURCES} "u8g2_esp32_hal.c"
    INCLUDE_DIRS "." "csrc" "include"
    REQUIRES driver
)