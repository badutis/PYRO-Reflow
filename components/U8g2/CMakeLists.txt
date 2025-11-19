# U8g2 component for ESP32
# Only include necessary files for SSD1306 128x64 I2C display

set(U8G2_CSRC_DIR "csrc")

idf_component_register(
    SRCS 
        # ESP32 HAL
        "u8g2_esp32_hal.c"
        
        # Core U8g2 functions (REQUIRED)
        "${U8G2_CSRC_DIR}/u8g2_setup.c"
        "${U8G2_CSRC_DIR}/u8g2_d_setup.c"
        "${U8G2_CSRC_DIR}/u8g2_d_memory.c"
        "${U8G2_CSRC_DIR}/u8g2_buffer.c"
        "${U8G2_CSRC_DIR}/u8g2_box.c"
        "${U8G2_CSRC_DIR}/u8g2_circle.c"
        "${U8G2_CSRC_DIR}/u8g2_line.c"
        "${U8G2_CSRC_DIR}/u8g2_ll_hvline.c"
        "${U8G2_CSRC_DIR}/u8g2_hvline.c"
        "${U8G2_CSRC_DIR}/u8g2_font.c"
        "${U8G2_CSRC_DIR}/u8g2_fonts.c"
        "${U8G2_CSRC_DIR}/u8g2_intersection.c"
        "${U8G2_CSRC_DIR}/u8g2_kerning.c"
        "${U8G2_CSRC_DIR}/u8g2_polygon.c"
        "${U8G2_CSRC_DIR}/u8g2_selection_list.c"
        
        # Low-level U8x8 functions (REQUIRED)
        "${U8G2_CSRC_DIR}/u8x8_setup.c"
        "${U8G2_CSRC_DIR}/u8x8_cad.c"
        "${U8G2_CSRC_DIR}/u8x8_byte.c"
        "${U8G2_CSRC_DIR}/u8x8_gpio.c"
        "${U8G2_CSRC_DIR}/u8x8_display.c"
        "${U8G2_CSRC_DIR}/u8x8_string.c"
        "${U8G2_CSRC_DIR}/u8x8_u8toa.c"
        "${U8G2_CSRC_DIR}/u8x8_u16toa.c"
        "${U8G2_CSRC_DIR}/u8x8_input_value.c"
        "${U8G2_CSRC_DIR}/u8x8_message.c"
        
        # ONLY SSD1306 128x64 driver (minimizuojame dydį)
        "${U8G2_CSRC_DIR}/u8x8_d_ssd1306_128x64_noname.c"
        
        # OPTIONAL: Pridėti daugiau font'ų jei reikia
        # Pagal nutylėjimą u8g2_fonts.c jau turi core fonts
        
    INCLUDE_DIRS 
        "."
        "${U8G2_CSRC_DIR}"
        
    REQUIRES 
        "driver"
)

# Compiler optimizations for size (optional)
target_compile_options(${COMPONENT_LIB} PRIVATE 
    -Os              # Optimize for size
    -ffunction-sections
    -fdata-sections
)