#include "u8g2_esp32_hal.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "U8G2_HAL";
static u8g2_esp32_hal_t hal_config;

void u8g2_esp32_hal_init(u8g2_esp32_hal_t config) {
    memcpy(&hal_config, &config, sizeof(u8g2_esp32_hal_t));
    
    // Configure I2C
    i2c_config_t i2c_conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = config.sda,
        .scl_io_num = config.scl,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = config.clk_speed,
    };
    
    ESP_ERROR_CHECK(i2c_param_config(config.i2c_port, &i2c_conf));
    ESP_ERROR_CHECK(i2c_driver_install(config.i2c_port, I2C_MODE_MASTER, 0, 0, 0));
    
    ESP_LOGI(TAG, "I2C initialized: SDA=%d, SCL=%d", config.sda, config.scl);
}

uint8_t u8g2_esp32_i2c_byte_cb(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr) {
    switch(msg) {
        case U8X8_MSG_BYTE_SEND: {
            uint8_t *data = (uint8_t*)arg_ptr;
            i2c_master_write_to_device(hal_config.i2c_port, u8x8_GetI2CAddress(u8x8) >> 1,
                                       data, arg_int, 1000 / portTICK_PERIOD_MS);
            break;
        }
        case U8X8_MSG_BYTE_INIT:
            break;
        case U8X8_MSG_BYTE_SET_DC:
            break;
        case U8X8_MSG_BYTE_START_TRANSFER:
            break;
        case U8X8_MSG_BYTE_END_TRANSFER:
            break;
        default:
            return 0;
    }
    return 1;
}

uint8_t u8g2_esp32_gpio_and_delay_cb(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr) {
    switch(msg) {
        case U8X8_MSG_DELAY_MILLI:
            vTaskDelay(arg_int / portTICK_PERIOD_MS);
            break;
        case U8X8_MSG_DELAY_10MICRO:
           esp_rom_delay_us(arg_int * 10);
            break;
        case U8X8_MSG_DELAY_100NANO:
            esp_rom_delay_us(1);
            break;
        case U8X8_MSG_GPIO_AND_DELAY_INIT:
            break;
        default:
            return 0;
    }
    return 1;
}
