#include "board.h"

#include "esp_log.h"
#include "driver/gpio.h"

static const char *TAG = "BOARD";

static i2c_master_bus_handle_t i2c_bus = NULL;

esp_err_t board_init(void)
{
    if (i2c_bus != NULL) {
        return ESP_OK;
    }

    const i2c_master_bus_config_t config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = BOARD_I2C_SDA,
        .scl_io_num = BOARD_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(
        &config,
        &i2c_bus
    );

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C initialization failed");
        return err;
    }

    ESP_LOGI(TAG, "Board initialized");

    return ESP_OK;
}

i2c_master_bus_handle_t board_get_i2c_bus(void)
{
    return i2c_bus;
}