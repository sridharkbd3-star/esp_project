#ifndef BOARD_H
#define BOARD_H

#include "esp_err.h"
#include "driver/i2c_master.h"

/* Shared I2C pins */
#define BOARD_I2C_SDA GPIO_NUM_11
#define BOARD_I2C_SCL GPIO_NUM_10

/* LCD pins */
#define BOARD_LCD_CLK GPIO_NUM_40
#define BOARD_LCD_D0  GPIO_NUM_46
#define BOARD_LCD_D1  GPIO_NUM_45
#define BOARD_LCD_D2  GPIO_NUM_42
#define BOARD_LCD_D3  GPIO_NUM_41
#define BOARD_LCD_CS  GPIO_NUM_21
#define BOARD_LCD_BL  GPIO_NUM_5

/* Board initialization */
esp_err_t board_init(void);

/* Access shared I2C bus */
i2c_master_bus_handle_t board_get_i2c_bus(void);

#endif