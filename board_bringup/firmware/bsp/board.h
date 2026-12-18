/* Declarative Glyph wiring from Team53 rev11 and user-confirmed LED polarity. */
#ifndef BOARD_H
#define BOARD_H
#include "app_config.h"
#define BOARD_NAME "Glyph ESP32-S3 N4"
#define BOARD_LED_ACTIVE_LEVEL 1
#define BOARD_I2C_SDA_GPIO APP_I2C_SDA_GPIO
#define BOARD_I2C_SCL_GPIO APP_I2C_SCL_GPIO
#define BOARD_I2C_FREQ_HZ APP_I2C_FREQ_HZ
#define BOARD_MPU_ADDRESS MPU_ADDR
/* PCB R1 external 4.7k pull-up; open-drain bus, no internal pulls. */
#define BOARD_OW_GPIO APP_OW_GPIO
/* Rig-powered ACS712 IP- entry: OUT falls with current; unpowered OUT floats. */
#define BOARD_ISENSE_GPIO APP_ISENSE_GPIO
#define BOARD_ISENSE_ADC_CHANNEL 9
#define BOARD_I2S_SCK_GPIO APP_I2S_SCK_GPIO
#define BOARD_I2S_WS_GPIO APP_I2S_WS_GPIO
#define BOARD_I2S_SD_GPIO APP_I2S_SD_GPIO
/* INT15 is wired but unused. GPIO0 and GPIO21 are never configured. */
/** @brief Return the immutable board identity; performs no I/O. */
const char *board_name(void);
#endif
