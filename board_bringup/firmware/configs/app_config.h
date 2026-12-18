/* IMU application constants; no other peripherals are enabled. */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H
#define APP_I2C_SDA_GPIO 14
#define APP_I2C_SCL_GPIO 13
#define APP_MPU_INT_GPIO 15
#define APP_I2C_FREQ_HZ 400000
#define MPU_ADDR 0x68
#define IMU_RATE_HZ 1000
#define IMU_SMPLRT_DIV 7
#define IMU_DLPF_CFG 0
#define IMU_ACCEL_FS_SEL 1
#define IMU_GYRO_FS_SEL 1
#define IMU_SAMPLE_BYTES 12
#define IMU_PKT_SAMPLES 18
#define IMU_SETTLE_MS 100
#define PKT_IMU 1
#define PKT_STATUS 6
#define FLAG_GAP 0x01
#define FLAG_FIRST 0x02
#define FLAG_FAULT 0x04
#define APP_USB_TX_BYTES 16384
#define APP_USB_RX_BYTES 256
#define APP_I2C_TIMEOUT_MS 20
#define APP_TASK_STACK_BYTES 8192
#define APP_RETRY_US 2000000ULL
#define APP_STATUS_US 1000000ULL
#define APP_READ_TIMEOUT_MS 50
#endif
