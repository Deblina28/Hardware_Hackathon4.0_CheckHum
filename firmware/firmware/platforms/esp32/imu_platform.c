/* ESP-IDF resources for one core-1 IMU acquisition/output owner. */
#include "imu_platform.h"
#include "board.h"
#include "app_config.h"
#include "driver/i2c_master.h"
#include "driver/usb_serial_jtag.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t device;
static void (*service_run)(void);
/* Public synchronous I2C API consumes borrowed buffers before returning. */
static bool read_register(uint8_t reg, uint8_t *dst, size_t bytes)
{
    return (device != NULL) && i2c_master_transmit_receive(device,&reg,1U,dst,bytes,APP_I2C_TIMEOUT_MS) == ESP_OK;
}
static bool write_register(uint8_t reg, uint8_t value)
{
    const uint8_t bytes[2] = {reg,value};
    return (device != NULL) && i2c_master_transmit(device,bytes,sizeof(bytes),APP_I2C_TIMEOUT_MS) == ESP_OK;
}
static uint64_t now_us(void) { return (uint64_t)esp_timer_get_time(); }
static void delay_ms(uint32_t ms)
{
    TickType_t ticks = pdMS_TO_TICKS(ms);
    vTaskDelay(ticks > 0U ? ticks : 1U);
}
static void yield_tick(void) { vTaskDelay(1U); }
/* Task entry never returns, including USB installation failure. */
static void task_entry(void *argument)
{
    (void)argument;
    usb_serial_jtag_driver_config_t usb = {
        .tx_buffer_size=APP_USB_TX_BYTES, .rx_buffer_size=APP_USB_RX_BYTES
    };
    if (usb_serial_jtag_driver_install(&usb) == ESP_OK) {
        service_run();
    }
    vTaskDelete(NULL);
}
bool imu_platform_launch(void (*run)(void))
{
    if ((run == NULL) || (service_run != NULL)) { return false; }
    service_run = run;
    esp_log_level_set("*",ESP_LOG_NONE);
    if (xTaskCreatePinnedToCore(task_entry,"imu",APP_TASK_STACK_BYTES,NULL,5U,NULL,1) != pdPASS) {
        service_run = NULL;
        ESP_ERROR_CHECK(i2c_master_bus_rm_device(device));
        ESP_ERROR_CHECK(i2c_del_master_bus(bus));
        return false;
    }
    return true;
}
bool imu_platform_release_bus(void)
{
    if(device!=NULL){if(i2c_master_bus_rm_device(device)!=ESP_OK){return false;}device=NULL;}
    if(bus!=NULL){if(i2c_del_master_bus(bus)!=ESP_OK){return false;}bus=NULL;}return true;
}
bool imu_platform_scan_address(unsigned address)
{
    return bus!=NULL&&i2c_master_probe(bus,(uint16_t)address,20)==ESP_OK;
}
bool imu_platform_recover(void)
{
    if (device != NULL) {
        if (i2c_master_bus_rm_device(device) != ESP_OK) { return false; }
        device=NULL;
    }
    if (bus != NULL) {
        if (i2c_del_master_bus(bus) != ESP_OK) { return false; }
        bus=NULL;
    }
    gpio_config_t sda={.pin_bit_mask=1ULL << BOARD_I2C_SDA_GPIO,.mode=GPIO_MODE_INPUT,.pull_up_en=GPIO_PULLUP_ENABLE};
    gpio_config_t scl={.pin_bit_mask=1ULL << BOARD_I2C_SCL_GPIO,.mode=GPIO_MODE_INPUT_OUTPUT_OD,.pull_up_en=GPIO_PULLUP_ENABLE};
    if ((gpio_set_level(BOARD_I2C_SCL_GPIO,1) != ESP_OK) ||
        (gpio_config(&sda) != ESP_OK) || (gpio_config(&scl) != ESP_OK)) { return false; }
    for (unsigned clocks=0;clocks<32U;++clocks) {
        if (gpio_set_level(BOARD_I2C_SCL_GPIO,0) != ESP_OK) { return false; }
        esp_rom_delay_us(10);
        if (gpio_set_level(BOARD_I2C_SCL_GPIO,1) != ESP_OK) { return false; }
        esp_rom_delay_us(10);
        if (gpio_get_level(BOARD_I2C_SCL_GPIO) == 0) { return false; }
        if ((clocks>=8U) && (gpio_get_level(BOARD_I2C_SDA_GPIO) != 0)) { break; }
    }
    if (gpio_set_level(BOARD_I2C_SDA_GPIO,0) != ESP_OK) { return false; }
    if (gpio_set_direction(BOARD_I2C_SDA_GPIO,GPIO_MODE_INPUT_OUTPUT_OD) != ESP_OK) { return false; }
    esp_rom_delay_us(10);
    if (gpio_set_level(BOARD_I2C_SDA_GPIO,1) != ESP_OK) { return false; }
    esp_rom_delay_us(10);
    if (gpio_get_level(BOARD_I2C_SDA_GPIO) == 0) { return false; }
    i2c_master_bus_config_t config={.i2c_port=I2C_NUM_0,.sda_io_num=BOARD_I2C_SDA_GPIO,
        .scl_io_num=BOARD_I2C_SCL_GPIO,.clk_source=I2C_CLK_SRC_DEFAULT,.glitch_ignore_cnt=7,
        .flags.enable_internal_pullup=false};
    if (i2c_new_master_bus(&config,&bus) != ESP_OK) { return false; }
    i2c_device_config_t sensor={.dev_addr_length=I2C_ADDR_BIT_LEN_7,.device_address=BOARD_MPU_ADDRESS,
        .scl_speed_hz=BOARD_I2C_FREQ_HZ};
    return i2c_master_bus_add_device(bus,&sensor,&device) == ESP_OK;
}
mpu_io_t imu_platform_io(void)
{
    const mpu_io_t io = {read_register,write_register,now_us,delay_ms,yield_tick};
    return io;
}
bool imu_platform_send(const void *bytes, size_t length)
{
    if ((bytes == NULL) || (length == 0U) || (length > 4096U)) { return false; }
    return usb_serial_jtag_write_bytes(bytes,length,0) == (int)length;
}
bool imu_platform_command(char *command)
{
    return (command != NULL) && (usb_serial_jtag_read_bytes(command,1U,0) == 1);
}
