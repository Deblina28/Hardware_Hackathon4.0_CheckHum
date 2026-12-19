/* Platform seam: single acquisition task owns bus and USB writes. */
#ifndef IMU_PLATFORM_H
#define IMU_PLATFORM_H
#include "mpu6050.h"
/** @brief Initialize USB and I2C once, then run service on core 1.
 * @param[in] run Non-null permanent task entry; must not return.
 * @return true if task created; false on resource or initialization failure.
 */
bool imu_platform_launch(void (*run)(void));
/** @brief Return permanent I2C/time callbacks; valid after platform launch. */
mpu_io_t imu_platform_io(void);
/** @brief Submit complete borrowed frame without waiting; buffer is copied.
 * @param[in] bytes Non-null readable buffer, retained only during call.
 * @param[in] length Frame size in bytes, 1..4096.
 * @return true if admitted in full, false if no room or invalid.
 */
bool imu_platform_send(const void *bytes, size_t length);
/** @brief Poll one USB command without waiting.
 * @param[out] command Non-null one-byte destination.
 * @return true when a byte was read; false otherwise.
 */
bool imu_platform_command(char *command);
/** @brief Tear down I2C, perform bounded9..32 recovery clocks and STOP, recreate bus.
 * @return true if recreated, false on teardown, stuck lines or SDK failure.
 * @pre Only the stream task calls this; no concurrent bus operations.
 */
bool imu_platform_recover(void);
/** @brief Release current I2C handles; caller must hold MPU diagnostic ownership. */
bool imu_platform_release_bus(void);
/** @brief Probe address on active bus with20ms timeout.
 * @param[in] address Seven-bit address1..126.
 * @return true on ACK, false on absent/bus error.
 */
bool imu_platform_scan_address(unsigned address);
#endif
