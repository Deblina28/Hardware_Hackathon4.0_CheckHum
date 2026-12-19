/* Portable six-axis IMU BLE wire encoder. */
#ifndef IMU_BLE_PACKET_H
#define IMU_BLE_PACKET_H
#include "mpu6050.h"
/** @brief Encode one little-endian 18-sample six-axis BLE notification without allocation.
 * @param[out] dst Borrowed writable buffer, at least APP_BLE_PACKET_BYTES bytes.
 * @param[in] capacity Buffer capacity in bytes.
 * @param[in] block Borrowed IMU block; all six raw axes are encoded.
 * @param[in] seq Shared USB/BLE block sequence, modulo 65536.
 * @param[in] flags Wire flags for this block.
 * @return 226 on success, zero on null input or insufficient space.
 */
size_t imu_ble_encode(uint8_t *dst, size_t capacity, const mpu_block_t *block,
                      uint16_t seq, uint8_t flags);
#endif
