/* Nonblocking BLE seam; packet buffers are borrowed only during submit. */
#ifndef IMU_BLE_H
#define IMU_BLE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
/** @brief Initialize BLE once; false leaves USB operation available. */
bool imu_ble_start(void);
/** @brief Submit a copied packet without waiting; false means skipped/dropped.
 * @param[in] packet Readable encoded IMU or microphone packet, not retained.
 * @param[in] length Must equal APP_BLE_PACKET_BYTES for IMU or APP_MIC_BLE_BYTES for mic.
 * @return true if admitted to bounded queue, not proof of delivery.
 */
bool imu_ble_submit(const uint8_t *packet, size_t length);
/** @brief Report whether advertising has successfully started at least once. */
bool imu_ble_advertised(void);
/** @brief Return count of successful NimBLE notification submissions, not ACKs. */
uint32_t imu_ble_sent(void);
/** @brief Return actual repeated notification attempts. */
uint32_t imu_ble_retries(void);
/** @brief Return notifications abandoned after retry/permanent error. */
uint32_t imu_ble_drops(void);
#endif
