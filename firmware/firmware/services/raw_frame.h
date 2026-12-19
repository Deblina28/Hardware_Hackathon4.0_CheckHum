/* Portable raw USB framing, explicit little-endian fields. */
#ifndef RAW_FRAME_H
#define RAW_FRAME_H
#include "mpu6050.h"
/** @brief Encode six-axis IMU block into228-byte destination.
 * @param[out] dst Required writable destination.
 * @param[in] block Required borrowed sample block.
 * @param[in] seq Sequence modulo65536.
 * @param[in] flags Wire flags.
 * @return228 on success,0 for null.
 */
size_t raw_frame_imu(uint8_t *dst,const mpu_block_t *block,uint16_t seq,uint8_t flags);
#endif
