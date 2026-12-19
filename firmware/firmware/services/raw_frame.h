/* Portable raw USB framing; callers provide fixed-size writable destinations. */
#ifndef RAW_FRAME_H
#define RAW_FRAME_H
#include "mpu6050.h"
/** @brief Encode228-byte six-axis frame, or return0 for null input.
 * @param[out] dst Destination of at least228 bytes, borrowed during call.
 * @param[in] block Required borrowed18-sample block.
 * @param[in] seq Modulo65536 sequence.
 * @param[in] flags Wire flags.
 * @return228 on success,0 on null.
 */
size_t raw_frame_imu(uint8_t *dst,const mpu_block_t *block,uint16_t seq,uint8_t flags);
/** @brief Encode236-byte microphone frame with112 signed samples.
 * @param[out] dst Required236-byte destination.
 * @param[in] samples Required borrowed112-sample buffer.
 * @param[in] seq Sequence.
 * @param[in] time_us Low32-bit timestamp.
 * @param[in] flags Wire flags.
 * @return236 on success,0 on null.
 */
size_t raw_frame_mic(uint8_t *dst,const int16_t *samples,uint16_t seq,uint32_t time_us,uint8_t flags);
/** @brief Encode16-byte temperature frame; preserves invalid0x8000 values.
 * @param[out] dst Required16-byte destination.
 * @param[in] probe Probe sixteenths Celsius.
 * @param[in] die Raw MPU die temperature.
 * @param[in] seq Sequence.
 * @param[in] time_us Timestamp.
 * @param[in] flags Wire flags.
 * @return16 on success,0 on null.
 */
size_t raw_frame_temp(uint8_t *dst,int16_t probe,int16_t die,uint16_t seq,uint32_t time_us,uint8_t flags);
/** @brief Encode32-byte STATUS including zero reserved byte.
 * @param[out] dst Required32-byte destination.
 * @param[in] stats Borrowed sensor stats; rate_x10 used verbatim.
 * @param[in] uart_drops USB drop counter.
 * @param[in] seq Sequence.
 * @param[in] time_us Timestamp.
 * @param[in] flags Wire flags.
 * @return32 on success,0 on null.
 */
size_t raw_frame_status(uint8_t *dst,const mpu_stats_t *stats,uint32_t uart_drops,uint16_t seq,uint32_t time_us,uint8_t flags);
#endif
