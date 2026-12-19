/* Portable MPU-6050 register and FIFO owner. Caller serializes all access. */
#ifndef MPU6050_H
#define MPU6050_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_config.h"
typedef struct {
    bool (*read)(uint8_t reg, uint8_t *dst, size_t bytes);
    bool (*write)(uint8_t reg, uint8_t value);
    uint64_t (*now_us)(void);
    void (*delay_ms)(uint32_t ms);
    void (*yield_tick)(void);
} mpu_io_t;
typedef struct {
    uint32_t samples, overflows, sync_errors;
    uint16_t rate_x10;
    uint8_t who_am_i;
} mpu_stats_t;
typedef struct {
    uint32_t t0_us;
    uint8_t flags;
    int16_t axes[IMU_PKT_SAMPLES][6];
} mpu_block_t;
typedef struct {
    mpu_io_t io;
    mpu_stats_t stats;
    uint64_t next_us, rate_start_us;
    uint32_t rate_samples;
    unsigned count_failures;
    uint64_t empty_since;
    bool running, first, gap;
} mpu_t;
typedef enum { MPU_OK, MPU_TIMEOUT, MPU_IO_ERROR, MPU_INVALID, MPU_EMPTY } mpu_result_t;
/** @brief Configure sensor with reset delays. Blocks about 300 ms.
 * @param[out] sensor Exclusive caller-owned state, non-null.
 * @param[in] io Callbacks copied; all must remain valid for sensor lifetime.
 * @return true on completed configuration; false on invalid callbacks or bus failure.
 */
bool mpu_begin(mpu_t *sensor, const mpu_io_t *io);
/** @brief Reset and enable FIFO, anchoring a new timeline; blocks 2 ms.
 * @param[in,out] sensor Initialized exclusive state.
 * @return true on success, false on invalid state or bus error.
 */
bool mpu_start(mpu_t *sensor);
/** @brief Disable sampling into FIFO.
 * @param[in,out] sensor Initialized exclusive state.
 * @return true on success; false on invalid state or bus error. Local running is cleared.
 */
bool mpu_stop(mpu_t *sensor);
/** @brief Read 18 FIFO samples with bounded polling; output changes only on success.
 * @param[in,out] sensor Initialized running state; single-owner only.
 * @param[out] block Borrowed destination, not retained.
 * @param[in] timeout_ms Polling deadline in milliseconds, zero polls once.
 * @return MPU_OK, MPU_TIMEOUT, MPU_IO_ERROR or MPU_INVALID.
 * @note Individual bus operations additionally have the platform transaction timeout.
 */
mpu_result_t mpu_read_block(mpu_t *sensor, mpu_block_t *block, uint32_t timeout_ms);
#endif
