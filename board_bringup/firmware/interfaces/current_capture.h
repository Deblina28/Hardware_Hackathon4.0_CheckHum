/* Current worker mailbox/queue seam; no ADC exposed to stream owner. */
#ifndef CURRENT_CAPTURE_H
#define CURRENT_CAPTURE_H
#include <stdbool.h>
#include <stdint.h>
#include "app_config.h"
typedef struct { uint32_t t_us; uint16_t seq,out_mv; uint8_t flags; int16_t ma[APP_CUR_SAMPLES]; float amps[APP_CUR_SAMPLES]; } current_block_t;
typedef struct { float zero_mv; uint16_t out_mv; int16_t ma; bool off; } current_snapshot_t;
typedef struct { float mv; bool accepted,saved; } current_zero_result_t;
/** @brief Initialize calibrated ADC and worker once; false if unavailable. */
bool current_capture_start(void);
/** @brief Poll copied block without waiting.
 * @param[out] block Required borrowed destination.
 * @return true when consumed.
 */
bool current_capture_pop(current_block_t *block);
/** @brief Return latest coherent snapshot, off/zero-output before first sample. */
current_snapshot_t current_capture_snapshot(void);
/** @brief Coalesce an asynchronous400-read zero request; never waits for ADC/NVS. */
void current_capture_zero(void);
/** @brief Consume calibration result without waiting.
 * @param[out] result Required borrowed destination.
 * @return true if a result was consumed.
 */
bool current_capture_zero_result(current_zero_result_t *result);
#endif
