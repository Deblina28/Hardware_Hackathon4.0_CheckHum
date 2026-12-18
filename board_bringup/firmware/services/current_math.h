/* Portable ACS712 conversion and zero validation. */
#ifndef CURRENT_MATH_H
#define CURRENT_MATH_H
#include <stdbool.h>
#include <stdint.h>
/** @brief Validate finite zero voltage in inclusive2200..2800mV.
 * @param[in] zero_mv Candidate millivolts.
 * @return true when valid.
 */
bool current_zero_valid(float zero_mv);
/** @brief Convert calibrated burst voltage to signed mA; saturates int16.
 * @param[in] mean_mv Burst mean in mV.
 * @param[in] spread_mv Burst max-minus-min in mV.
 * @param[in] zero_mv Valid zero calibration in mV.
 * @param[out] off Required output, true for off/noisy/invalid input.
 * @return Signed mA, zero when off or off pointer null.
 */
int16_t current_math_ma(float mean_mv, float spread_mv, float zero_mv, bool *off);
#endif
