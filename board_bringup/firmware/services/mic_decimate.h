/* Stateful portable32kHz to16kHz pair averaging. */
#ifndef MIC_DECIMATE_H
#define MIC_DECIMATE_H
#include <stdbool.h>
#include <stdint.h>
typedef struct { bool pending; int32_t first; } mic_decimator_t;
/** @brief Consume one left-aligned24-bit slot; retain odd sample across calls.
 * @param[in,out] state Non-null exclusive state, initially zero.
 * @param[in] slot Raw32-bit I2S slot with signed24-bit data in upper bits.
 * @param[out] sample Non-null output; updated only on complete pair.
 * @return true for a completed16-bit average, false for odd input/null.
 */
bool mic_decimate(mic_decimator_t *state,uint32_t slot,int16_t *sample);
/** @brief Consume a slot preserving24-bit averaged output.
 * @param[in,out] state Initialized exclusive state.
 * @param[in] slot Left-aligned24-bit slot.
 * @param[out] sample Non-null signed24-bit result.
 * @return true on pair completion, false otherwise.
 */
bool mic_decimate24(mic_decimator_t *state,uint32_t slot,int32_t *sample);
#endif
