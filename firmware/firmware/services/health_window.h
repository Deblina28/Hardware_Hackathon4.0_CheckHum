/* Portable window evaluation and live JAM policy; exclusive caller ownership. */
#ifndef HEALTH_WINDOW_H
#define HEALTH_WINDOW_H
#include "detector.h"
typedef bool (*health_save_fn)(const float *,const float *,void *);
typedef struct { detector_t detector;float features[19];detector_output_t output;unsigned windows,high,low;bool jam; } health_window_t;
/** @brief Reset detector and JAM using caller configuration.
 * @param[out] h Non-null caller storage.
 * @param[in] config Non-null detector config.
 * @return true on valid initialization.
 */
bool health_window_begin(health_window_t *h,const detector_config_t *config);
/** @brief Evaluate collected window; temperature slots filled with fallbacks.
 * @param[in,out] h Initialized exclusive instance.
 * @param[in] vib Borrowed interleaved XYZ, null if unavailable.
 * @param[in] n Vibration frames.
 * @param[in] mic Borrowed24-bit samples, null if unavailable.
 * @param[in] m Audio samples.
 * @param[in] current Borrowed ampere values, null if k zero.
 * @param[in] k Current samples.
 * @param[in] probe Latest valid probe C or NaN.
 * @param[in] die Die C or NaN.
 * @param[in] save Optional baseline-save callback, called once on learning completion.
 * @param[in] context Borrowed callback context.
 * @return true if evaluated; false on invalid features or save failure.
 */
bool health_window_end(health_window_t *h,const int16_t *vib,size_t n,const int32_t *mic,size_t m,const float *current,size_t k,float probe,float die,health_save_fn save,void *context);
/** @brief Apply one actual500ms JAM tick; no catch-up ticks.
 * @param[in,out] h Initialized state.
 * @param[in] available ADC available.
 * @param[in] off Rig off.
 * @param[in] amps Latest amperes.
 * @return Current JAM state.
 */
bool health_window_live(health_window_t *h,bool available,bool off,float amps);
#endif
