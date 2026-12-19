/* Portable19-feature extraction; shared static workspace requires serialized calls. */
#ifndef FEATURES_H
#define FEATURES_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
enum { FEATURES_COUNT=19, FEATURES_FFT_MAX=1024, FEATURES_VIB_MAX=2048 };
typedef enum {
    FEATURE_VIB_RMS_G, FEATURE_VIB_PEAK_G, FEATURE_VIB_CREST, FEATURE_VIB_KURT,
    FEATURE_ROT_HZ, FEATURE_VIB_1X_G, FEATURE_VIB_2X_G, FEATURE_VIB_HF_G,
    FEATURE_SND_RMS_DBFS, FEATURE_SND_LO_DB, FEATURE_SND_MID_DB, FEATURE_SND_HI_DB,
    FEATURE_SND_CENTROID_HZ, FEATURE_SND_BPF_DB, FEATURE_CUR_RMS_A,
    FEATURE_CUR_THD, FEATURE_CUR_CREST, FEATURE_TEMP_MOTOR_C, FEATURE_TEMP_RISE_C
} feature_index_t;
typedef struct {
    float fs_vib,fs_mic;
    size_t nper_vib,nper_mic;
    float vib_lsb_per_g,mic_fs,rot_lo_hz,rot_hi_hz;
    unsigned n_blades;
} features_config_t;
extern const char *const features_names[FEATURES_COUNT];
/** @brief Return specified default rates, scales, windows and rotation settings. */
features_config_t features_defaults(void);
/** @brief Extract vibration slots0..7; others unchanged. No allocation; non-reentrant.
 * @param[in] config Valid finite positive rates/scales; power-of-two windows4..1024.
 * @param[in] xyz Borrowed interleaved signed XYZ counts,3*n elements.
 * @param[in] n Sample frames, nper_vib..2048.
 * @param[in,out] output Caller-owned19 floats. Unchanged on invalid input.
 * @return true on success, false on invalid arguments/configuration.
 */
bool features_vibration(const features_config_t *config,const int16_t *xyz,size_t n,float output[FEATURES_COUNT]);
/** @brief Extract sound slots8..13 directly from signed24-bit counts; non-reentrant.
 * @param[in] config Same validity contract as vibration.
 * @param[in] samples Borrowed m signed counts in -8388608..8388607.
 * @param[in] m At least nper_mic; incomplete final segment omitted from PSD only.
 * @param[in] rot_hz Finite nonnegative rotation frequency in Hz.
 * @param[in,out] output Caller-owned19 floats; other slots preserved; unchanged on failure.
 * @return true on success, false on invalid input/configuration.
 */
bool features_sound(const features_config_t *config,const int32_t *samples,size_t m,float rot_hz,float output[FEATURES_COUNT]);
/** @brief Extract current slots14..16; empty input writes three zeros.
 * @param[in] samples Borrowed finite ampere samples, may be null only if k=0.
 * @param[in] k Number of samples.
 * @param[in,out] output Caller-owned19 floats; other slots unchanged.
 * @return true on success, false on null/nonfinite input; unchanged on failure.
 */
bool features_current(const float *samples,size_t k,float output[FEATURES_COUNT]);
#endif
