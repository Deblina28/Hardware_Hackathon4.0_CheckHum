/* Portable anomaly detector; caller owns fixed storage and serializes each instance. */
#ifndef DETECTOR_H
#define DETECTOR_H
#include "features.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
enum { DETECTOR_EXACT_MAX=360, DETECTOR_BINS_MAX=512, DETECTOR_RING_MAX=36,
       DETECTOR_ALERT_MAX=8, DETECTOR_HEALTH_MAX=16 };
typedef enum { DETECTOR_LEARNING=0, DETECTOR_OK=1, DETECTOR_DRIFT=2,
               DETECTOR_ALERT=3, DETECTOR_IDLE=4 } detector_state_t;
typedef struct {
    double win_s,hist_span,idle_cur_a,idle_vib_g,z_alert,clear_z,tau;
    double drift_e_hi,drift_e_lo,drift_t,drift_ttl_h,mode_hz,z_clip_ewma,temp_range_floor_c;
    unsigned learn_windows,exact_windows,hist_bins,alert_n,alert_m,clear_n,slope_every;
    unsigned ring,drift_consec,health_win,mode_n,min_ring;
    bool has_current;
} detector_config_t;
typedef struct {
    detector_state_t state,base;
    unsigned health;
    int top,ttl_feat;
    double ttl_h;
    bool mode,idle,slope_tick,drift,alert;
    float z[FEATURES_COUNT],e[FEATURES_COUNT];
} detector_output_t;
typedef struct {
    detector_config_t config;
    bool initialized,baseline,hist_ready;
    unsigned n_learn,buffered,mode_ct,clear_ct,hit_pos,hit_count,health_pos,health_count;
    unsigned ring_pos,ring_count,post_phase;
    unsigned consec[FEATURES_COUNT];
    bool hits[DETECTOR_ALERT_MAX];
    double lam,lo[FEATURES_COUNT],hi[FEATURES_COUNT];
    float median[FEATURES_COUNT],scale[FEATURES_COUNT];
    float exact[DETECTOR_EXACT_MAX][FEATURES_COUNT];
    uint16_t hist[FEATURES_COUNT][DETECTOR_BINS_MAX];
    float history[DETECTOR_RING_MAX][FEATURES_COUNT];
    double health_history[DETECTOR_HEALTH_MAX];
    double scratch[DETECTOR_EXACT_MAX];
    detector_output_t output;
} detector_t;
/** @brief Return specified detector defaults; no global state is modified. */
detector_config_t detector_defaults(void);
/** @brief Validate and clamp config then reset all storage and histories.
 * @param[out] detector Caller-owned storage; do not place a large instance on a small task stack.
 * @param[in] config Borrowed configuration; fixed capacities are clamped. Learning count1..65535.
 * @return true on initialization; false on null or invalid numbers, instance unchanged.
 */
bool detector_begin(detector_t *detector,const detector_config_t *config);
/** @brief Process one finite19-feature window; IDLE freezes all learned/history state.
 * @param[in,out] detector Initialized exclusive instance; no concurrent access.
 * @param[in] x Borrowed19 finite values in feature order.
 * @param[out] output Borrowed destination; TTL NaN means no estimate.
 * @return true on success; false on invalid input, without modifying state or output.
 */
bool detector_update(detector_t *detector,const float x[FEATURES_COUNT],detector_output_t *output);
/** @brief Return whether a valid baseline exists; false on null. */
bool detector_has_baseline(const detector_t *detector);
/** @brief Return immutable19-element median view, null without baseline; valid until reset/import. */
const float *detector_median(const detector_t *detector);
/** @brief Return immutable19-element scale view, null without baseline; valid until reset/import. */
const float *detector_scale(const detector_t *detector);
/** @brief Return accepted non-idle learning windows, zero on null. */
unsigned detector_learn_count(const detector_t *detector);
/** @brief True if initialized and still learning; false on null. */
bool detector_learning(const detector_t *detector);
/** @brief Import baseline verbatim and reset monitoring state as after finalization.
 * @param[in,out] detector Initialized instance.
 * @param[in] median Borrowed19 finite medians; may be instance's own median view.
 * @param[in] scale Borrowed19 finite positive scales; may be own scale view.
 * @return true on success; false on invalid arguments without mutation.
 */
bool detector_set_baseline(detector_t *detector,const float median[FEATURES_COUNT],const float scale[FEATURES_COUNT]);
/** @brief Return state label or INVALID for an out-of-range state.
 * @param[in] state State number.
 * @return Immutable name string.
 */
const char *detector_state_name(detector_state_t state);
/** @brief Return immutable diagnostic hint, empty for rotation/invalid index.
 * @param[in] feature Feature index0..18.
 * @return Hint string; no allocation or I/O.
 */
const char *detector_hint(unsigned feature);
#endif
