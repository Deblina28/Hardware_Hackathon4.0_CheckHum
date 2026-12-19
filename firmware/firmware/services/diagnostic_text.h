/* Portable diagnostic formatting and measured electrical classifications. */
#ifndef DIAGNOSTIC_TEXT_H
#define DIAGNOSTIC_TEXT_H
#include <stddef.h>
#include <stdbool.h>
typedef enum { DIAG_PASS,DIAG_WARN,DIAG_FAIL } diagnostic_grade_t;
typedef struct { unsigned pass,warn,fail; } diagnostic_counts_t;
/** @brief Format one result and count it only if it fits.
 * @param[out] dst Borrowed destination.
 * @param[in] capacity Destination bytes.
 * @param[in,out] counts Required result totals.
 * @param[in] grade Result category.
 * @param[in] label Required label.
 * @param[in] detail Required measured result text.
 * @return true on full formatting, false on invalid input/truncation.
 */
bool diagnostic_result(char *dst,size_t capacity,diagnostic_counts_t *counts,diagnostic_grade_t grade,const char *label,const char *detail);
/** @brief Classify calibrated off/on pull-down experiment in mV.
 * @param[in] off_mv Voltage without pull-down.
 * @param[in] on_mv Voltage with pull-down.
 * @param[in] noise_mv Off-burst max-minus-min.
 * @param[in] off_threshold_mv Rig-off threshold.
 * @param[in] float_threshold_mv Noise threshold.
 * @return Immutable reference decision text.
 */
const char *diagnostic_adc_text(double off_mv,double on_mv,double noise_mv,double off_threshold_mv,double float_threshold_mv);
/** @brief Classify measured SD logic levels.
 * @param[in] up Logic level with pull-up.
 * @param[in] down Logic level with pull-down.
 * @return Immutable decision text.
 */
const char *diagnostic_sd_text(int up,int down);
/** @brief Format requested footer totals.
 * @param[out] dst Borrowed destination.
 * @param[in] capacity Destination bytes.
 * @param[in] counts Required totals.
 * @return true if full footer fits.
 */
bool diagnostic_footer(char *dst,size_t capacity,const diagnostic_counts_t *counts);
#endif
