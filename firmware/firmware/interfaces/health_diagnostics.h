/* App calls diagnostics synchronously; platform owns exclusive peripheral access. */
#ifndef HEALTH_DIAGNOSTICS_H
#define HEALTH_DIAGNOSTICS_H
#include "diagnostic_text.h"
#include <stdint.h>
typedef struct { uint8_t id,power;int16_t accel[3],last[3];unsigned fifo,total;float die,rate,live; } diagnostic_mpu_t;
typedef struct { int raw;float mv,spread,zero; } diagnostic_adc_t;
/** @brief Measure MPU exclusively and restore FIFO; false on access/read/restore failure.
 * @param[out] result Non-null measurement destination.
 * @param[in] rate_test Enable500ms FIFO production measurement.
 */
bool health_diagnostic_mpu(diagnostic_mpu_t *result,bool rate_test);
/** @brief Blink LED exclusively six toggles; true on all SDK writes. */
bool health_diagnostic_led(void);
/** @brief Perform calibrated ADC diagnostic or20-line timed experiment.
 * @param[out] result Required measurement.
 * @param[in] verbose True prints adc command experiment.
 */
bool health_diagnostic_adc(diagnostic_adc_t *result,bool verbose);
/** @brief Run raw mic check or stereo/permutation/off/on command.
 * @param[in] mode 0 selftest,1 stereo,2 scan,3 off,4 on.
 * @param[out] detail Required writable buffer.
 * @param[in] capacity Detail bytes.
 * @return Measured selftest grade or command success/failure.
 */
diagnostic_grade_t health_diagnostic_mic(unsigned mode,char *detail,size_t capacity);
/** @brief Measure probe exclusively and publish valid value.
 * @param[out] detail Required destination.
 * @param[in] capacity Bytes.
 * @return Probe measurement grade.
 */
diagnostic_grade_t health_diagnostic_probe(char *detail,size_t capacity);
/** @brief Run scan or bitbang diagnostic and restore MPU.
 * @param[in] bitbang True selects i2cbb, false scan.
 * @return true on restored bus/MPU.
 */
bool health_diagnostic_i2c(bool bitbang);
/** @brief Selftest orchestration using actual peripheral measurements.
 * @param[in] learning Detector learning status.
 * @param[in] count Learned count.
 * @param[in] total Configured learning windows.
 */
void health_diagnostic_test(bool learning,unsigned count,unsigned total);
#endif
