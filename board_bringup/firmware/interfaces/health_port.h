/* Machine-health platform seam; numerical policy remains portable. */
#ifndef HEALTH_PORT_H
#define HEALTH_PORT_H
#include "detector.h"
/** @brief Start independent MPU acquisition and LED workers; false on resource failure. */
bool health_port_start(void);
/** @brief Copy latest chronological accelerometer frames without waiting for sensor I/O.
 * @param[out] xyz Destination for capacity*3 signed counts.
 * @param[in] capacity Maximum frames, up to2048.
 * @return Copied frames; zero if missing or insufficient history.
 */
size_t health_port_vibration(int16_t *xyz,size_t capacity);
/** @brief Return MPU availability. */
bool health_port_mpu(void);
/** @brief True after first successful MPU init or three completed failed boot attempts. */
bool health_port_initial_done(void);
/** @brief Return latest die temperature C, NaN on last failed read. */
float health_port_die(void);
/** @brief Save/load/clear baseline keys only; null m/s with operation0 clears.
 * @param[in] operation -1 load,0 clear,1 save.
 * @param[in,out] m19 Caller array for medians, null only for clear.
 * @param[in,out] s19 Caller array for scales, null only for clear.
 * @return true after valid load or committed operation; false otherwise.
 */
bool health_port_baseline(int operation,float *m19,float *s19);
/** @brief Publish LED policy state without waiting.
 * @param[in] state Last detector state.
 * @param[in] jam JAM has priority over all states.
 */
void health_port_led(detector_state_t state,bool jam);
#endif
