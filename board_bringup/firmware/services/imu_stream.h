/* IMU command and stream policy; no hardware ownership. */
#ifndef IMU_STREAM_H
#define IMU_STREAM_H
#include <stdbool.h>
/** @brief Start the sole IMU stream task and its platform resources.
 * @return true on successful startup, false on initialization failure.
 * @pre Called once from application startup; does not wait for sensor presence.
 */
bool imu_stream_start(void);
#endif
