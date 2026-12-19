/* Start only the IMU subsystem; platform reports resource failure over console. */
#include "app.h"
#include "imu_stream.h"
#include "logger.h"
void app_start(void)
{
    if (!imu_stream_start()) {
        ESP_LOGE("app", "IMU platform startup failed");
    }
}
