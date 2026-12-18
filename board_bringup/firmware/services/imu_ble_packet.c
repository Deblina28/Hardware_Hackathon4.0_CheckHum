/* Encode wire fields explicitly; no structure packing or SDK dependency. */
#include "imu_ble_packet.h"
#include "app_config.h"
static void put16(uint8_t *dst, uint16_t value)
{
    dst[0]=(uint8_t)value;
    dst[1]=(uint8_t)(value >> 8);
}
size_t imu_ble_encode(uint8_t *dst, size_t capacity, const mpu_block_t *block,
                      uint16_t seq, uint8_t flags)
{
    if ((dst == NULL) || (block == NULL) || (capacity < APP_BLE_PACKET_BYTES)) { return 0U; }
    dst[0]=PKT_IMU; dst[1]=flags; put16(dst+2,seq);
    put16(dst+4,(uint16_t)block->t0_us);
    put16(dst+6,(uint16_t)(block->t0_us >> 16));
    put16(dst+8,IMU_PKT_SAMPLES);
    for (size_t i=0; i < IMU_PKT_SAMPLES; ++i) {
        for (size_t axis=0; axis < 6U; ++axis) {
            put16(dst+10U+i*12U+axis*2U,(uint16_t)block->axes[i][axis]);
        }
    }
    return APP_BLE_PACKET_BYTES;
}
