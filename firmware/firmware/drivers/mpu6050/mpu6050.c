/* MPU-6050 FIFO sequencing and forward timeline, independent of ESP-IDF. */
#include "mpu6050.h"
#include <string.h>
enum { REG_CONFIG=0x1a, REG_DIV=0x19, REG_GYRO=0x1b, REG_ACCEL=0x1c,
       REG_FIFO_EN=0x23, REG_INT_EN=0x38, REG_SIGNAL_RESET=0x68,
       REG_USER=0x6a, REG_POWER=0x6b, REG_COUNT=0x72, REG_FIFO=0x74,
       REG_WHO=0x75, FIFO_OVERFLOW=1008, BURST_BYTES=24,
       SAMPLE_US=1000, SYNC_SAMPLES=12 };

bool mpu_begin(mpu_t *sensor, const mpu_io_t *io)
{
    if ((sensor == NULL) || (io == NULL) || (io->read == NULL) ||
        (io->write == NULL) || (io->now_us == NULL) ||
        (io->delay_ms == NULL) || (io->yield_tick == NULL)) { return false; }
    memset(sensor, 0, sizeof(*sensor));
    sensor->io = *io;
    if (!io->read(REG_WHO, &sensor->stats.who_am_i, 1U)) { return false; }
    if (!io->write(REG_POWER, 0x80)) { return false; }
    io->delay_ms(100U);
    if (!io->write(REG_SIGNAL_RESET, 0x07)) { return false; }
    io->delay_ms(50U);
    if (!io->write(REG_POWER, 0x01)) { return false; }
    io->delay_ms(50U);
    const uint8_t setup[][2] = {
        {REG_INT_EN,0}, {REG_FIFO_EN,0}, {REG_USER,0},
        {REG_CONFIG,IMU_DLPF_CFG}, {REG_DIV,IMU_SMPLRT_DIV},
        {REG_GYRO,IMU_GYRO_FS_SEL << 3}, {REG_ACCEL,IMU_ACCEL_FS_SEL << 3}
    };
    for (size_t i=0; i < sizeof(setup)/sizeof(setup[0]); ++i) {
        if (!io->write(setup[i][0],setup[i][1])) { return false; }
    }
    io->delay_ms(IMU_SETTLE_MS);
    return true;
}
bool mpu_start(mpu_t *sensor)
{
    if ((sensor == NULL) || (sensor->io.write == NULL)) { return false; }
    sensor->running = false;
    if (!sensor->io.write(REG_FIFO_EN,0) || !sensor->io.write(REG_USER,0x04)) { return false; }
    sensor->io.delay_ms(2U);
    if (!sensor->io.write(REG_FIFO_EN,0x78) || !sensor->io.write(REG_USER,0x40)) { return false; }
    sensor->next_us = sensor->io.now_us();
    sensor->rate_start_us = sensor->next_us;
    sensor->rate_samples = 0;
    sensor->stats.rate_x10 = 0;
    sensor->first = true;
    sensor->gap = false;
    sensor->running = true;
    return true;
}
bool mpu_stop(mpu_t *sensor)
{
    if ((sensor == NULL) || (sensor->io.write == NULL)) { return false; }
    sensor->running = false;
    sensor->stats.rate_x10 = 0;
    const bool fifo_ok = sensor->io.write(REG_FIFO_EN,0);
    const bool user_ok = sensor->io.write(REG_USER,0);
    return fifo_ok && user_ok;
}
mpu_result_t mpu_read_block(mpu_t *sensor, mpu_block_t *block, uint32_t timeout_ms)
{
    if ((sensor == NULL) || (block == NULL) || !sensor->running) { return MPU_INVALID; }
    const uint64_t began_us = sensor->io.now_us();
    uint16_t count = 0;
    uint64_t now_us = began_us;
    for (;;) {
        uint8_t bytes[2];
        if (!sensor->io.read(REG_COUNT,bytes,sizeof(bytes))) { return MPU_IO_ERROR; }
        count = (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
        now_us = sensor->io.now_us();
        uint8_t interrupt_status=0;
        if(!sensor->io.read(0x3a,&interrupt_status,1)){return MPU_IO_ERROR;}
        if (count >= FIFO_OVERFLOW || (interrupt_status&0x10U)!=0U) {
            ++sensor->stats.overflows;
            sensor->gap = true;
            if (!sensor->io.write(REG_USER,0x44)) { return MPU_IO_ERROR; }
            sensor->next_us = sensor->io.now_us();
            return MPU_TIMEOUT;
        } else if (count >= IMU_PKT_SAMPLES * IMU_SAMPLE_BYTES) {
            break;
        }
        if ((now_us - began_us) >= (uint64_t)timeout_ms * 1000U) { return MPU_TIMEOUT; }
        sensor->io.yield_tick();
    }
    const int64_t fill_us=(int64_t)(count/IMU_SAMPLE_BYTES)*SAMPLE_US;
    const int64_t elapsed_us=(int64_t)now_us-(int64_t)sensor->next_us;
    const int64_t delta=elapsed_us-fill_us;
    const int64_t difference=delta<0?-delta:delta;
    if (!sensor->first && (difference > SYNC_SAMPLES * SAMPLE_US)) {
        ++sensor->stats.sync_errors;
        sensor->next_us = (int64_t)now_us >= fill_us ? (uint64_t)((int64_t)now_us-fill_us) : 0U;
        sensor->gap = true;
    }
    uint8_t raw[IMU_PKT_SAMPLES * IMU_SAMPLE_BYTES];
    for (size_t offset=0; offset < sizeof(raw);) {
        size_t length = sizeof(raw)-offset;
        if (length > BURST_BYTES) { length = BURST_BYTES; }
        if (!sensor->io.read(REG_FIFO,&raw[offset],length)) {
            /* A partial FIFO consumption cannot be replayed: reset before retry. */
            sensor->gap = true;
            if (!sensor->io.write(REG_USER,0x44)) { sensor->running = false; }
            sensor->next_us = sensor->io.now_us();
            return MPU_IO_ERROR;
        }
        offset += length;
    }
    uint8_t final_status=0;
    if(!sensor->io.read(0x3a,&final_status,1)){sensor->gap=true;return MPU_IO_ERROR;}
    if((final_status&0x10U)!=0U){++sensor->stats.overflows;sensor->gap=true;if(!sensor->io.write(REG_USER,0x44)){return MPU_IO_ERROR;}sensor->next_us=sensor->io.now_us();return MPU_TIMEOUT;}
    block->t0_us = (uint32_t)sensor->next_us;
    block->flags = (uint8_t)((sensor->first ? FLAG_FIRST : 0) | (sensor->gap ? FLAG_GAP : 0));
    for (size_t i=0; i < IMU_PKT_SAMPLES; ++i) {
        for (size_t axis=0; axis < 6U; ++axis) {
            size_t offset = i * IMU_SAMPLE_BYTES + axis * 2U;
            uint16_t value = (uint16_t)(((uint16_t)raw[offset] << 8) | raw[offset+1U]);
            int32_t signed_value = value <= INT16_MAX ? (int32_t)value : (int32_t)value-65536;
            block->axes[i][axis] = (int16_t)signed_value;
        }
    }
    sensor->next_us += IMU_PKT_SAMPLES * SAMPLE_US;
    sensor->first = false;
    sensor->gap = false;
    sensor->stats.samples += IMU_PKT_SAMPLES;
    sensor->rate_samples += IMU_PKT_SAMPLES;
    const uint64_t rate_elapsed = now_us-sensor->rate_start_us;
    if (rate_elapsed >= 1000000U) {
        uint64_t rate = (uint64_t)sensor->rate_samples * 10000000U / rate_elapsed;
        sensor->stats.rate_x10 = (uint16_t)(rate > UINT16_MAX ? UINT16_MAX : rate);
        sensor->rate_start_us = now_us;
        sensor->rate_samples = 0;
    }
    return MPU_OK;
}
