/* Single-owner IMU command, encoding and retry policy. */
#include "imu_stream.h"
#include "imu_platform.h"
#include "app_config.h"
#include "imu_ble.h"
#include "imu_ble_packet.h"
#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#include <math.h>
#include "mic_capture.h"
static bool mic_usb_gap=true;
static uint64_t mic_square_sum, mic_sample_count;
static uint32_t mic_peak;
enum { HEADER_BYTES=12, FRAME_BYTES=228, TEXT_BYTES=2048, STATUS_BYTES=20 };
static mpu_t sensor;
static bool binary_mode, ready, wanted=true, output_gap, output_first=true;
static uint16_t imu_seq, status_seq;
static uint32_t uart_drops;
static mpu_io_t io;
static const char header[] =
    "# machine_ecg IMU block. MPU-6050 1000 Hz, accel +-4 g (8192 LSB/g), gyro 65.5 LSB/dps, SDA=14 SCL=13 INT=15\n"
    "# columns: t_us,ax,ay,az,gx,gy,gz (raw counts). Commands: S start, X stop, T text, B binary, P status\n";
/* Explicit byte encoding avoids host alignment and endianness dependencies. */
static void put16(uint8_t *dst, uint16_t value)
{
    dst[0]=(uint8_t)value; dst[1]=(uint8_t)(value >> 8);
}
static void put32(uint8_t *dst, uint32_t value)
{
    put16(dst,(uint16_t)value); put16(dst+2,(uint16_t)(value >> 16));
}
static void frame_header(uint8_t *frame, uint8_t type, uint8_t flags,
                         uint16_t seq, uint32_t time_us, uint16_t count)
{
    frame[0]=0xa5; frame[1]=0x5a; frame[2]=type; frame[3]=flags;
    put16(frame+4,seq); put32(frame+6,time_us); put16(frame+10,count);
}
/* Any rejected complete output record makes the next IMU packet discontinuous. */
static bool send_record(const void *bytes, size_t length)
{
    bool accepted = imu_platform_send(bytes,length);
    if (!accepted) { ++uart_drops; output_gap=true; }
    return accepted;
}
static void status_now(void)
{
    const mpu_stats_t *stats=&sensor.stats;
    uint16_t rate = sensor.running ? stats->rate_x10 : 0U;
    if (binary_mode) {
        uint8_t frame[HEADER_BYTES+STATUS_BYTES]={0};
        frame_header(frame,PKT_STATUS,ready ? 0U : FLAG_FAULT,status_seq++,
                     (uint32_t)io.now_us(),1U);
        put32(frame+12,stats->samples); put32(frame+16,stats->overflows);
        put32(frame+20,uart_drops); put32(frame+24,stats->sync_errors);
        put16(frame+28,rate); frame[30]=stats->who_am_i;
        (void)send_record(frame,sizeof(frame));
    } else {
        char text[320];
        int length=snprintf(text,sizeof(text),
            "# STAT samples=%" PRIu32 " rate=%u.%uHz overflow=%" PRIu32
            " uart_drop=%" PRIu32 " sync_err=%" PRIu32 " who=0x%02x mic_pkts=%" PRIu32 " mic_drop=%" PRIu32 " mic_rms=%u mic_peak=%u\n",
            stats->samples,(unsigned)(rate/10U),(unsigned)(rate%10U),
            stats->overflows,uart_drops,stats->sync_errors,(unsigned)stats->who_am_i,
            mic_capture_packets(),mic_capture_drops(),
            mic_sample_count != 0U ? (unsigned)(sqrt((double)mic_square_sum/(double)mic_sample_count)+0.5) : 0U,
            (unsigned)mic_peak);
        mic_square_sum=0; mic_sample_count=0; mic_peak=0;
        if ((length > 0) && ((size_t)length < sizeof(text))) {
            (void)send_record(text,(size_t)length);
        }
    }
}
/* Drain a bounded snapshot so new capture cannot starve IMU processing. */
static void drain_mic(void)
{
    mic_packet_t packet;
    for (unsigned queued=0; (queued < APP_MIC_QUEUE_PACKETS) && mic_capture_pop(&packet); ++queued) {
        for (size_t i=0; i < MIC_PKT_SAMPLES; ++i) {
            int32_t sample=packet.samples[i];
            uint32_t magnitude=(uint32_t)(sample < 0 ? -sample : sample);
            if (mic_square_sum > UINT64_MAX-1073741824ULL) {
                mic_square_sum/=2U; mic_sample_count/=2U;
            }
            mic_square_sum+=(uint64_t)magnitude*magnitude; ++mic_sample_count;
            if (magnitude > mic_peak) { mic_peak=magnitude; }
        }
        if (!wanted) { mic_usb_gap=true; continue; }
        uint8_t frame[12U+MIC_PKT_SAMPLES*2U];
        frame_header(frame,PKT_MIC,packet.flags,packet.seq,packet.t0_us,MIC_PKT_SAMPLES);
        for (size_t i=0; i < MIC_PKT_SAMPLES; ++i) { put16(frame+12U+i*2U,(uint16_t)packet.samples[i]); }
        (void)imu_ble_submit(frame+2U,sizeof(frame)-2U);
        if (binary_mode) {
            frame[3]=(uint8_t)(packet.flags | (mic_usb_gap ? FLAG_GAP : 0));
            if (imu_platform_send(frame,sizeof(frame))) { mic_usb_gap=false; }
            else { ++uart_drops; mic_usb_gap=true; }
        } else { mic_usb_gap=true; }
    }
}
/* Entire 18-sample CSV block is admitted or rejected, never individual lines. */
static void output_block(const mpu_block_t *block)
{
    uint8_t flags=(uint8_t)(block->flags | (output_gap ? FLAG_GAP : 0) |
                            (output_first ? FLAG_FIRST : 0));
    const uint16_t sequence=imu_seq++;
    uint8_t ble_packet[APP_BLE_PACKET_BYTES];
    size_t ble_length=imu_ble_encode(ble_packet,sizeof(ble_packet),block,sequence,block->flags);
    if (ble_length != 0U) { (void)imu_ble_submit(ble_packet,ble_length); }
    bool accepted=false;
    if (binary_mode) {
        uint8_t frame[FRAME_BYTES];
        frame_header(frame,PKT_IMU,flags,sequence,block->t0_us,IMU_PKT_SAMPLES);
        for (size_t i=0; i < IMU_PKT_SAMPLES; ++i) {
            for (size_t axis=0; axis < 6U; ++axis) {
                put16(frame+HEADER_BYTES+i*IMU_SAMPLE_BYTES+axis*2U,
                      (uint16_t)block->axes[i][axis]);
            }
        }
        accepted=send_record(frame,sizeof(frame));
    } else {
        char text[TEXT_BYTES];
        size_t used=0;
        for (size_t i=0; i < IMU_PKT_SAMPLES; ++i) {
            uint32_t timestamp=block->t0_us+(uint32_t)i*1000U;
            int length=snprintf(text+used,sizeof(text)-used,
                "%" PRIu32 ",%d,%d,%d,%d,%d,%d\n",timestamp,
                (int)block->axes[i][0],(int)block->axes[i][1],(int)block->axes[i][2],
                (int)block->axes[i][3],(int)block->axes[i][4],(int)block->axes[i][5]);
            if ((length <= 0) || ((size_t)length >= sizeof(text)-used)) {
                ++uart_drops; output_gap=true; return;
            }
            used+=(size_t)length;
        }
        accepted=send_record(text,used);
    }
    if (accepted) { output_gap=false; output_first=false; }
}
/* Repeated S/X are idempotent; failed bus operations enter reconnect state. */
static void commands(void)
{
    char command;
    for (unsigned i=0; (i < APP_USB_RX_BYTES) && imu_platform_command(&command); ++i) {
        if ((command >= 'a') && (command <= 'z')) { command=(char)(command-'a'+'A'); }
        switch (command) {
        case 'S':
            wanted=true;
            if (ready && !sensor.running) {
                ready=mpu_start(&sensor); output_first=true;
            }
            break;
        case 'X':
            wanted=false;
            if (ready && sensor.running) { ready=mpu_stop(&sensor); }
            break;
        case 'T': binary_mode=false; break;
        case 'B': binary_mode=true; output_gap=true; break;
        case 'P': status_now(); break;
        case '?':
            /* Explicit header request is textual even while in binary mode. */
            (void)send_record(header,sizeof(header)-1U); break;
        default: break;
        }
    }
}
/* Portable policy loop; platform callbacks supply all time and I/O. */
static void run_stream(void)
{
    io=imu_platform_io();
    (void)send_record(header,sizeof(header)-1U);
    const bool mic_started=mic_capture_start();
    const char *mic_message=mic_started ?
        "# mic: ICS-43434 16 kHz left slot, SCK=16 WS=18 SD=17\n" :
        "# ERROR: I2S mic init failed\n";
    (void)send_record(mic_message,strlen(mic_message));
    const bool ble_started=imu_ble_start();
    bool ble_announced=false;
    if (!ble_started) {
        static const char error[]="# BLE initialization failed; USB continues\n";
        (void)send_record(error,sizeof(error)-1U);
    }
    uint64_t retry_us=0;
    uint64_t status_us=io.now_us();
    bool attempted=false;
    for (;;) {
        if (!ble_announced && imu_ble_advertised()) {
            static const char message[]="# BLE advertising as MECG-IMU\n";
            if (!binary_mode) { ble_announced=send_record(message,sizeof(message)-1U); }
        }
        commands();
        drain_mic();
        uint64_t now=io.now_us();
        if (!ready && (!attempted || ((now-retry_us) >= APP_RETRY_US))) {
            attempted=true;
            retry_us=now;
            mpu_stats_t previous= sensor.stats;
            ready=mpu_begin(&sensor,&io);
            if (ready) {
                /* Counters remain session-cumulative across sensor reconnection. */
                sensor.stats.samples=previous.samples;
                sensor.stats.overflows=previous.overflows;
                sensor.stats.sync_errors=previous.sync_errors;
                if (!binary_mode) {
                    char found[112];
                    int length=snprintf(found,sizeof(found),
                        "# MPU-6050 found, WHO_AM_I=0x%02x (0x68 expected on a genuine part)\n",
                        (unsigned)sensor.stats.who_am_i);
                    if ((length > 0) && ((size_t)length < sizeof(found))) {
                        (void)send_record(found,(size_t)length);
                    }
                }
                if (wanted) { ready=mpu_start(&sensor); output_first=true; }
            } else {
                sensor.stats.samples=previous.samples;
                sensor.stats.overflows=previous.overflows;
                sensor.stats.sync_errors=previous.sync_errors;
                if (!binary_mode) {
                static const char error[]="# ERROR: MPU-6050 not found on I2C (check SDA/SCL, 3V3, GND, address 0x68). Retrying every 2 s.\n";
                    (void)send_record(error,sizeof(error)-1U);
                }
            }
        }
        if (ready && sensor.running) {
            mpu_block_t block;
            mpu_result_t result=mpu_read_block(&sensor,&block,APP_READ_TIMEOUT_MS);
            if (result == MPU_OK) { output_block(&block); }
            else if (result != MPU_TIMEOUT) {
                (void)mpu_stop(&sensor);
                ready=false; output_gap=true;
                retry_us=io.now_us();
            }
        } else { io.yield_tick(); }
        drain_mic();
        now=io.now_us();
        if ((now-status_us) >= APP_STATUS_US) {
            status_us=now; status_now();
        }
    }
}
bool imu_stream_start(void) { return imu_platform_launch(run_stream); }
