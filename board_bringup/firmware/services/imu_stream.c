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
#include "temp_capture.h"
#include "current_capture.h"
static bool cur_usb_gap;
static uint16_t temp_sequence;
static bool temp_usb_gap;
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
    "# columns: t_us,ax,ay,az,gx,gy,gz (raw counts). Commands: S start, X stop, T text, B binary, P status, Z zero current\n";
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
    current_snapshot_t current=current_capture_snapshot();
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
        char text[448];
        int length=snprintf(text,sizeof(text),
            "# STAT samples=%" PRIu32 " rate=%u.%uHz overflow=%" PRIu32
            " uart_drop=%" PRIu32 " sync_err=%" PRIu32 " who=0x%02x mic_pkts=%" PRIu32 " mic_drop=%" PRIu32 " mic_rms=%u mic_peak=%u mic_live=%u cur=%.3fA out=%umV zero=%.0fmV rig=%s\n",
            stats->samples,(unsigned)(rate/10U),(unsigned)(rate%10U),
            stats->overflows,uart_drops,stats->sync_errors,(unsigned)stats->who_am_i,
            mic_capture_packets(),mic_capture_drops(),
            mic_sample_count != 0U ? (unsigned)(sqrt((double)mic_square_sum/(double)mic_sample_count)+0.5) : 0U,
            (unsigned)mic_peak,mic_capture_live() ? 1U : 0U,(double)current.ma/1000.0,(unsigned)current.out_mv,
            (double)current.zero_mv,current.off ? "off" : "on");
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
/* Current worker owns ADC and calibration; stream owns all USB/BLE writes. */
static void output_current(void)
{
    current_zero_result_t result;
    if (!binary_mode && current_capture_zero_result(&result)) {
        char text[192];int length;
        if (result.saved) {
            length=snprintf(text,sizeof(text),"# current zero set to %.1f mV and saved\n",(double)result.mv);
        } else if (result.accepted) {
            length=snprintf(text,sizeof(text),"# ERROR: current zero save failed; previous zero retained\n");
        } else {
            length=snprintf(text,sizeof(text),"# zero refused: OUT = %.0f mV (expect ~2500 with the rig on and the motor unplugged)\n",(double)result.mv);
        }
        if ((length > 0) && ((size_t)length < sizeof(text))) { (void)send_record(text,(size_t)length); }
    }
    current_block_t block;
    for (unsigned i=0;(i<APP_CUR_QUEUE) && current_capture_pop(&block);++i) {
        if (!wanted) { cur_usb_gap=true;continue; }
        uint8_t frame[64];
        frame_header(frame,PKT_CUR,block.flags,block.seq,block.t_us,APP_CUR_SAMPLES);
        put16(frame+12,block.out_mv);
        for (size_t sample=0;sample<APP_CUR_SAMPLES;++sample) { put16(frame+14U+sample*2U,(uint16_t)block.ma[sample]); }
        (void)imu_ble_submit(frame+2,62U);
        if (binary_mode) {
            frame[3]=(uint8_t)(block.flags | (cur_usb_gap ? FLAG_GAP : 0));
            if (imu_platform_send(frame,sizeof(frame))) { cur_usb_gap=false; }
            else { ++uart_drops;cur_usb_gap=true; }
        } else { cur_usb_gap=true; }
    }
}
/* I2C is exclusively owned here, including die-temperature reads. */
static void output_temperature(void)
{
    temp_reading_t reading;
    if (!temp_capture_pop(&reading)) { return; }
    uint16_t sequence=temp_sequence++;
    if (!wanted) { temp_usb_gap=true; return; }
    uint8_t bytes[2];
    int16_t die=TEMP_INVALID;
    if (io.read(0x41,bytes,sizeof(bytes))) {
        uint16_t value=(uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
        die=(int16_t)(value <= INT16_MAX ? (int32_t)value : (int32_t)value-65536);
    }
    uint8_t flags=(uint8_t)(reading.flags | (die == TEMP_INVALID ? FLAG_FAULT : 0));
    uint8_t frame[16];
    frame_header(frame,PKT_TEMP,flags,sequence,reading.t_us,2U);
    put16(frame+12,(uint16_t)reading.raw); put16(frame+14,(uint16_t)die);
    (void)imu_ble_submit(frame+2,14U);
    bool sent=false;
    if (binary_mode) {
        frame[3]=(uint8_t)(flags | (temp_usb_gap ? FLAG_GAP : 0));
        sent=imu_platform_send(frame,sizeof(frame));
    } else {
        char text[160];
        double die_c=die == TEMP_INVALID ? 0.0 : (double)die/340.0+36.53;
        int length;
        if (reading.raw == TEMP_INVALID) {
            length=snprintf(text,sizeof(text),
                "# TEMP probe=INVALID (no probe or CRC error, errors=%" PRIu32 ") mpu_die=%.1fC\n",reading.errors,die_c);
        } else {
            length=snprintf(text,sizeof(text),"# TEMP probe=%.2fC mpu_die=%.1fC\n",(double)reading.raw/16.0,die_c);
        }
        if ((length > 0) && ((size_t)length < sizeof(text))) { sent=imu_platform_send(text,(size_t)length); }
    }
    if (!sent) { ++uart_drops; temp_usb_gap=true; }
    else if (binary_mode) { temp_usb_gap=false; }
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
        case 'Z': current_capture_zero(); break;
        case '?':
            /* Explicit header request is textual even while in binary mode. */
            (void)send_record(header,sizeof(header)-1U); break;
        default: break;
        }
    }
}
/* MPU reset delays yield while other stream queues continue to drain. No I2C reentry. */
static void initialization_delay(uint32_t ms)
{
    const uint64_t start=io.now_us();
    while ((io.now_us()-start) < (uint64_t)ms*1000U) {
        output_current();
        drain_mic();
        io.yield_tick();
    }
}
/* Portable policy loop; platform callbacks supply all time and I/O. */
static void run_stream(void)
{
    io=imu_platform_io();
    (void)send_record(header,sizeof(header)-1U);
    const bool temperature_started=temp_capture_start();
    const char *temperature_message=temperature_started ?
        "# temp: DS18B20 on 1-Wire, GPIO9, 1 Hz\n" :
        "# ERROR: temperature task failed to start\n";
    (void)send_record(temperature_message,strlen(temperature_message));
    const bool mic_started=mic_capture_start();
    const char *mic_message=mic_started ?
        "# mic: ICS-43434 32 kHz -> 16 kHz, left slot, SCK=16 WS=18 SD=17\n" :
        "# ERROR: I2S mic init failed\n";
    (void)send_record(mic_message,strlen(mic_message));
    const bool ble_started=imu_ble_start();
    const bool current_started=current_capture_start();
    char current_message[128];
    int current_length=snprintf(current_message,sizeof(current_message),current_started ?
        "# current: ACS712-05B on GPIO10, zero %.0f mV\n" :
        "# ERROR: calibrated current ADC unavailable (zero %.0f mV)\n",
        (double)current_capture_snapshot().zero_mv);
    if ((current_length > 0) && ((size_t)current_length < sizeof(current_message))) { (void)send_record(current_message,(size_t)current_length); }
    bool ble_announced=false;
    if (!ble_started) {
        static const char error[]="# BLE initialization failed; USB continues\n";
        (void)send_record(error,sizeof(error)-1U);
    }
    uint64_t retry_us=0;
    uint64_t status_us=io.now_us();
    bool attempted=false;
    unsigned boot_attempts=0;
    bool was_missing=false;
    bool zero_warned=false,seen_live=false;
    for (;;) {
        if (!ble_announced && imu_ble_advertised()) {
            static const char message[]="# BLE advertising as MECG-IMU\n";
            if (!binary_mode) { ble_announced=send_record(message,sizeof(message)-1U); }
        }
        bool live=mic_capture_live();
        if (live) { seen_live=true; }
        if (!binary_mode && mic_started) {
            const char *notice=NULL;
            if (!live && !zero_warned && mic_capture_zero_window()) {
                if (io.now_us() >= (uint64_t)(MIC_SETTLE_MS+1000U)*1000U) {
                    notice="# mic sends only zeros: sound features off (check the mic module)\n";zero_warned=true;
                }
            } else if (live && zero_warned && seen_live) {
                notice="# mic is sending sound again (relearn if this happens after learning)\n";zero_warned=false;
            }
            if (notice != NULL) { (void)send_record(notice,strlen(notice)); }
        }
        commands();
        output_current();
        output_temperature();
        drain_mic();
        uint64_t now=io.now_us();
        if (!ready && (!attempted || ((now-retry_us) >= (boot_attempts < 3U ? 50000ULL : APP_RETRY_US)))) {
            attempted=true;
            retry_us=now;
            mpu_stats_t previous= sensor.stats;
            if (boot_attempts < 3U) { ++boot_attempts; }
            mpu_io_t initialization_io=io;
            initialization_io.delay_ms=initialization_delay;
            ready=imu_platform_recover() && mpu_begin(&sensor,&initialization_io);
            retry_us=io.now_us();
            if (ready) {
                boot_attempts=3U;
                if (was_missing && !binary_mode) {
                    static const char again[]="# MPU-6050 found again\n";
                    (void)send_record(again,sizeof(again)-1U);
                }
                was_missing=false;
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
                was_missing=true;
                sensor.stats.samples=previous.samples;
                sensor.stats.overflows=previous.overflows;
                sensor.stats.sync_errors=previous.sync_errors;
                if (!binary_mode) {
                static const char error[]="# ERROR: MPU-6050 not found on I2C (check SDA/SCL, 3V3, GND, address 0x68). Retrying every 5 s.\n";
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
                ready=false; was_missing=true; output_gap=true;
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
