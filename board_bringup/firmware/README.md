# machine_ecg — six-axis IMU and I2S microphone

ESP32-S3 N4,4MB flash, no PSRAM. USB Serial/JTAG console/data. GPIO0/21 remain untouched; wired MPU INT15 remains unused. No temperature or current subsystem.

## Streams
- MPU-6050: SDA14/SCL13, address0x68,1000Hz,18-sample FIFO blocks. USB CSV/binary and S/X/T/B/P/? commands preserved. USB binary IMU remains228 bytes; binary STATUS remains32 bytes.
- BLE name MECG-IMU, service6e400001-b5a3-f393-e0a9-e50e24dcca9e. IMU NOTIFY characteristic6e400002-b5a3-f393-e0a9-e50e24dcca9e now sends226 bytes: type1,flags,seq u16,t0_us u32,n u16=18,18×six int16 axes. All multibyte fields LE; MTU>=229. Shares USB IMU sequence per acquired block.
- ICS-43434: SCK16/WS18/SD17, L/R grounded,16kHz Philips32-bit mono LEFT,no MCLK. Core0 priority10 capture drains250ms settling then queues112-sample packets without waiting into48 entries. Upper16 slot bits become signed PCM. Timestamps use64-bit frame arithmetic and serialize low32 bits. First/short-read/queue-drop discontinuities mark GAP. Short reads advance the consumed-frame timeline without padding.
- mic_pkts counts successfully queued packets; mic_drop counts queue-full rejections; sum is complete captured packets. Mic sequence advances for every complete packet, including queue rejection.
- Microphone NOTIFY characteristic6e400003-b5a3-f393-e0a9-e50e24dcca9e:234-byte type2 packet,112 int16 samples,MTU>=237. USB binary adds A5 5A for236 bytes. Own mic sequence. Text mode emits no mic samples; text STAT appends mic_pkts,mic_drop,mic_rms,mic_peak. RMS/peak cover drained samples since previous text STAT attempt; reset afterward. Binary STATUS unchanged.

Capture never calls BLE/USB. The stream task drains the microphone queue each loop, discards output while stopped, and uses zero-wait transport admission. USB microphone drop leaves pending mic GAP and increments uart_drop; BLE drops do not alter USB counters. BLE CCCDs are independent, with stale-queue epochs. Preferred MTU247. Notifications are unpaired/unencrypted telemetry; nearby clients can subscribe. Successful NimBLE submissions are counted internally, not delivery acknowledgments. Shared BLE queue may drop under load; sustained fairness/throughput is unvalidated.

## Modules
`configs/` holds values; `bsp/` declarative wiring. `drivers/mpu6050/` owns portable register/FIFO logic. `interfaces/mic_capture.h` exposes queue snapshots. `platforms/esp32/mic_capture.c` owns I2S, DMA and task; `imu_ble.c` owns NimBLE and bounded handoff; `imu_platform.c` owns I2C/USB/time. `services/` owns packet encoding, commands and output. `app/` starts the service. Startup resource allocations remain owned for application lifetime; capture has no per-packet heap allocation.

## Dashboard
Open `tools/dashboard.html` using supported Chrome/Edge Web Bluetooth on HTTPS or localhost. One self-contained file, no external dependencies. Subscribes only to IMU. Six auto-ranging plots in paired accel/gyro rows;8192LSB/g and65.5LSB/(deg/s);10s ring buffer;2/5/10s windows; sequence-gap loss, magnitude and reception rate.

## Validation
Target build passed. Focused actual-source C/UBSan checks passed226-byte encoder bounds, signed extrema, gyro fields and LE layout. Node fixtures executing the dashboard script passed six-axis scaling, sequence/timestamp rollover, packet loss and restart. Microphone capture/queue/timestamps, RMS/peak, USB regression and dual-BLE behavior have not been host-tested. Real hardware/browser acceptance is pending: microphone clock/slot/sound,16kHz timing, queue/drop recovery, dual-stream BLE throughput and IMU980–1020Hz with overflow0. No flashing, commit or push performed. Use the IDE build action for ESP32-S3; flash only when requested.
