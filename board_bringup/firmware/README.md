# machine_ecg — IMU, microphone and temperature

## Step 5: temperature
DS18B20 GPIO9 uses PCB R1 external 4.7k pull-up, input/open-drain output and no internal pulls. `drivers/ds18b20/` owns portable reflected Dallas CRC8/decoding; `platforms/esp32/temp_capture.c` owns bit-banged slots, core1 priority2 task and a one-entry overwrite mailbox. Slots are protected by a critical section; reset holds it for960us. Conversion waits800ms outside critical sections; task cadence1000ms using vTaskDelayUntil. This interrupt latency and interaction with other streams still require hardware validation. Task/queue resources are allocated once and retained. Stream consumes latest result without waiting; overwritten older readings are not replayed.

Startup attempts skip-ROM/write-scratchpad 7f/7f/7f once. Presence, released-line, GPIO, CRC or85C power-on failures publish INVALID/FAULT and increment errors. Startup scratchpad-configuration failure invalidates the first cycle; later successful conversions may recover (default DS18B20 resolution is12-bit). No temperature range rejection is added. TEMP_INVALID is a signed -32768 constant, wire bit pattern0x8000.

Stream task exclusively reads MPU TEMP_OUT0x41/42 through existing I2C callback once per output reading; failure is INVALID. Temperature sequence is independent modulo65536. X consumes/discards temperature; S resumes without stale replay and pending USB GAP. BLE characteristic6e400004-b5a3-f393-e0a9-e50e24dcca9e NOTIFY/CCCD carries14 bytes: type4,flags,seq u16,t0_us u32,n u16=2,probe i16(sixteenths C),die i16(raw). All LE. FAULT if either invalid. USB binary adds A5 5A for16 bytes; USB-drop GAP is temperature-specific and uart_drop increments on rejected output. Binary STATUS, IMU and microphone formats remain unchanged. BLE routing now selects three independent CCCD epochs and lengths; temperature works at default MTU23. No I2C/USB work occurs in probe task.

Text emits probe to2 decimals and die(raw/340+36.53) to1 decimal; invalid probe includes cumulative error count, invalid die prints0.0C per requested contract. Dashboard adds probe/die cards and optional temperature subscription; absent characteristic shows n/a(reflash) while IMU/mic continue. Invalid probe shows no probe, invalid die n/a.

Validation: ESP32-S3 build passed. Actual portable C compiled with strict warnings/UBSan passed known Dallas scratchpad CRC0x1c, CRC-valid85C rejection,23.5C,-10C,corruption and null cases. Actual dashboard JS passed parse, temperature conversion, invalid sentinel and missing-characteristic fixtures. Full USB/BLE regression and physical probe timing/readings remain pending. Build only; no flash, commit or push.

# Previous stream implementation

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
