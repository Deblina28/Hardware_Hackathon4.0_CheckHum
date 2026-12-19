# checkhum raw sensor recorder

Project root `firmware/`; build artifacts `build/checkhum.bin` and `build/checkhum.elf`. ESP32-S3 N4,4MB flash,no PSRAM. This forward change restores the raw-stream architecture from27ab101, then applies Step13 changes. Generated docs were preserved, so they can describe retired code. No on-board classification,health detector,diagnostics,current sensing or root web dashboard remains. Healthy/chipped classification belongs on the laptop.

## Acquisition
MPU6050 SDA14/SCL13,400kHz,address0x68,unused INT15. Six-axis FIFO12B/sample,±4g8192LSB/g,±500dps65.5LSB/dps,DLPF1 bandwidth184Hz,divider0 for1kHz. Bus recovery and retry policy retained. FIFO count>=1008 or overflow interrupt resets timing and flags GAP. Before/after drain overflow checks suppress corrupted blocks; FIFO transactions are whole records,24B maximum under original30B cap. Partial transfers reset FIFO. Signed timeline mismatch tolerance12samples avoids early-read unsigned wrap.

ICS43434 SCK16/WS18/SD17,32kHz32-bit mono LEFT,SD pull-down. Signed24-bit pairs averaged with64-bit math then upper16 retained; packets112samples at16kHz. Odd raw sample carries across reads. DS18B20 GPIO9 external4.7k pull-up;temperature1Hz with CRC and85C rejection. No GPIO10 access/current sensor or zero calibration.

## USB
APP_USB_STREAM defaults1: binary from boot,no application header,USB holdoff4s while capture/BLE continue. S/X/T/B/P remain case-insensitive. T selects text,B binary,S start,X stop,P status; ? explicitly requests header. APP_USB_STREAM0 restores default text header. SDK/ROM boot output can still precede application data; receiver must synchronize A5 5A. USB writes zero-wait whole records,full buffer drops record and flags next IMU/mic/temp as appropriate. Startup intentional skips may increment existing drop counters. Main pass polls IMU timeout0,up to4mic packets,then temperature,yield1tick if no IMU/mic.

LE frame: A5 5A,type u8,flags u8,seq u16,t0_us u32,n u16,payload. IMU1:n18,18x6i16,228B. MIC2:n112,112i16,236B. TEMP4:n2,probe i16(sixteenths C,0x8000invalid),die rawi16,16B. STATUS6:n1,32B frame,payload samples/overflows/uart_drops/sync_errors u32,ratex10u16,who u8,pad0u8. Independent sequences except shared USB/BLE IMU block seq. Time low32bits microseconds,wraps naturally. FIRST after start,GAP discontinuity,FAULT unavailable.

## BLE and dashboard
MECG-IMU service6e400001-b5a3-f393-e0a9-e50e24dcca9e. Notify IMU0002:226B all6axes,MTU>=229;mic0003:234B,MTU>=237;temp0004:14B. Same10B type/flags/seq/time/n header without USB magic. No current characteristic. PreferredMTU247; best-effort251B/2120us length,7.5–15ms interval,latency0,4s supervision,2M PHY. Central can refuse. Bounded transmit worker retries ENOMEM/EAGAIN up to12total attempts,one tick between retries,fresh mbuf each attempt; counters imu_ble_retries/imu_ble_drops available for debugger/API inspection. Other errors stop retries. Open unencrypted telemetry. Dashboard restored at firmware/tools/dashboard.html,Chrome/Edge HTTPS/localhost;IMU6plots,mic waveform/FFT,temp, no current.

## Validation
Persistent test: firmware/tests/unit/test_raw.c, linked with raw_frame.c,mic_decimate.c,mpu6050.c, includes configs/services/drivers/mpu6050,libm. Host strict warnings +ASan/UBSan passed228B framing,endian/signed values,bounds,FIFO217/216 whole-record drains,count/IRQ overflow reset,GAP,early signed sync and odd decimation carry/extrema. Dashboard inline JavaScript parses. Clean ESP32-S3 build produced checkhum artifacts. Hardware timing,actual rate,USB/BLE throughput,retry behavior and loss remain pending. No flash,commit or push.
