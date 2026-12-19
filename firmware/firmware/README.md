# CheckHum raw sensor firmware

Streams raw MPU-6050 IMU data (1 kHz, six axes), microphone audio (16 kHz), and DS18B20 plus MPU die temperature (1 Hz) over USB Serial/JTAG and Bluetooth LE. There is no on-board classification or current sensing.

Recording and the chipped/healthy model run on the laptop. See [`tools/dashboard_record.html`](../../tools/dashboard_record.html) and [`tools/gear_model.py`](../../tools/gear_model.py) at the repository root.

## Pin map

| Signal | ESP32-S3 GPIO |
|---|---:|
| MPU-6050 SDA / SCL | 14 / 13 |
| MPU interrupt (wired, unused) | 15 |
| Microphone SCK / WS / SD | 16 / 18 / 17 |
| DS18B20 data | 9 |
| Native USB D− / D+ | 19 / 20 |

I2C runs at 400 kHz. The IMU uses ±4 g (8192 LSB/g), ±500 dps (65.5 LSB/dps), DLPF 1 and divider 0. The microphone uses 32 kHz I2S, mono LEFT (L/R grounded), then pair averaging to 16 kHz. SD has a pull-down. The DS18B20 requires an external 4.7 kΩ pull-up to 3.3 V.

## Build and flash

Use ESP-IDF **5.5**, target **esp32s3**, 4 MB flash, no PSRAM. From the repository root:

```sh
cd firmware
idf.py set-target esp32s3  # first setup only
idf.py build
idf.py -p <port> flash
```

Outputs are `build/checkhum.bin` and `build/checkhum.elf`.

## USB modes and commands

Set `APP_USB_STREAM` in `firmware/configs/app_config.h` (relative to the ESP-IDF project):

- **1 (default):** binary recording from boot, no application header. USB output starts after a four-second holdoff. Binary STATUS is sent once a second.
- **0:** starts with a text header and CSV IMU samples. Commands can select binary mode.

Single-character commands are case-insensitive: **S** start, **X** stop, **T** text, **B** binary, **P** status. Text mode also reports temperature and statistics. ROM/SDK startup text may precede frames, so receivers search for the frame magic.

## Binary frames

All multibyte fields are little-endian:

`A5 5A | type u8 | flags u8 | seq u16 | t0_us u32 | n u16 | payload`

| Type | n | Payload | Total bytes |
|---|---:|---|---:|
| IMU (1) | 18 | 18 × `ax ay az gx gy gz`, each int16 | 228 |
| MIC (2) | 112 | 112 × int16 at 16 kHz | 236 |
| TEMP (4) | 2 | Probe int16 in 1/16 °C, then MPU die raw int16 | 16 |
| STATUS (6) | 1 | Four u32 counters: samples, overflows, USB drops, sync errors; rate × 10 u16; WHO_AM_I u8; reserved zero u8 | 32 |

Temperature `0x8000` means invalid. Die temperature is `raw / 340 + 36.53` °C. Sequence numbers and microsecond timestamps wrap naturally. Flags: GAP `0x01`, FIRST `0x02`, FAULT `0x04`. FIFO reads preserve whole six-axis samples; overflow resets the FIFO and marks GAP. USB congestion drops complete frames rather than blocking acquisition.

## Bluetooth LE

Name: **MECG-IMU**. UUID suffix: `-b5a3-f393-e0a9-e50e24dcca9e`.

| UUID prefix | Purpose |
|---|---|
| `6e400001` | Primary service |
| `6e400002` | IMU notifications, 226 bytes |
| `6e400003` | Microphone notifications, 234 bytes |
| `6e400004` | Temperature notifications, 14 bytes |

BLE uses the same fields and payload as USB without the two magic bytes. Preferred MTU is 247; IMU/mic require MTU ≥ 229/237. Buffer-full notifications get up to 12 total attempts in a separate worker; retries and final drops are counted. Connection tuning is best-effort. Telemetry is unencrypted.

## Validation

`tests/unit/test_raw.c` tests the production encoders, mixed-stream parsing, FIFO alignment and microphone decimation on a PC. Build with C11, the configs/services/drivers include paths, `raw_frame.c`, `mpu6050.c`, `mic_decimate.c`, and libm. Run with AddressSanitizer/UBSan. The mixed stream is also checked against the laptop recorder's actual `feed()` parser. Target validation builds both USB modes; hardware throughput and radio behavior require a connected board.
