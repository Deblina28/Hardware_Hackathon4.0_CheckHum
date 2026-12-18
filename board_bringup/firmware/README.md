# machine_ecg IMU — USB and BLE

MPU-6050 acquisition remains in the core-1 task: 1000 Hz configured, 18-sample FIFO blocks, forward timestamps, ±4 g and ±500 dps. USB CSV/binary output, S/X/T/B/P/? commands and STATUS layouts remain as Step 1. USB binary IMU sequence now advances once per acquired block even while text mode is selected so USB and BLE identify the same block. USB STATUS sequence remains independent. No mic, temperature, current, LED or button initialization is added.

## Wiring and layers
Team53 source schematic: SDA14, SCL13, AD0 grounded (0x68), INT15 wired but unused. GY-521 needs 3.3 V, ground and suitable external I2C pull-ups at 400 kHz. GPIO0/21 untouched; active-high LED fact retained. 4 MB flash, no PSRAM, USB Serial/JTAG console/data on native USB.

- `configs/app_config.h`: wiring and application constants.
- `bsp/board.h`: declarative board facts.
- `drivers/mpu6050`: portable register/FIFO driver, unchanged.
- `services/imu_stream.c`: USB and BLE block fan-out; commands/retry/status.
- `services/imu_ble_packet.c`: portable exact BLE packet encoder.
- `interfaces/imu_ble.h`: optional BLE transport seam.
- `platforms/esp32/imu_ble.c`: NimBLE lifecycle, GATT, advertising, subscription/MTU gating and bounded four-block zero-wait handoff. Only the BLE worker interacts with host notification locks; acquisition never waits for BLE. Queue-full or host resource errors drop BLE only. Epoch tagging discards stale queued packets across disconnect/subscription changes.

## BLE protocol
Name MECG-IMU; service `6e400001-b5a3-f393-e0a9-e50e24dcca9e`; NOTIFY-only characteristic `6e400002-b5a3-f393-e0a9-e50e24dcca9e` with automatic CCCD. Service UUID is in advertising, complete name in scan response. Advertising restarts after disconnect. Preferred MTU247 is requested on connect; packets require negotiated MTU>=121. One connection, no pairing/encryption: nearby clients can subscribe to telemetry.

118-byte LE packet: type u8=1, flags u8, shared seq u16, t0_us u32, n u16=18, 18×(ax i16,ay i16,az i16). Scaling 8192 counts/g. Sample timestamps increment1000 us modulo2^32. BLE flags use acquisition FIRST/GAP, not USB transport-drop flags; missed BLE packets are detected through sequence gaps. No BLE drops increment USB uart_drops. Successful notification submissions are counted atomically by `imu_ble_sent()` (debugger/API inspection; deliberately not appended to USB STATUS). A successful submission is not proof the browser received it.

At boot the service emits the existing header, starts optional BLE, and prints `# BLE advertising as MECG-IMU` after advertising has actually started. If already switched to USB binary mode, this textual announcement is deferred until text mode to avoid corrupting frames. BLE initialization failure leaves USB acquisition running; no NVS erase is attempted. SDK/NimBLE resources are allocated at startup and retained for application lifetime. Notification mbufs come from the bounded NimBLE pool and are consumed by notify_custom on success and failure. Optional worker owns a 4096-byte stack and four 118-byte queued records plus epoch fields; no unbounded application backlog.

## Dashboard
Open `tools/dashboard.html` in Web-Bluetooth-capable Chrome/Edge on HTTPS or localhost. If local-file access is disallowed, serve the firmware/tools directory from a localhost static web server. Click Connect and select MECG-IMU; Disconnect releases the GATT connection. No external scripts or libraries. Some desktop/mobile platforms do not support Web Bluetooth even in Chrome.

Dashboard validates type, exact length and n; interprets signed LE accelerometer axes; stores10000 samples; displays g and magnitude, reception sample rate, lost/expected packets. Sequence gaps wrap at65536; FIRST starts a new plot timeline without counting stopped time as lost packets; t0 wraps at2^32. Duplicate/backward packets are ignored. Plot windows2/5/10s, range auto/±1/±2/±4g, labelled grid; requestAnimationFrame rendering. Received rate measures samples arriving per wall-clock second, not a sensor sample-rate guarantee. Ring-buffer overwrite bounds memory. Reconnect clears previous-session capture state.

## Validation
Build-only requested. No flashing, commit, push or Git configuration changes. Hardware/browser acceptance remains pending: verify BLE discovery and MTU, subscribe/unsubscribe/reconnect, USB regression under both output modes, gyro preservation on USB, BLE scaling on flat board, sequence agreement, sensor rate980–1020Hz with overflow0, congestion without acquisition stalls, and browser plotting/loss metrics.

Software checks and exact execution results are reported in the coding run. A compiler success does not establish radio throughput or physical sensor correctness. Browser transport behavior requires a real supported browser and device. Use Artifacts → Unit Tests for expanded host regression tests.
