# machine_health — Step10

Raw USB frames, single-character commands, raw BLE GATT implementation and dashboard are retired. BLE is not started; status reports ble0. Sensor drivers/capture retained. App starts machine-health controller through the existing startup seam.

## Ownership
- `services/health_window.c`: portable feature/detector evaluation, temperature fallbacks, baseline-save callback and JAM tick policy.
- `services/imu_stream.c`: machine-health orchestration (legacy filename), halfway audio collector, current window, serial line parsing, readable/CSV output.
- `platforms/esp32/health_port.c`: separate core1 MPU owner, accelerometer ring snapshots, die-temperature read, baseline NVS and independent LED worker. Features run outside acquisition.
- Existing microphone, probe and current workers retain hardware ownership. Mic handoff preserves decimated24-bit counts. Current emits individual float-amp samples every20ms rather than transport aggregation.

## Hardware
GPIO13/14 I2C100kHz with recovery, MPU accelerometer-only FIFO6B/sample, max30B bursts.20 consecutive FIFO-count failures declare missing; successful count resets counter. Continuous count0>500ms triggers reinit. Missing retry5s. Ring occupancy invalidated on recovery. Gyro is no longer collected. Mic32kHz Philips32-bit LEFT decimated to16kHz, GPIO16/18/17 and SD pull-down; DS18B20 GPIO9 external pull-up; ACS712 calibrated ADC GPIO10, rig5V/IP- orientation and persisted mh/acs0. LED GPIO21 active-high. No other pins enabled.

## Windows and persistence
10s windows, latest2048 XYZ frames oldest-first; microphone queue purged at5s and8192 newer int32 samples captured; up to600 individual current samples. Invalid/missing audio uses-150dB and zero centroid. Probe caches latest valid sample (no expiry); die NaN on read failure; motor fallback probe/die/25C. Missing current gives no samples; rig-off samples0A. Baseline keys mh/nf=19,m,s; validated through detector import. Learning completion saves once; success printed only after commit. Relearn resets detector/JAM while preserving window numbering,CSV selection and acs0; clear commit failure is explicit.

Commands are trimmed newline/CR lines: learn,zero,status,csv. Overlong commands discarded. CSV header matches19features and18z-scores (rotation omitted), with win/state/health/top/hint/ttl and OUT/flags. Diagnostics use #. No raw sample or binary output. USB zero-wait writes may drop complete records if host is slow/disconnected; no retry guarantee. Acquisition and LED do not wait for USB.

Live500ms values computed from latest500 vibration frames, current snapshot and last valid probe. JAM independent of detector: four high ticks raise, four low clear; baseline current median selects1.8x vs0.6A. LED priorities JAM62ms toggle,ALERT125ms,DRIFT double blip,LEARNING500ms,IDLE off,OK80ms/2s. LED scheduling uses RTOS tick resolution; exact62ms edge timing is not established.

## Software evidence
Actual health_window production code passed host sanitizer test:60 synthetic healthy windows all LEARNING, baseline save callback once,61st OK,zero-audio features-150,four-high/four-low JAM. Existing detector regression suite passed. ESP32-S3 build passed. Linked DRAM budget222192/341760B used before final minor code-only changes; dynamic queues/task stacks still need runtime heap observation. No flash/commit/push.

## Pending acceptance and limitations
No board observation. Need all-sensor cadence,MPU failure/recovery,flash-stall capture loss,LED timing,baseline power-cycle/calibration persistence,CSV/command regression and USB disconnect tests. Numerical workspace is static and externally serialized. MPU snapshots use bounded mutex copy. Current worker read failures currently map to rig-off0A while initialized availability remains true. Current samples queued during analysis can enter the next window; strict timestamp partitioning remains to be completed. Window cadence currently restarts after analysis rather than maintaining an absolute10s epoch, so analysis duration adds to period. Live values are computed internally only (BLE returns in Step11). Boot MPU summary may initially report MISSING before asynchronous init completes; later found-again notice reports availability. Health UART diagnostics from MPU worker and controller share USB driver; exact textual interleaving under contention is not host-tested. These are implementation gaps, not hardware-verified behavior or release qualification.
