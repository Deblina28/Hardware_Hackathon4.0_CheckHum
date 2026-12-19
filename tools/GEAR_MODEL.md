# Gear model: chipped vs healthy

Team 53, PCB Cupid Hardware Hackathon 4.0. Written 19 Dec 2026 on branch `chipXhealthy`.
Files: `gear_model.py` (features, training, server), `gear_model.npz` (trained model), `dashboard_record.html` (recorder and Live prediction tab).

## 1. What we are trying to do

machine_ecg (CheckHum) is a clip-on device that listens to a machine the way an ECG listens to a heart. The device has an MPU-6050 (accel and gyro), an ICS-43434 microphone and temperature probes, all on an ESP32-S3 Glyph. It streams over USB.

The demo machine is a BO-motor gearbox rig. The question for the model is one binary decision:

**Is the gear in the box chipped or healthy?**

A chipped tooth makes a small impact once per turn of that gear. That impact shows up as extra vibration energy at the shaft rate and its harmonics, as short bursts in the mic's high-frequency envelope, and as a change in the vibration spectrum. The model learns these patterns from labelled recordings. Short windows go in, a probability of "chipped" comes out.

The final goal is to classify the gear **irrespective of the load** on the motor and of the environment around it, so a wrong call is caused by a broken gear and not by how the rig was loaded or where it sat.

## 2. Data

Recorder: `dashboard_record.html` (Web Serial, Chrome or Edge). Each take is one `.npz` file of about 60 s.

- IMU: 1 kHz, 6 axes (ax ay az gx gy gz), 18 samples per packet. Accel is +/-4 g, gyro +/-500 dps.
- Mic: 16 kHz, 112 samples per packet.
- Temperature: 1 Hz (DS18B20 and MPU die).
- Stored per take: `imu`, `imu_t0`, `imu_seq`, `imu_flags`, `mic`, `mic_*`, `temp`, `label`, `load`, `env`, `note`, `wall_time`, `fs_imu`, `fs_mic`.
- File name: `<label>_<load>_<env>_<YYYYMMDD_HHMMSS>.npz`. The first dataset has no load or env in the name or file. Treat it as `none` load, `bucket` environment.

**Dataset 1 (already trained on):** 5 healthy and 6 chipped takes, no load, gearbox inside a bucket, 531 two-second windows.

**Dataset 2 (being collected):** loads 1, 2 and 3, plus no-load ambient. For each of healthy and chipped: 5 takes per load in an open (ambient noise) setup and 5 takes per load inside the bucket. The recorder's progress grid tracks this.

### Known problems in the raw data, handled in code

- **IMU channel rotation.** In some takes the 6-channel stream is shifted by 1 or 2 positions (looks like FIFO misalignment in the firmware, not yet fixed at the source). `rotate_fix` finds the channel that carries gravity (about 7600 LSB) and drops values until it is on index 2.
- **Glitch packets.** A packet with a bad time step (not 18000 us) is garbage, and the stream can slip by one value after it. `load_file` splits the take at those packets, aligns each part separately and excludes the first 18 samples after a glitch.
- **Confounds in dataset 1.** Healthy was recorded about 08:08-08:14 and chipped about 08:28-08:35. Temperature (38 C then 41 C), mounting orientation and session time all differ by class. Because of this the model deliberately uses no DC level, no accel orientation, no temperature and no absolute loudness. All features are relative.

## 3. The model

Pure numpy and scipy. scikit-learn is not installed.

### 3.1 Windowing

A window is 2 s of data. For scoring, a 6 s buffer is filtered and the 2 s from t=2 s to t=4 s is analysed. This puts filter edge effects outside the window. In training the window advances 1 s at a time.

### 3.2 Filtering

- IMU: 4th-order Butterworth high-pass at 3 Hz (removes gravity and orientation), zero-phase.
- Mic: 4th-order high-pass at 20 Hz.
- Mic envelope: band-pass 1-4 kHz, then the Hilbert envelope. A chip makes a broadband click, so its once-per-turn rate shows up in this envelope.

### 3.3 Features (about 150)

All band powers are log of the share of total power (relative), so overall gain, mic distance and mounting do not matter.

- **Mic spectrum:** 16 log-spaced bands from 50 Hz to 7.8 kHz, plus kurtosis and crest factor.
- **Mic envelope:** relative power at the motor rate f0 and at f0/7, 2f0/7, 3f0/7 (an intermediate shaft turning at f0/7), plus envelope kurtosis.
- **IMU, per axis (6 axes):** 15 bands from 3 to 480 Hz, power at the first three harmonics of f0, and kurtosis.
- **IMU magnitudes:** the same band features on |accel_AC| and |gyro_AC|. These do not depend on how the device is rotated.
- **f0** (motor rate, about 88-103 Hz) is estimated each window from the accel spectrum between 85 and 108 Hz.

### 3.4 Classifier

L2-regularised logistic regression (lambda 30) fitted with Newton/IRLS, on standardised features. Output is `p_chipped`. The dashboard averages the last 5 values (about 5 s) and shows HEALTHY, CHIPPED, or UNSURE when the average is within 0.2 of 0.5.

Shrinkage LDA scored about the same in testing. Logistic regression was kept because it gives a probability.

## 4. Results so far (dataset 1 only)

Validation is **leave-one-recording-out**: train on 10 takes, test on the 11th. Windows from one take never sit in both train and test.

- Final pipeline: window accuracy **0.991** (531 windows). All 6 chipped takes scored 0.90-1.00 chipped (the weakest was `chipped_083331` at 0.90), all 5 healthy takes scored 0.00.
- Feature groups (logistic regression, window accuracy): all 0.981, IMU only 0.978, mic only 0.920, orientation-invariant only 0.891.
- Shuffled-label control (labels permuted per file, 40 runs): AUC 0.39 +/- 0.19, max 0.81, so the real result is not an artefact of the validation scheme.
- Drift probe (train on the first 3 takes per class, test on the last): AUC 0.96, accuracy 0.92. This is lower than leave-one-out, which hints at session drift.

### Caveat that matters

These numbers are optimistic. Healthy and chipped were recorded in two separate blocks about 20 minutes apart, so the model may partly be recognising the session (temperature, mounting, time) and not only the gear. The class scores of healthy takes also rise with take order, a sign of drift. A wrong live call can be the session effect, not a broken gear. This is why dataset 2 interleaves classes, loads and environments.

## 5. Live prediction

1. `python -I gear_model.py serve` starts a local server on `127.0.0.1:8765`.
2. The dashboard's **Live prediction** tab keeps about 6 s of IMU and mic packets from the USB stream and POSTs them once a second as binary (`u32 n_imu`, `u32 n_mic`, then int16 payloads).
3. The server fixes channel rotation, filters, builds the features for the 2 s window and returns JSON with `p_chipped`, `rot`, `f0`, and the IMU and mic burst ratios.
4. The tab shows the verdict, a probability bar and a 60 s history.

In live mode every window is scored. Training still drops windows with a huge burst (peak over 12 times the robust level, or saturated IMU), because those are glitches. The first live version applied that rule live as well and kept skipping windows, so it was removed there.

The model sees only features and no raw time stamps, so the same code runs in training and live. The server is started by hand and is not part of the firmware.

## 6. Plan: classify irrespective of load

Dataset 2 gives 4 load conditions (none, load 1, 2, 3) times 2 environments (ambient, bucket) times 2 classes. Steps once it is recorded:

1. Retrain on everything.
2. Validate with **leave-one-load-out**: train on three loads, test on the fourth. This shows whether the model works on a load it has never seen.
3. Validate with **leave-one-environment-out**: train on bucket takes, test on ambient takes, and the reverse. The mic features are the most likely to break here.
4. If mic features hurt cross-environment results, drop them or reduce them to the envelope-rate features and re-check. The IMU-only model already did about as well as the full one.
5. Record the load and environment in the training labels (`load` and `env` are in the file), so the per-condition accuracy can be reported.

Success means high accuracy on a held-out load or environment, not only on held-out takes.

## 7. How to run

```
python -I gear_model.py train --data <folder with the .npz takes>    # writes gear_model.npz
python -I gear_model.py eval  --data <folder>                        # leave-one-recording-out
python -I gear_model.py serve                                        # live server, port 8765
```

Only one program can hold the COM port, so the browser dashboard and any Python serial script cannot run at the same time.

## 8. Limits and open items

- One session of training data so far (see the caveat in section 4). Loads and environments are not in the model yet.
- `train` and `eval` pick the label from the file name prefix (`healthy_` or `chipped_`). Load and env are not used yet.
- The firmware channel rotation is worked around in software and is not fixed at the source.
- The older `record_usb.py` recorder is not included here (it assumed 100 Hz). Use `dashboard_record.html`.
- The server has no authentication and allows any web page to call it (CORS `*`). It listens on localhost only. Do not expose it on a network.
