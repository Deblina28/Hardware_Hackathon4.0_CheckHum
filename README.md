# CheckHum

**A portable predictive maintenance device for existing industrial machines.**

Team 53 THUPID (Deblina, Snehal, Divakara) · PCB Cupid Hardware Hackathon 4.0 · KCT Coimbatore, 16-19 Dec 2026
Theme **Retrofit and Revive** · **Problem Statement 3: Predictive Maintenance for Industrial Machinery**

| PCB | Gearbox test rig | Printed gears and load caps |
|---|---|---|
| ![CheckHum PCB](pcb/images/CheckHum_PCB_Top.jpeg) | ![Gearbox test rig](cad/images/CheckHum_3D_Model1.jpeg) | ![Gears and load caps](cad/images/CheckHum_3D_Model_Gears.jpeg) |

## Problem

PCB manufacturing equipment and CNC machines break down without warning: motor degradation, bearing wear, misalignment, overheating, gear and transmission failures. Most machines already on the floor have no condition monitoring, so plants either service on a fixed schedule or repair after a breakdown. Industrial condition-monitoring systems are expensive and need experts to set up.

Our inspiration: before a bike accident, our teammate Snehal's bike had been making a new gear sound for days. Then a downshift did nothing and the gearbox failed. The sound was the warning, and nobody was listening for it. Every wearing machine gives the same kind of warning in its vibration and sound.

## What CheckHum does

- The palm-sized CheckHum device (45.5 x 62.5 mm PCB) sits on top of an existing machine. No rewiring, no opening the machine, no downtime to fit it. Move it to the next machine tomorrow.
- It records vibration (MPU-6050, 6 axes at 1 kHz), sound (ICS-43434 mic at 16 kHz) and motor temperature (DS18B20) and streams them raw over USB (and Bluetooth LE).
- A model on the laptop turns every 2 s of vibration and sound into a **HEALTHY / CHIPPED** verdict for the gear, with a probability and a 60 s history.
- To test it we built a 3D-printed gearbox rig with swappable gears (healthy, four wear stages, chipped tooth) and three load caps, so faults are known and repeatable.

## Target users

- Small and medium workshops, PCB fabrication lines and CNC/VMC shops with older machines that have no built-in monitoring.
- Maintenance technicians who want an early warning without installing a fixed system on every machine: one CheckHum device can be moved from machine to machine.
- Plants that cannot justify an industrial condition-monitoring system per machine.

## Repository layout

| Folder | What |
|---|---|
| [`firmware/`](firmware/) | ESP-IDF project for the Glyph ESP32-S3 (generated step by step with FirmGen). Source in `firmware/firmware/`, browser BLE dashboard in `firmware/firmware/tools/` |
| [`tools/`](tools/) | Laptop side: recorder and live-prediction dashboard `dashboard_record.html` (Web Serial), live plots `dashboard_usb.html`, chipped/healthy model `gear_model.py`, trained model `gear_model.npz`, model document [`GEAR_MODEL.md`](tools/GEAR_MODEL.md) |
| [`pcb/`](pcb/) | KiCad 10 schematic and PCB, submitted Gerbers, schematic PDF, images ([pcb/README.md](pcb/README.md)) |
| [`cad/`](cad/) | Enclosure and gearbox rig: STL, STEP, Fusion and CadQuery source ([cad/README.md](cad/README.md)) |
| [`sources/`](sources/) | Board reference (schematic and wiring PDF) given to FirmGen as its source document |

## Hardware

### Bill of materials

All parts from the event shop (order #1AF567D3, 16 Dec 2026), except where noted.

| Ref | Part | Qty | Shop code | Price (Rs) | Where |
|---|---|---|---|---|---|
| U1 | Glyph ESP32-S3 dev board (PCB Cupid HH4-GD004, 4 MB flash) | 1 | HH4-GD004 | 899 | On the PCB, on male headers |
| U2 | GY-521 MPU-6050 module (I2C 0x68, AD0 to GND) | 1 | GES013 | 299 | On the PCB, flat |
| - | ICS-43434 I2S mic module (PCB Cupid G-SENSE HH4-GS001), L/R to GND | 1 | HH4-GS001 | 499 | Off board, 6-wire lead to J1 |
| - | DS18B20 waterproof temperature probe | 1 | GES022 | 249 | Off board, wires to J2, taped to the motor |
| - | ACS712 current sensor module (not used by the current firmware) | 1 | GES026 | 199 | Off board, in the motor + wire, lead to J5 |
| D1 | M7 / 1N4007 diode, SMA (reverse-polarity protection) | 1 | GEE019 | 12 | On the PCB |
| R1 | 4.7 kOhm resistor (DS18B20 pull-up) | 1 | bought locally | - | On the PCB, standing |
| - | 2x40 male pin header, 2.54 mm | 1 | GEC035 | 44 | Pins for U1 and U2 |
| - | 600 mAh 3.7 V LiPo | 1 | - | 299 | Plugs into the Glyph |
| - | BO gear motor (test rig) | 1 | GEA001 | 129 | Wires to J4 |
| - | 5 V USB charger and cut USB-A cable (rig supply) | 1 | team-owned | - | Wires to J3 |
| H1-H7 | M3 and M2 screws, nuts and spacers (board, Glyph, GY-521) | - | bought locally | - | Mounting |

Order total Rs 2,953 (parts Rs 2,854 + delivery Rs 99), including unused spares.

### Wiring (rev 11 PCB)

| Glyph pin | Signal | Connects to |
|---|---|---|
| IO13 / IO14 | I2C SCL / SDA | GY-521 MPU-6050 |
| IO15 | MPU_INT | GY-521 INT (not used: the firmware polls the FIFO) |
| IO16 / IO18 / IO17 | I2S SCK / WS / SD | ICS-43434 mic on J1 (L/R to GND = left channel) |
| IO9 | 1-Wire DQ, 4.7 kOhm pull-up R1 to 3V3 | DS18B20 probe on J2 (red VDD, yellow DQ, black GND) |
| IO10 | ADC | ACS712 OUT on J5 (VCC from the 5 V rig supply) |
| IO21 | LED | on-board status LED |

Rig power path: 5 V charger -> J3 (pin 1 = +5 V) -> D1 -> J4 pin 1 -> ACS712 IP- -> IP+ -> motor +; motor - -> J4 pin 2 (GND). The rig ground is common with the CheckHum device ground. J3 polarity matters.

## Build steps

### 1. PCB

1. Open `pcb/kicad/mech-ecg-hardware.kicad_pro` in KiCad 10 (libraries are project-local), or send `pcb/gerbers/` to the fab: 2 layers, 45.5 x 62.5 mm.
2. Solder D1 and R1, the male headers for U1 (Glyph) and U2 (GY-521), then the Glyph and the GY-521. Bolt the Glyph at its four M2 corner holes and the GY-521 with two M2 screws.
3. Solder the mic lead to J1, the DS18B20 probe to J2, and (optional) the ACS712 lead to J5. For the test rig, wire the 5 V supply to J3 and the motor to J4.

### 2. Enclosure and test rig

Print the parts in `cad/`: enclosure `cad/enclosure/TOP.stl` and `BOTTOM.stl`; gearbox frame and cap `cad/gearbox/out_v5/GB_FRAME.stl` and `CAP.stl`; the gear pairs in `cad/gearbox/out_v5/gears/` (healthy, `G1_wear1` to `G4_wear4`, `GX_chipped`) and the load caps `load_cap_L1` to `L3`. Fix the CheckHum device to the rig plate so it feels the gearbox vibration.

### 3. Firmware

Requires ESP-IDF 5.5.

```
cd firmware
idf.py build
idf.py -p <port> flash
```

- The build is `firmware/build/checkhum.bin` (ESP32-S3, 4 MB flash, USB Serial/JTAG console).
- Default mode (`APP_USB_STREAM 1` in `firmware/firmware/configs/app_config.h`): binary frames on USB from boot, after a 4 s wait so the PC can open the port. Frame: `A5 5A | type u8 | flags u8 | seq u16 | t0_us u32 | n u16 | payload`, little-endian. IMU type 1 (18 samples x ax ay az gx gy gz, int16), mic type 2 (112 int16 at 16 kHz), temperature type 4 (DS18B20 in 1/16 C and MPU die temperature), status type 6.
- Set `APP_USB_STREAM 0` for readable text in a serial monitor. Commands: `S` start, `X` stop, `T` text, `B` binary, `P` status.
- Bluetooth LE: device `MECG-IMU`; open `firmware/firmware/tools/dashboard.html` in Chrome or Edge for live plots.
- Host tests: `firmware/firmware/tests/unit/test_raw.c` (frame encoding, FIFO alignment, mic decimation).

### 4. Record and classify (laptop)

Requires Python 3 with `numpy` and `scipy`, and Chrome or Edge (Web Serial).

1. Start the model server: `python -I tools/gear_model.py serve` (listens on `127.0.0.1:8765`).
2. Open `tools/dashboard_record.html` in Chrome or Edge, click Connect and pick the Glyph's USB port.
3. Record labelled takes (healthy or chipped, load, environment), or open the **Live prediction** tab to see HEALTHY / CHIPPED / UNSURE every second.
4. Retrain on new takes: `python -I tools/gear_model.py train --data <folder>`; check with `python -I tools/gear_model.py eval --data <folder>` (leave-one-recording-out).

Only one program can hold the USB port: close the serial monitor before using the dashboard.

## Results so far

**Firmware tested on the board.** IMU at 1 kHz, mic at 16 kHz and temperature stream over USB into the recorder with 0 lost packets and 0 resyncs over 60 s takes.

**Healthy vs chipped gear detection done and verified (no load).** On the first dataset (5 healthy and 6 chipped takes of about 60 s, no load, 531 two-second windows), leave-one-recording-out validation classified **99 %** of windows correctly. All 6 chipped takes scored 0.90-1.00 chipped and all 5 healthy takes scored 0.00. A shuffled-label control stayed near chance. Details in `tools/GEAR_MODEL.md`.

## Limitations

- **Optimistic result.** The first dataset was recorded in two sessions (healthy first, chipped about 20 minutes later), so the model may partly recognise the session. Features are relative (no DC level, orientation, temperature or absolute loudness) to reduce this, and a second dataset with interleaved classes, three loads and two environments is being recorded.
- **Healthy vs chipped at no load only.** Detection is verified for the healthy and chipped gears without load. The three loads and the four wear stages are printed and being recorded, but not trained or verified yet.
- **No current sensing in the model.** The PCB has the ACS712 input (J5), but the current firmware and model do not use current. It was left out because there was not enough time in the hackathon to test it on the rig and to verify the current data and its parameters.
- **Classification runs on the laptop**, not on the ESP32-S3. The CheckHum device needs a USB connection to a laptop running the model server.
- **Test rig, not a factory machine.** All data comes from a BO gear motor and a 3D-printed gearbox; the CheckHum device has not yet been tested on a real industrial machine.
- **Mic DC offset**: the mic shows a large DC offset in a quiet room; the model high-pass filters it out, but the wiring should be checked.
- R1 (4.7 kOhm) and the M2/M3 mounting hardware are not in the shop order and were bought locally.

## License

MIT, see [LICENSE](LICENSE).
