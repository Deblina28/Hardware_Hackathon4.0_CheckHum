# CheckHum PCB and schematic

Team 53 THUPID, PCB Cupid Hardware Hackathon 4.0.

The CheckHum device board: a 45.5 x 62.5 mm, 2-layer PCB (KiCad 10) carrying a Glyph ESP32-S3, an MPU-6050 (GY-521) and the connections for the mic, temperature probe, current sensor and rig power.

| 3D view, top | Layout, both copper layers |
|---|---|
| ![PCB 3D view, top](images/CheckHum_PCB_Top.jpeg) | ![PCB layout](images/CheckHum_PCB_Bottom.jpeg) |

## Contents

| Path | What |
|---|---|
| `kicad/` | KiCad 10 project: `mech-ecg-hardware.kicad_pro`, `.kicad_sch`, `.kicad_pcb`, project libraries in `lib/`, and a 3D model of the board (`mech-ecg-hardware.step`) |
| `gerbers/` | The Gerber and drill files submitted for fabrication on 17 Dec 2026 |
| `mech-ecg-hardware_schematic.pdf` | Schematic as a PDF |

Open `kicad/mech-ecg-hardware.kicad_pro` in KiCad 10. The symbol and footprint libraries are project-local (`${KIPRJMOD}/lib`), so nothing else needs installing.

## Board

- 2 layers, ground pour on both sides, M3 and M2 mounting holes.
- U1 Glyph ESP32-S3 module on headers (USB-C, Bluetooth LE, LiPo charger).
- U2 GY-521 MPU-6050 mounted flat on the board, so it feels the machine's vibration (I2C address 0x68).
- Off-board parts on soldered wire pads: J1 ICS-43434 I2S mic, J2 DS18B20 probe (4.7 kOhm pull-up R1), J5 ACS712 current sensor lead.
- Rig power: J3 5 V in, D1 reverse-polarity diode, J4 motor out.

## Pin map

| Glyph pin | Signal | Goes to |
|---|---|---|
| IO13 / IO14 | I2C SCL / SDA | GY-521 MPU-6050 |
| IO15 | MPU_INT | GY-521 INT (not used by the firmware) |
| IO16 / IO18 / IO17 | I2S SCK / WS / SD | ICS-43434 mic (J1) |
| IO9 | 1-Wire | DS18B20 probe (J2) |
| IO10 | ADC | ACS712 OUT (J5) |
| IO21 | LED | on-board status LED |

## Checks (KiCad 10.0)

- ERC: 0 errors, 2 warnings.
- DRC: 0 unconnected items; 2 silkscreen clearance warnings; 2 parity notes for the unused GY-521 XDA/XCL pins.
