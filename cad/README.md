# CheckHum CAD: enclosure and gearbox test rig

Team 53 THUPID, PCB Cupid Hardware Hackathon 4.0.

3D-printed parts for the CheckHum device and for the gearbox rig used to record healthy, worn and chipped gears.

| Gearbox rig | Gearbox rig, other side | Gear sets and load caps |
|---|---|---|
| ![Gearbox rig](images/CheckHum_3D_Model1.jpeg) | ![Gearbox rig, other side](images/CheckHum_3D_Model2.jpeg) | ![Gear pairs in every condition and the three load caps](images/CheckHum_3D_Model_Gears.jpeg) |

## Contents

| Path | What |
|---|---|
| `enclosure/TOP.stl`, `enclosure/BOTTOM.stl`, `enclosure/BOTTOM.3mf` | Printed enclosure shells for the 45.5 x 62.5 mm CheckHum PCB (`BOTTOM.3mf` is the print project) |
| `enclosure/EnclosureC.stl` | Enclosure variant C |
| `enclosure/build_v5.py`, `enclosure/assembly_v5.py` | CadQuery source of the v5 enclosure and its assembly check |
| `enclosure/out/full_assembly_v5.step` | v5 enclosure assembly |
| `gearbox/build_gearbox_v5.py` | CadQuery source of the v5 gearbox: frame, cap, gear pair in every condition, load caps |
| `gearbox/build_full_rig_v5.py` | Builds the full rig assembly |
| `gearbox/out_v5/` | Gearbox frame and cap (`GB_FRAME.stl`, `CAP.stl`, `frame.step`), fit test coupon, gearbox assembly (`gearbox_on_rig_G0.step`), full-rig assembly (`full_rig_G0_healthy.step.zip`, Fusion `full_rig_G0_healthy.f3d`), and a side-by-side comparison of all gears and load caps (`gears_and_load_caps_comparison.step.zip`). The two large STEP files are zipped; unzip them before opening |
| `gearbox/out_v5/gears/` | Gear pairs to print: `healthy`, four wear stages `G1_wear1` to `G4_wear4`, `GX_chipped` (one chipped tooth); each as `_gear_in` and `_gear_out`. Load caps `load_cap_L1` to `L3` |

## Why a printed gearbox

A real gearbox takes months to wear out. Printing the wear gives known, repeatable faults: the same gear pair (18 and 25 teeth, module 1.5, ratio 1.39 : 1) in a healthy version, four stages of tooth wear and one with a chipped tooth. The load caps add three levels of load on the output, so the model can be tested across loads.

## Rebuilding

The `.py` files are CadQuery scripts (`cadquery`, `numpy`, `numpy-stl`). They write to `out/` and `out_v5/`. The rig assemblies also import a BO motor model at `cad/motor_model/dc_motor_5v_yellow.step`, which is a third-party model and is not included here. The STL and STEP outputs in this folder can be printed or opened without rebuilding.
