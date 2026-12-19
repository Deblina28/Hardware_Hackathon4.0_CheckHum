"""Full v5 assembly with the KiCad board, modules, screws/nuts/washers/inserts, and a pairwise interference check.
Run: ~/venvs/cq/bin/python -I assembly_v5.py   (writes out/full_assembly_v5.step and prints the fit report)"""
import os, sys, math, itertools, cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); OUT = os.path.join(HERE, "out")
import build_v5 as E
from build_v5 import B, CZ, CX, HEX
TB = E.TB; ZB = E.ZB; ZTOP = E.ZTOP; ZG = E.ZG0                      # real board thickness from the KiCad STEP
ZM = ZTOP + 2.6 + 0.0                                      # modules sit on the screw pillars (nut + 2 washers = 2.6 mm)
P = {}                                                    # name -> (shape, colour)
def add(n, w, c=(0.7, 0.7, 0.7)): P[n] = (w, c)
def ring(x, y, ro, ri, z0, z1): return CZ(x, y, ro, z0, z1).cut(CZ(x, y, ri, z0 - 1, z1 + 1))
# ---- KiCad board (rev 9): board, D1, R1 (J1 is pads only, no socket fitted) ----
w = cq.importers.importStep(os.path.join(OUT, "pcb_v9_kicad.step"))
for s in w.solids().vals():
    bb = s.BoundingBox(); sh = cq.Workplane("XY").add(s.translate(cq.Vector(0, 0, ZB)))
    if bb.xmin > 125 and bb.xmax < 143 and bb.ymax < -108: continue            # J1 socket model: not fitted
    n = "pcb_board" if s.Volume() > 1000 else ("D1" if bb.xmin > 117 and bb.xmin < 118 else "R1_standing")
    add(n, sh, (0.1, 0.5, 0.25) if n == "pcb_board" else (0.3, 0.3, 0.3))
# ---- Glyph ESP32-S3 on male headers, MPU module, mic module, ACS712, probe ----
H_GLY = [(103.0, 100.12), (120.91, 100.15), (103.13, 145.86), (120.92, 145.8)]
H_MPU = [(141.3, 131.6), (141.3, 147.6)]
g = B(100.5, 123.5, 97.5, 148.5, ZG, ZG + E.GLY_T)
for (x, y) in H_GLY: g = g.cut(CZ(x, y, 1.1, ZG - 1, ZG + 3))
add("glyph_pcb", g, (0.08, 0.08, 0.12))
# Glyph on male pins (plastic E.MALE_PL under the Glyph) -> female headers soldered on the PCB (E.FEM_H tall, solder tails E.TAIL_DN under the board)
PY = [102.69 + 1.27 + 2.54*i for i in range(16)]
for nm, (xa, xb) in (("L", (100.57, 103.11)), ("R", (120.9, 123.44))):
    add(f"female_hdr_{nm}", B(xa, xb, 102.69, 143.33, ZTOP, ZTOP + E.FEM_H), (0.05, 0.05, 0.05))
    add(f"male_hdr_{nm}", B(xa, xb, 102.69, 143.33, ZTOP + E.FEM_H, ZG), (0.15, 0.15, 0.15))
    px = (xa + xb)/2
    add(f"male_pin_tails_{nm}", cq.Workplane("XY").add([B(px - 0.32, px + 0.32, y - 0.32, y + 0.32, ZG + E.GLY_T, ZG + E.GLY_T + E.TAIL_UP).val() for y in PY]), (0.85, 0.75, 0.3))
    add(f"female_solder_tails_{nm}", cq.Workplane("XY").add([B(px - 0.32, px + 0.32, y - 0.32, y + 0.32, ZB - E.TAIL_DN, ZB).val() for y in PY]), (0.85, 0.75, 0.3))
add("esp_can", B(104.3, 119.7, 99.0, 119.5, ZG + E.GLY_T, ZG + E.GLY_T + E.CAN_H), (0.75, 0.75, 0.78)); add("usb_c_shell", B(107.5, 116.5, 141.6, 149.0, ZG + E.GLY_T, ZG + E.GLY_T + E.SHELL_H), (0.75, 0.75, 0.78))
# LiPo: not modelled (loose in the bay E.LIPO_Z0..E.LIPO_Z1 over the Glyph; the bay is checked in build_v5.py, 2 mm clear above and below)
ZM = ZTOP + 2.6                                           # MPU module sits on M2 + nut + 2 washers
m = B(127.8, 143.8, 129.1, 150.1, ZM, ZM + 1.6)
for (x, y) in H_MPU: m = m.cut(CZ(x, y, 1.1, ZM - 1, ZM + 2))
add("mpu_pcb", m, (0.1, 0.2, 0.6)); add("mpu_hdr", B(128.23, 130.77, 130.35, 148.85, ZTOP, ZM), (0.05, 0.05, 0.05)); add("mpu_chip", B(131.4, 137.4, 136.8, 142.8, ZM + 1.6, ZM + 2.5), (0.1, 0.1, 0.1))
add("mic_pcb", B(E.MIC_X0, E.MIC_X0 + E.MIC_W, E.MIC_Y0, E.MIC_Y0 + E.MIC_L, E.MIC_Z0, E.MIC_Z0 + 1.6), (0.1, 0.45, 0.3))
add("mic_pins", cq.Workplane("XY").add([CZ(x, 110.5, 0.35, ZTOP, E.MIC_Z0).val() for x in (127.65, 130.19, 132.73, 135.27, 137.81, 140.35)]), (0.85, 0.75, 0.3))
aw, al = 13.0, 31.0; ax = (E.AX0 + E.AX1)/2 - aw/2
add("acs712_pcb", B(ax, ax + aw, E.AY0 + 0.2, E.AY0 + 0.2 + al, E.PL1, E.PL1 + 1.6), (0.15, 0.3, 0.65)); add("acs712_terminal", B(ax + 2.0, ax + aw - 2.0, E.AY0 + 0.4, E.AY0 + 9.5, E.PL1 + 1.6, E.PL1 + 11.1), (0.1, 0.4, 0.8))
add("ds18b20_probe", CX(E.PBX0 - 4.0, E.CAN_X0, E.PROBE_Y, E.PROBE_Z, 3.0), (0.78, 0.8, 0.84)); add("ds18b20_lead", CX(E.SX0 - 6, E.PBX0 - 4.0, E.PROBE_Y, E.PROBE_Z, 1.6), (0.1, 0.1, 0.1))
# ---- motor (downloaded model; lower shaft stub removed: the ordered GEA001 is a single-shaft motor) ----
mo = cq.importers.importStep(os.path.join(HERE, "..", "motor_model", "dc_motor_5v_yellow.step"))
STUB = "--keep-stub" in sys.argv
if not STUB: mo = mo.intersect(cq.Workplane("XY").box(100, 100, 100, centered=(True, True, False)))
mo = mo.rotate((0, 0, 0), (0, 0, 1), 180).translate((E.MCX, -(E.PROBE_Y + 40.9), E.MZ0))
add("bo_motor_UNVERIFIED", mo, (0.95, 0.8, 0.15))
# ---- hardware ----
def washer(x, y, od, id_, t, z0): return ring(x, y, od/2, id_/2, z0, z0 + t)
def screw(x, y, zh, L, rs, rh, hh, down=True):          # head bottom at zh; shank goes down (or up) L
    if down: return CZ(x, y, rh, zh, zh + hh).union(CZ(x, y, rs, zh - L, zh + 0.01))
    return CZ(x, y, rh, zh - hh, zh).union(CZ(x, y, rs, zh - 0.01, zh + L))
for i, (x, y) in enumerate(E.POSTS):
    add(f"M3x6_post{i+1}", screw(x, y, ZTOP + 0.5, 6.0, 1.45, 2.8, 1.8), (0.72, 0.74, 0.78)); add(f"M3_washer_post{i+1}", washer(x, y, 7.0, 3.2, 0.5, ZTOP), (0.85, 0.86, 0.9))
    add(f"M3_insert_post{i+1}", ring(x, y, 2.09, 1.5, ZB - 5.0, ZB), (0.8, 0.6, 0.2))
for i, (x, y) in enumerate(H_GLY):                          # Glyph: 4 x M2x11 standoffs (board top -> Glyph underside), M2x5 screw from under the board and from over the Glyph
    add(f"M2_standoff11_{i+1}", ring(x, y, 2.0, 1.0, ZTOP, ZG), (0.8, 0.8, 0.82))
    add(f"M2x5_under_{i+1}", screw(x, y, ZB, 5.0, 0.98, 1.9, 1.3, down=False), (0.72, 0.74, 0.78))
    if i >= 2: add(f"M2x5_top_{i+1}", screw(x, y, ZG + E.GLY_T, 5.0, 0.98, 1.9, 1.3), (0.72, 0.74, 0.78))
for i, (x, y) in enumerate(H_MPU):
    add(f"M2x6_mpu_pillar{i+1}", screw(x, y, ZB, 6.0, 0.98, 1.9, 1.3, down=False), (0.72, 0.74, 0.78))      # head under the board, shank up
    add(f"M2_mpu_pillar{i+1}_washerA", washer(x, y, 5.0, 2.1, 0.5, ZTOP), (0.85, 0.86, 0.9)); add(f"M2_mpu_pillar{i+1}_nut", ring(x, y, 2.3, 1.0, ZTOP + 0.5, ZTOP + 2.1).intersect(HEX(x, y, 4.0, ZTOP + 0.5, ZTOP + 2.1)), (0.7, 0.72, 0.76))
    add(f"M2_mpu_pillar{i+1}_washerB", washer(x, y, 5.0, 2.1, 0.5, ZTOP + 2.1), (0.85, 0.86, 0.9))
add("M2x6_slider_lock", screw(101.5, 164.8, E.PL1, 6.0, 0.98, 1.9, 1.3), (0.72, 0.74, 0.78)); add("M2_insert_lock", ring(101.5, 164.8, 1.59, 1.0, E.HB - 5.0, E.HB), (0.8, 0.6, 0.2))
mtop = E.MZ0 + 18.8
for i, d in enumerate((-E.HOLE_DX, E.HOLE_DX)):
    x, y = E.MCX + d, E.HOLE_Y
    add(f"M3x25_clamp{i+1}", screw(x, y, mtop + 0.5, 25.0, 1.45, 2.8, 1.8), (0.72, 0.74, 0.78)); add(f"M3_washer_clamp{i+1}", washer(x, y, 7.0, 3.2, 0.5, mtop), (0.85, 0.86, 0.9))
    add(f"M3_nut_clamp{i+1}", ring(x, y, 3.2, 1.5, E.PL0, E.PL0 + 2.4).intersect(HEX(x, y, 5.5, E.PL0, E.PL0 + 2.4)), (0.7, 0.72, 0.76))
add("case_base", E.base, (0.3, 0.5, 0.75)); add("slider", E.sl, (0.88, 0.5, 0.22))
# ---- pairwise interference ----
names = list(P); bbs = {n: P[n][0].val().BoundingBox() for n in names}
def near(a, b): return not (a.xmax < b.xmin or b.xmax < a.xmin or a.ymax < b.ymin or b.ymax < a.ymin or a.zmax < b.zmin or b.zmax < a.zmin)
hits = []
for a, b in itertools.combinations(names, 2):
    if not near(bbs[a], bbs[b]): continue
    try: v = P[a][0].intersect(P[b][0]).val().Volume()
    except Exception as e: v = -1
    if v > 0.02 or v < 0: hits.append((a, b, round(v, 3)))
print(len(names), "parts;", "interferences (> 0.02 mm3):", len(hits))
for h in hits: print("  ", h)
# clearances of the screw tips below the slider
for n in ("M3x25_clamp1", "M3x25_clamp2"): print(n, "tip z", round(bbs[n].zmin, 2), "(slider underside", E.PL0, ")")
mb = bbs["bo_motor_UNVERIFIED"]; print("motor z", round(mb.zmin, 2), round(mb.zmax, 2))
if "--no-step" not in sys.argv:
    asm = cq.Assembly(name="machine_ecg_v5_full")
    for n, (wk, c) in P.items(): asm.add(wk, name=n, color=cq.Color(*c))
    asm.save(os.path.join(OUT, "full_assembly_v5.step")); print("step saved", os.path.getsize(os.path.join(OUT, "full_assembly_v5.step")))
