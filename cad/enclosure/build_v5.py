"""machine_ecg rev 9 board enclosure v5 (slider = ONE continuous solid plate body, no frame cut-outs; OPEN FRAME: base floor restored, no slider plate face; all outer edges filleted). Derived from v3: PCB case (base, side rails only, open at both y ends) + a top SLIDER that carries the motor, the DS18B20 probe tube and the ACS712 pocket.
Units mm. Frame: x = KiCad x, 3D y = -KiCad y, z up from the base underside.
- base: board on 3 M3 posts (GEH005 inserts, M3x6), open top, 45-degree dovetail ribs on both outer wall faces, USB-C notch, lock tab.
- slider: plate + two dovetail skirts + closed end; slides on from the USB end (KiCad +y) toward -y. One M2x6 (GEH015) into an M2 insert (GEH002) locks it.
- on the slider: motor (2 x M3x25 + nuts under the plate), probe block with a 6.4 mm bore aimed at the motor can, ACS712 slide-in pocket with retaining lips,
  holes for the motor leads, the ACS712 leads, the probe lead, the mic window and the motor shaft.
- mic module is soldered to J1 on stand-off pins and sits under the mic window.
Motor dimensions come from the UNVERIFIED downloaded model; ACS712 module size (31 x 13) and the mic port side are assumptions.
Run: ~/venvs/cq/bin/python -I build_v5.py"""
import os, math, cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, "out"); os.makedirs(OUT, exist_ok=True)
def B(x0, x1, y0, y1, z0, z1): return cq.Workplane("XY").box(x1-x0, y1-y0, z1-z0, centered=False).translate((x0, -y1, z0))
def CZ(x, y, r, z0, z1): return cq.Workplane("XY").workplane(offset=z0).center(x, -y).circle(r).extrude(z1-z0)
def CX(x0, x1, y, z, r): return cq.Workplane("YZ").workplane(offset=x0).center(-y, z).circle(r).extrude(x1-x0)
def HEX(x, y, af, z0, z1): return cq.Workplane("XY").workplane(offset=z0).center(x, -y).polygon(6, af/math.cos(math.radians(30))).extrude(z1-z0)
def PRISM_Y(pts, y0, y1):
    w = cq.Workplane("XZ").polyline(pts).close().extrude(-(y1-y0)); bb = w.val().BoundingBox()
    return w.translate((0, -y1 - bb.ymin, 0))

# ---- rev 9 vertical stack (v5b): Glyph on 2.54 mm MALE pins that plug into FEMALE headers soldered on the PCB ----
TOL = 2.0                                       # minimum clearance between parts and to the walls
FLOOR, ZB = 2.0, 7.0                            # floor, board underside (female-header solder tails 3 mm long hang below ZB -> 2 mm above the floor)
TB = 1.51; ZTOP = ZB + TB                       # board thickness (KiCad STEP) / board top
FEM_H, MALE_PL, TAIL_DN = 8.5, 2.5, 3.0         # female header body, male header plastic, female solder tails below the board
STAND = FEM_H + MALE_PL                         # Glyph underside sits this far above the board (also the length of the 4 M2 standoffs)
ZG0 = ZTOP + STAND                              # Glyph underside
GLY_T, CAN_H, SHELL_H, TAIL_UP = 1.6, 2.4, 3.2, 1.4   # Glyph pcb, ESP can, USB-C shell (above the pcb), male-pin solder tails above the Glyph
LIPO_X0, LIPO_Y0, LIPO_W, LIPO_L, LIPO_T = 102.5, 99.0, 30.0, 40.0, 7.0   # LiPo envelope (e.g. 603040, ~600 mAh) lies on a foam pad over the ESP can
LIPO_Z0 = ZG0 + GLY_T + SHELL_H + TOL           # 2 mm over the tallest Glyph part (USB-C shell)
LIPO_Z1 = LIPO_Z0 + LIPO_T
SCREW_TIP = 2.3                                 # motor M3x25 tips hang this far below the slider plate
HB = 37.5                                       # base wall top = LIPO_Z1 + TOL + SCREW_TIP - 0.2 (rounded up)
assert HB + 0.2 - SCREW_TIP - LIPO_Z1 >= TOL - 0.01
PL0, PL1 = HB + 0.2, HB + 3.6                           # slider plate underside/top (0.2 above the walls)
BX0, BX1, BY0, BY1 = 100.0, 145.5, 97.5, 160.0
OUT_ = (96.0, 152.5, 94.5, 163.0); CAV = (98.0, 150.5, 96.5, 161.0)   # v5b: board edge (100..145.5) is 2 mm from the left wall; right side is wide for the 22.9 mm mic module
POSTS = [(141.5, 101.5), (141.5, 156.5), (103.5, 156.5)]
USB_X, USB_Z = 112.0, ZG0 + 3.2
ZR, RD, RR, RT, GAP = HB - 4.6, 2.0, 1.5, 3.5, 0.25                      # rib centre z, depth, root half-span, tip half-span, sliding gap
SK = 3.95                                                            # skirt thickness
SX0, SX1, SY0, SY1 = OUT_[0] - SK - 0.25 - RD + 2.0 - 0.0, OUT_[1] + SK + 0.25 + 0.0, 92.1, 163.0
SX0 = OUT_[0] - GAP - SK
SX1 = OUT_[1] + GAP + SK
# motor
MW, ML = 22.5, 65.0
PROBE_Y = 112.0                                                      # can centre y (KiCad)
MCX = 122.75                                          # motor centre x (plate centre)
MY = lambda my: PROBE_Y + (my + 40.9)                                # motor model y -> KiCad y (can centre at PROBE_Y)
MZ0 = PL1                                                            # motor model z=0 sits on the plate
SHAFT_Y, HOLE_Y, HOLE_DX = MY(0.0), MY(-20.6), 8.75
CAN_X0 = MCX - 10.3                                                  # can face (probe touches here)
PROBE_Z = MZ0 + 10.35
# mic + ACS712
MIC_W, MIC_L = 22.9, 25.4; MIC_X0, MIC_Y0 = 125.5, 100.55; MIC_Z0 = 13.2   # v5b: module turned 90 deg and moved 2 mm clear of the Glyph header column (x <= 123.44)
ACS_L, ACS_W = 31.4, 13.4; AX0 = 137.2; AX1 = AX0 + ACS_W; AY0 = 124.0; AY1 = AY0 + ACS_L; AH = 12.0

CH = 0.8                                                              # outer edge fillet radius (base shell, slider plate and skirts)
def CB(w, sel, c=CH): return w   # v5: base is plain (no fillets)
def SB(w, sel, c=CH): return w   # slider: sharp for now (fillets removed)
# ---------------- base ----------------
CF = 1.0                                                              # inner fillet (floor/wall) and joint fillet radius
base = CB(B(OUT_[0], OUT_[1], OUT_[2], OUT_[3], 0, HB), "|Z or #Z").cut(CB(B(CAV[0], CAV[1], CAV[2], CAV[3], FLOOR, HB + 1), "<Z", CF))
def POSTFIL(x, y, r=4.0, f=CF):   # concave fillet ring where a post meets the floor
    prof = (cq.Workplane("XZ").moveTo(r - 0.01, FLOOR).lineTo(r + f, FLOOR).threePointArc((r + f*(1 - math.cos(math.radians(45))), FLOOR + f*(1 - math.sin(math.radians(45)))), (r, FLOOR + f)).close())
    return prof.revolve(360, (0, 0, 0), (0, 1, 0)).translate((x, -y, 0))
for (x, y) in POSTS:
    xw = CAV[1] if x > 123 else CAV[0]                                 # v4: posts have no floor, so each is tied to its side wall by a web
    web = B(min(x, xw) - (0.5 if x > 123 else 0), max(x, xw) + (0.5 if x < 123 else 0), y - 2.0, y + 2.0, 0, ZB - 1.0)
    base = base.union(CZ(x, y, 4.0, 0, ZB)).union(web).cut(CZ(x, y, 2.1, ZB - 5.0, ZB + 0.1))
for sgn, xw in ((-1, OUT_[0]), (1, OUT_[1])):                         # 45-degree dovetail ribs on both outer faces
    X = lambda u: xw + sgn*u   # v5: plain trapezoid rib, no root fillet
    w = (cq.Workplane("XZ").moveTo(X(-0.01), ZR - RR).lineTo(X(0), ZR - RR).lineTo(X(RD), ZR - RT).lineTo(X(RD), ZR + RT).lineTo(X(0), ZR + RR).lineTo(X(-0.01), ZR + RR).close().extrude(-(OUT_[3] - 95.0)))
    base = base.union(w.translate((0, -OUT_[3] - w.val().BoundingBox().ymin, 0)))
# v3: no end walls. Only the two side rails (with the dovetail ribs) remain, plus a small corner block that carries the lock-screw insert.
base = base.cut(B(CAV[0], CAV[1], OUT_[2] - 1, CAV[2] + 0.01, -1, HB + 1))        # -y end wall removed
base = base.cut(B(104.8, CAV[1], CAV[3] - 0.01, OUT_[3] + 1, -1, HB + 1))         # +y end wall removed (USB-C end); corner block x<105 stays
# v4: the floor is gone; two low tie bars (z 0..FLOOR, under the board, 4 mm wide) keep the two side rails together
# (tie bars no longer needed: the floor is restored)
TAB = (98.5, 104.5)                                                # lock tab (M2 insert)
base = base.union(B(TAB[0], TAB[1], 162.5, 166.5, 0, HB)).cut(CZ(101.5, 164.8, 1.6, HB - 5.0, HB + 0.1))

# ---------------- slider ----------------
sl = SB(B(SX0, SX1, SY0, SY1, PL0, PL1), "|Z or >Z or (<Z and <Y)", 0.8)   # no fillet on the bottom edges where the skirts/dovetail join the plate
# v5: the top plate is kept whole (continuous single body); only functional holes are cut below.
sl = sl.union(B(TAB[0], TAB[1], SY1 - 0.5, 166.5, PL0, PL1)).cut(CZ(101.5, 164.8, 1.3, PL0 - 1, PL1 + 1))        # lock tab with the M2 clearance hole
SKZ0 = ZR - RT - 0.25*1.414 - 1.4
sl = sl.union(SB(B(SX0, OUT_[0] - GAP, 94.3, SY1, SKZ0, PL0), "<Z")).union(SB(B(OUT_[1] + GAP, SX1, 94.3, SY1, SKZ0, PL0), "<Z"))   # skirts (bottom edges filleted)
# v3: no closed end wall on the slider either (plate + side skirts only)
hr, ht = RR + GAP*1.414, RT + GAP*1.414
for sgn, xw in ((-1, OUT_[0]), (1, OUT_[1])):
    g = [(xw, ZR - hr - 0.0), (xw + sgn*(RD + GAP), ZR - ht), (xw + sgn*(RD + GAP), ZR + ht), (xw, ZR + hr)]
    sl = sl.cut(PRISM_Y(g, 94.3, SY1 + 0.5))
# motor mounts: M3 nut pockets under the plate, shaft hole, lead hole
for dx in (-HOLE_DX, HOLE_DX):
    sl = sl.cut(CZ(MCX + dx, HOLE_Y, 1.7, PL0 - 1, PL1 + 1)).cut(HEX(MCX + dx, HOLE_Y, 5.7, PL0 - 0.1, PL0 + 2.4))
sl = sl.cut(CZ(MCX, SHAFT_Y, 4.3, PL0 - 1, PL1 + 1))
sl = sl.cut(B(MCX - 5, MCX + 5, 97.0, 101.0, PL0 - 1, PL1 + 1))
# probe block with a 6.4 mm bore along x, aimed at the can
PBX0, PBX1 = SX0 + 1.2, CAN_X0 - 1.5
sl = sl.union(B(PBX0, PBX1, PROBE_Y - 5.2, PROBE_Y + 5.2, PL1 - 0.1, PROBE_Z + 5.2)).cut(CX(PBX0 - 1, PBX1 + 1, PROBE_Y, PROBE_Z, 3.2))
sl = sl.cut(CZ(102.0, 121.5, 3.0, PL0 - 1, PL1 + 1))                    # hole for the probe lead down into the case
# ACS712 pocket (slides in from +y, retained by lips)
pw = 1.8
sl = sl.union(B(AX0 - pw, AX1 + 1.6, AY0 - 2, SY1, PL1 - 0.1, PL1 + AH + 2.0))
sl = sl.cut(B(AX0, AX1, AY0, SY1 + 1, PL1, PL1 + AH))                    # inner pocket
sl = sl.cut(B(AX0 + 1.4, AX1 - 1.4, AY0, SY1 + 1, PL1 + AH - 0.1, PL1 + AH + 3))   # top slot between the lips
sl = sl.cut(B(AX0 + 1.5, AX1 - 1.5, AY0 - 5.0, AY0 - 2.2, PL0 - 1, PL1 + 1))       # hole A (closed end)
sl = sl.cut(B(AX0 + 1.5, AX1 - 1.5, AY1 + 0.6, AY1 + 4.0, PL0 - 1, PL1 + 1))       # hole B (open end)
# mic window above the module (port side unknown, so it is a 13 x 15 window)
sl = sl.cut(B(133.0, 145.5, 103.0, 118.0, PL0 - 1, PL1 + 1))

parts = {"v5_base": base, "v5_slider": sl}
if __name__ == "__main__":
    for n, w in parts.items():
        cq.exporters.export(w, os.path.join(OUT, n + ".stl"), tolerance=0.02, angularTolerance=0.1)
        bb = w.val().BoundingBox(); print(f"{n:10s} vol {w.val().Volume():8.0f}  x[{bb.xmin:.1f},{bb.xmax:.1f}] y[{-bb.ymax:.1f},{-bb.ymin:.1f}] z[{bb.zmin:.1f},{bb.zmax:.1f}]")
    chk = {"base vs slider": (base, sl),
      "board": B(100.0, 145.5, 97.5, 160.0, ZB, ZTOP),
      "glyph pcb + pin tails": B(100.5, 123.5, 97.5, 148.5, ZG0, ZG0 + GLY_T + TAIL_UP),
      "glyph female hdr L": B(100.57, 103.11, 102.69, 143.33, ZTOP, ZG0), "glyph female hdr R": B(120.9, 123.44, 102.69, 143.33, ZTOP, ZG0),
      "esp can": B(104.3, 119.7, 99.0, 119.5, ZG0 + GLY_T, ZG0 + GLY_T + CAN_H),
      "usb-c shell": B(107.5, 116.5, 141.6, 149.0, ZG0 + GLY_T, ZG0 + GLY_T + SHELL_H),
      "usb plug": B(105.8, 118.2, 143.0, 170.0, USB_Z - 3.2, USB_Z + 3.2),
      "lipo envelope": B(LIPO_X0, LIPO_X0 + LIPO_W, LIPO_Y0, LIPO_Y0 + LIPO_L, LIPO_Z0, LIPO_Z1),
      "female tails": B(100.5, 123.5, 102.69, 143.33, ZB - TAIL_DN, ZB),
      "mpu+screws": B(127.8, 143.8, 129.1, 150.1, ZB, ZB + 1.6 + 2.54 + 1.6 + 0.9),
      "m3 heads": B(138.7, 144.3, 98.7, 104.3, ZB + 1.6, ZB + 3.9),
      "mic module": B(MIC_X0, MIC_X0 + MIC_W, MIC_Y0, MIC_Y0 + MIC_L, MIC_Z0, MIC_Z0 + 2.6),
      "probe 6mm (x 96..)": CX(PBX0 - 1.0, CAN_X0, PROBE_Y, PROBE_Z, 3.0),
      "m3x25 clamp screws": cq.Workplane("XY").add([CZ(MCX + d, HOLE_Y, 1.5, PL0 - SCREW_TIP, PL1 + 18.8 + 1.0).val() for d in (-HOLE_DX, HOLE_DX)]),
    }
    print("stack: board top", round(ZTOP, 2), " glyph underside", round(ZG0, 2), " can top", round(ZG0 + GLY_T + CAN_H, 2), " usb shell top", round(ZG0 + GLY_T + SHELL_H, 2), " lipo z", round(LIPO_Z0, 2), round(LIPO_Z1, 2), " slider underside", PL0, " wall top", HB)
    for n, w in chk.items():
        if isinstance(w, tuple): print(f"  {n:22s} {w[0].intersect(w[1]).val().Volume() if True else 0:7.2f} mm3"); continue
        vb = base.intersect(w).val().Volume() if n not in ("probe 6mm (x 96..)", "m3x25 clamp screws") else 0
        vs = sl.intersect(w).val().Volume() if n != "m3x25 clamp screws" else sl.intersect(w).val().Volume()
        print(f"  {n:22s} base {vb:7.2f}  slider {vs:7.2f} mm3")
    print("motor can face x", round(CAN_X0, 2), " probe axis z", round(PROBE_Z, 2), " motor centre x", MCX, " slider x", SX0, SX1)
