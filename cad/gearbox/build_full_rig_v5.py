"""Full rig assembly: ordered enclosure (CASE_BASE.stl + TOP_RIG_SLIDER.stl) + BO motor + 2x M3x25 clamp screws/washers/nuts
+ gearbox v5 (one-piece frame, G0 healthy by default; pass a variant name, e.g. G3_wear3, to swap the gear pair).
Run: <venv>/Scripts/python.exe build_full_rig.py [G0_healthy|G1_wear1|...]   -> out_v5/full_rig_<variant>.step / .stl
The enclosure parts are imported from the STL meshes (faceted in the STEP); gearbox, motor and hardware are true solids."""
import os, sys, cadquery as cq, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, "..", "enclosure"))
import build_gearbox_v5 as B, build_v5 as E
from build_v5 import HEX, CZ
OUT = os.path.join(HERE, "out_v5"); EN = os.path.join(HERE, "..", "enclosure", "out")
var = next((a for a in sys.argv[1:] if not a.startswith("--")), "G0_healthy"); v = B.VARIANTS[var]
def mesh_solid(path):
    from stl import mesh
    tri = mesh.Mesh.from_file(path).vectors.astype(float); pts = {}; faces = []
    for t in tri:
        if np.linalg.norm(np.cross(t[1] - t[0], t[2] - t[0])) < 1e-9: continue
        faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(*p) for p in t], close=True)))
    sh = cq.Shell.makeShell(faces); so = cq.Solid.makeSolid(sh); return cq.Workplane("XY").add(so.fix())
mo = cq.importers.importStep(os.path.join(HERE, "..", "motor_model", "dc_motor_5v_yellow.step"))
mo = mo.intersect(cq.Workplane("XY").box(100, 100, 100, centered=(True, True, False)))      # lower stub removed (single-shaft motor)
mo = mo.rotate((0, 0, 0), (0, 0, 1), 180).translate((E.MCX, -(E.PROBE_Y + 40.9), E.MZ0))
MTOP = E.MZ0 + 18.8; T = lambda w: B.place(w, E.MCX, -E.SHAFT_Y, MTOP)
P = {}
P["case_base"] = (mesh_solid(os.path.join(EN, "CASE_BASE.stl")), (0.3, 0.5, 0.75))
P["top_rig_slider"] = (mesh_solid(os.path.join(EN, "TOP_RIG_SLIDER.stl")), (0.88, 0.5, 0.22))
P["bo_motor_UNVERIFIED"] = (mo, (0.95, 0.8, 0.15))
for i, d in enumerate((-E.HOLE_DX, E.HOLE_DX)):
    x, y = E.MCX + d, E.HOLE_Y
    sc = CZ(x, y, 2.8, MTOP + 0.5, MTOP + 2.3).union(CZ(x, y, 1.45, MTOP + 0.5 - 25, MTOP + 0.51))
    P[f"M3x25_clamp{i+1}"] = (sc, (0.72, 0.74, 0.78))
    P[f"M3_washer_clamp{i+1}"] = (CZ(x, y, 3.5, MTOP, MTOP + 0.5).cut(CZ(x, y, 1.6, MTOP - 1, MTOP + 1)), (0.85, 0.86, 0.9))
    P[f"M3_nut_clamp{i+1}"] = (CZ(x, y, 3.2, E.PL0, E.PL0 + 2.4).cut(CZ(x, y, 1.5, E.PL0 - 1, E.PL0 + 4)).intersect(HEX(x, y, 5.5, E.PL0, E.PL0 + 2.4)), (0.7, 0.72, 0.76))
P["gb_frame"] = (T(B.frame()), (0.2, 0.7, 0.4))
P["gb_gear_in"] = (T(B.input_gear(v)), (0.9, 0.2, 0.2)); P["gb_gear_out"] = (T(B.output_gear(v)), (0.9, 0.3, 0.2))
P["gb_load_cap_L3"] = (T(B.load_cap("L3").translate((B.C, 0, B.CAP_Z0))), (0.5, 0.5, 0.9))
asm = cq.Assembly(name=f"machine_ecg_full_rig_{var}")
for n, (w, c) in P.items(): asm.add(w, name=n, color=cq.Color(*c))
step = os.path.join(OUT, f"full_rig_{var}.step"); asm.save(step); print("saved", step, round(os.path.getsize(step) / 1e6, 1), "MB")
comp = cq.Compound.makeCompound([w.val() for w, _ in P.values()])
cq.exporters.export(comp, os.path.join(OUT, f"full_rig_{var}.stl"), tolerance=0.02, angularTolerance=0.2)
bb = comp.BoundingBox(); print("extents x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f" % (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax))
