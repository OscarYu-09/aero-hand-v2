"""DS3215 servo model and printed 25T spools / abduction lever.
Local frame: output-shaft axis = +Z through origin, z=0 = case top face,
case long axis along +Y (from -SHAFT_OFF to SV_L-SHAFT_OFF), width along X."""
import math
import cadquery as cq
from params import *

V = cq.Vector

def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))

def cyl(r, z0, z1, x=0.0, y=0.0):
    return cq.Solid.makeCylinder(r, z1 - z0, V(x, y, z0), V(0, 0, 1))

def spline_profile(r_out, r_in, z0, z1, teeth=25):
    pts = []
    for i in range(teeth):
        a = 2 * math.pi * i / teeth; p = 2 * math.pi / teeth
        for f, r in ((0.0, r_in), (0.35, r_out), (0.55, r_out), (0.9, r_in)):
            pts.append(V(r * math.cos(a + f * p), r * math.sin(a + f * p), z0))
    w = cq.Wire.makePolygon(pts + [pts[0]])
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(w), V(0, 0, z1 - z0))

def servo():
    y0, y1 = -SHAFT_OFF, SV_L - SHAFT_OFF
    yc = (y0 + y1) / 2
    zt = -SV_H + TAB_Z
    s = box(-SV_W/2, SV_W/2, y0, y1, -SV_H, 0)
    tabs = box(-SV_W/2, SV_W/2, yc - TAB_L/2, yc + TAB_L/2, zt, zt + TAB_T)
    s = s.fuse(tabs)
    for dy in (-HOLE_DX/2, HOLE_DX/2):
        for dx in (-HOLE_DW/2, HOLE_DW/2):
            s = s.cut(cyl(2.25, zt - 1, zt + TAB_T + 1, dx, yc + dy))
    s = s.fuse(cyl(BOSS_D/2, 0, BOSS_H))
    s = s.fuse(spline_profile(SPL_D/2, SPL_D/2 - 0.28, BOSS_H, BOSS_H + SPL_H))
    s = s.cut(cyl(1.25, BOSS_H + SPL_H - 6.0, BOSS_H + SPL_H + 1))          # M3 tapped output screw
    return s.clean()

def spool(name):
    """Printed tendon spool with female 25T socket, bolted with one M3 screw."""
    r_eff, r_fl = SPOOL[name]
    z0 = GROOVE_ABOVE_CASE - SPOOL_H/2; z1 = GROOVE_ABOVE_CASE + SPOOL_H/2
    r_root = r_eff - 0.4                      # 0.8 mm braided cord: centreline on r_eff
    s = cyl(r_fl, z0, z1)
    groove = cyl(r_fl + 1, z0 + 1.8, z1 - 1.8).cut(cyl(r_root, z0 + 1.8, z1 - 1.8))
    s = s.cut(groove)
    s = s.cut(spline_profile(SPL_D/2 + 0.08, SPL_D/2 - 0.20, z0 - 0.1, BOSS_H + SPL_H + 0.1))
    s = s.cut(cyl(1.7, BOSS_H + SPL_H - 0.1, z1 + 1))                       # M3 clearance
    s = s.cut(cyl(3.2, z1 - 3.2, z1 + 1))                                   # M3 head counterbore
    for sg in (1, -1):                                                      # cord anchor + knot pocket
        d = V(sg, 0, 0)
        s = s.cut(cq.Solid.makeCylinder(0.75, r_root - 4.0, V(sg * 4.5, 0, GROOVE_ABOVE_CASE), d))
        s = s.cut(cyl(2.0, GROOVE_ABOVE_CASE - 1.5, z1 + 1, sg * 5.5, 0))
    return s.clean()

if __name__ == "__main__":
    import os
    os.makedirs("../step", exist_ok=True)
    sv = servo()
    cq.exporters.export(cq.Workplane().add(sv), "../step/DS3215_servo.step")
    bb = sv.BoundingBox()
    print("servo bbox x", round(bb.xlen, 2), "y", round(bb.ylen, 2), "z", round(bb.zlen, 2), "solids", len(sv.Solids()), "valid", sv.isValid())
    for n in ("index", "flex", "pull"):
        sp = spool(n); print(n, "spool OD", round(sp.BoundingBox().xlen, 2), "solids", len(sp.Solids()), "valid", sp.isValid())
    asm = cq.Compound.makeCompound([sv, spool("index")])
    cq.exporters.export(cq.Workplane().add(asm), "../step/DS3215_with_spool.step")
