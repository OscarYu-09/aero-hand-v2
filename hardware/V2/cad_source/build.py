"""Build the complete AERO-HAND V2 right hand (open pose).

Inputs : upstream right-hand STEP (hardware/CAD), upstream_map.json, layout.json, params.py
Outputs: part BREPs + manifest.json in $V2_CACHE/v2parts (consumed by audit.py / export.py)
"""
import json, os, sys, time
import numpy as np
import cadquery as cq
from scipy.spatial import cKDTree

from params import *
from common import *
from servos import *
from envelope import loft
from ds3215 import servo, spool, spline_profile, box as lbox, cyl as lcyl
from kin import AXES, LINK_NAMES, ABD_MAX, ABD_SWEEP_MIN as ABD_MIN, rot

T0 = time.time()
def log(*a):
    print(f"[{time.time()-T0:6.1f}s]", *a, flush=True)

PARTS = []          # name, shape, link, kind
def add(name, shape, link, kind):
    n = name; i = 2
    while any(p["name"] == n for p in PARTS):
        n = f"{name}_{i}"; i += 1
    PARTS.append(dict(name=n, shape=shape, link=link, kind=kind))
    return n

sols = upstream_solids()
MAP = upstream_map()
S = {}
def scaled(k):
    if k not in S:
        S[k] = scale(sols[k])
    return S[k]

def centre_up(k):                      # upstream (unscaled) bbox centre
    bb = sols[k].BoundingBox(); return np.array([bb.center.x, bb.center.y, bb.center.z])

def finger_of_x(x):                    # upstream x
    return min((("index", 23.0), ("middle", 0.0), ("ring", -23.0), ("pinky", -46.0)), key=lambda t: abs(t[1] - x))[0]

def biggest_cyl_axis(shape):
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder
    best = None
    for f in shape.Faces():
        s = BRepAdaptor_Surface(f.wrapped)
        if s.GetType() == GeomAbs_Cylinder:
            d = s.Cylinder().Axis().Direction()
            if best is None or f.Area() > best[0]:
                best = (f.Area(), np.array([d.X(), d.Y(), d.Z()]))
    return best[1]

def principal_axis(shape):
    v, _ = shape.tessellate(0.02, 0.2)
    P = np.array([[p.x, p.y, p.z] for p in v]); c = P.mean(0)
    _, _, vt = np.linalg.svd(P - c, full_matrices=False)
    return vt[0], float(np.ptp((P - c) @ vt[0]))

# ------------------------------------------------------------------ 1. finger / thumb modules
log("scaling finger and thumb modules")
for r in MAP:
    k, cat, g = r["k"], r["cat"], r["g"]
    if g == 17:
        continue
    if cat in ("link", "pad"):
        add(LINK_NAMES[g] + ("_pad" if cat == "pad" else ""), scaled(k), g, "pad" if cat == "pad" else "printed")
    elif cat == "knuckle":
        add(finger_of_x(centre_up(k)[0]) + "_mcp_knuckle", scaled(k), 0, "printed")
    elif cat == "finger_base":
        add(finger_of_x(centre_up(k)[0]) + "_finger_base", scaled(k), 0, "printed")

# ------------------------------------------------------------------ 2. joint hardware (standard parts)
log("joint hardware")
def keep_hw(r):
    k, cat, g = r["k"], r["cat"], r["g"]; c = centre_up(k)
    if g == 17:
        return False
    if cat in ("pin1", "pin2"):
        return g != 0 or c[2] > -32 or k == 262
    if cat == "bearing":
        return g != 0 or k in (183, 185, 187, 27, 115, 273)
    if cat == "screw_m2cs":
        return True
    if cat == "screw_small":
        return g != 0 or (c[1] > 12 and c[2] > -30)
    if cat == "screw_m2":
        return g != 0
    return False

PIN_STD = [(10, 14), (14, 20), (20, 30), (30, 45)]
for r in MAP:
    k, cat, g = r["k"], r["cat"], r["g"]
    if cat == "spring":
        add("spring", scaled(k), g, "flex"); continue
    if not cat.startswith(("pin", "bearing", "screw")) or not keep_hw(r):
        continue
    c = centre_up(k) * SCALE
    if cat in ("pin1", "pin2"):
        a = biggest_cyl_axis(sols[k]); a = a / np.linalg.norm(a)
        v_, _ = sols[k].tessellate(0.02, 0.2); ln = float(np.ptp(np.array([[p.x, p.y, p.z] for p in v_]) @ a))
        length = min(PIN_STD, key=lambda t: abs(t[0] - ln))[1]
        d = (1.0 if cat == "pin1" else 2.0) * SCALE
        add(f"dowel_{d:g}x{length}", cyl_between(c - a * length / 2, c + a * length / 2, d / 2 - 0.01), g, "hardware")
    elif cat == "bearing":
        a = biggest_cyl_axis(sols[k])
        ring = cyl_between(c - a * 1.5, c + a * 1.5, 3.5).cut(cyl_between(c - a * 2, c + a * 2, 1.52))
        add("bearing_683ZZ", ring, g, "hardware")
    else:
        nm = {"screw_small": "screw_M3_selftap", "screw_m2": "screw_M3_flanged", "screw_m2cs": "screw_M3x15_csk"}[cat]
        add(nm, scaled(k), g, "fastener")

# ------------------------------------------------------------------ 3. servos, spools
log("servos and spools")
SV = servo()
SPOOL_SHAPES = {n: spool(n) for n in SPOOL}
for n in SERVOS:
    add(f"DS3215_{n}", place(SV, n), 0, "servo")
    if n != "abd":
        add(f"spool_{n}", place(SPOOL_SHAPES[n], n), 0, "printed")
    # M3 output screw
    top = BOSS_H + SPL_H
    zscrew = GROOVE_ABOVE_CASE + SPOOL_H / 2 - 3.2 if n != "abd" else 2.0
    if n != "abd":
        scr = lcyl(3.0, zscrew, zscrew + 3.0).fuse(lcyl(1.25, top - 5.5, zscrew))
        add(f"screw_M3x8_spool_{n}", place(scr, n), 0, "fastener")
    # 4x M4x10 through the mounting tabs
    zt = -SV_H + TAB_Z
    yc = SV_L / 2 - SHAFT_OFF
    for i, (dx, dy) in enumerate(((a, b) for a in (-HOLE_DW / 2, HOLE_DW / 2) for b in (-HOLE_DX / 2, HOLE_DX / 2))):
        scr = lcyl(3.5, zt + TAB_T, zt + TAB_T + 4.0, dx, yc + dy).fuse(lcyl(2.0, zt + TAB_T - 10.0, zt + TAB_T, dx, yc + dy))
        add(f"screw_M4x10_{n}_{i+1}", place(scr, n), 0, "fastener")

def servo_clearance(n, spool_sweep=True):
    """Solid that no structural part may enter (servo, mounting screws, rotating spool)."""
    yc = SV_L / 2 - SHAFT_OFF; zt = -SV_H + TAB_Z; c = CLR
    s = lbox(-SV_W/2 - c, SV_W/2 + c, -SHAFT_OFF - c, SV_L - SHAFT_OFF + c, -SV_H - c, 0.05)
    s = s.fuse(lbox(-SV_W/2 - c, SV_W/2 + c, yc - TAB_L/2 - c, yc + TAB_L/2 + c, zt, zt + TAB_T + 4.6))
    s = s.fuse(lcyl(BOSS_D/2 + 1.0, 0, BOSS_H + SPL_H + 0.3))
    s = s.fuse(lbox(-5, 5, -SHAFT_OFF - 3.5, -SHAFT_OFF, -SV_H, -SV_H + 7))          # lead exit
    if spool_sweep and n in SPOOL:
        s = s.fuse(lcyl(SPOOL[n][1] + MIN_CLR + 0.1, GROOVE_ABOVE_CASE - SPOOL_H/2 - MIN_CLR - 0.1, GROOVE_ABOVE_CASE + SPOOL_H/2 + MIN_CLR + 0.1))
    return place(s.clean(), n)

CLEAR = {n: servo_clearance(n) for n in SERVOS}

# ------------------------------------------------------------------ 4. thumb abduction lever + link
log("abduction linkage")
# Parallelogram taken from the pins of the upstream STEP: the crank vector (servo axis -> pin 1)
# equals the vector CMC abduction axis -> pin 2 on the thumb CMC base, so the link length equals
# the distance between the two axes. Pin 2, its fork and dowel stay as upstream (x SCALE).
a_ax = AXES["thumb_abd"][1]                       # +angle = opposition
A2pt = AXES["thumb_abd"][0]
ez = -ABD_AXIS_UP
def radial(v):
    return v - ez * (v @ ez)
P2 = np.array([23.48, -26.48, -86.46]) * SCALE
crank = radial(P2 - A2pt)
_, S_abd = pose("abd")
lz = float((P2 - S_abd) @ ez)                     # pin level above the servo case top
P1 = S_abd + crank + ez * lz
p1l = to_local("abd", P1)[:2]
p2l = to_local("abd", P2)[:2]
BAR_Z = (lz - 2.05, lz + 2.05)                    # link: 4.1 thick between two fork lugs
LOW_Z = (2.0, lz - 2.25)                          # lever fork, lower / upper plate
UP_Z = (lz + 2.25, lz + 5.25)
CB_Z = BOSS_H + SPL_H + 2.0                       # screw-head seat
L_AXES = float(np.linalg.norm(radial(A2pt - S_abd)))
L_LINK = float(np.linalg.norm(radial(P2 - P1)))
log("  crank %.2f, axis distance %.2f, link %.2f, pin level %.2f" % (np.linalg.norm(crank), L_AXES, L_LINK, lz))
assert abs(L_AXES - L_LINK) < 0.05, "linkage is not a parallelogram"
gam = []
for th in (ABD_MIN, 0, ABD_MAX):
    c_ = rot(np.zeros(3), a_ax, th)[:3, :3] @ crank; d_ = radial(A2pt - S_abd)
    gam.append(float(np.degrees(np.arccos(c_ @ d_ / np.linalg.norm(c_) / np.linalg.norm(d_)))))
log("  transmission angle at abd min / STEP / max: %s deg" % np.round(gam, 1))

def slot2d(p, q, r_p, r_q, half_w, z0, z1):
    p = np.array(p, float); q = np.array(q, float); d = q - p; L = np.linalg.norm(d); u = d / L
    n = np.array([-u[1], u[0]])
    pts = [p + n * half_w, q + n * half_w, q - n * half_w, p - n * half_w]
    w = cq.Wire.makePolygon([V(x, y, z0) for x, y in pts], close=True)
    s = cq.Solid.extrudeLinear(cq.Face.makeFromWires(w), V(0, 0, z1 - z0))
    return s.fuse(lcyl(r_p, z0, z1, *p)).fuse(lcyl(r_q, z0, z1, *q))

lever = slot2d((0, 0), p1l, 7.5, 5.0, 4.5, *LOW_Z).fuse(slot2d((0, 0), p1l, 7.5, 5.0, 4.5, *UP_Z))
lever = lever.fuse(lcyl(7.5, LOW_Z[0], UP_Z[1]))
lever = lever.cut(spline_profile(SPL_D/2 + 0.08, SPL_D/2 - 0.20, 1.9, BOSS_H + SPL_H + 0.1))
lever = lever.cut(lcyl(1.7, BOSS_H + SPL_H - 0.1, UP_Z[1] + 1))
lever = lever.cut(lcyl(3.2, CB_Z, UP_Z[1] + 1))
lever = lever.cut(lcyl(1.5, LOW_Z[0] - 1, UP_Z[1] + 1, *p1l))                  # pin 1
link = slot2d(p1l, p2l, 4.5, 4.5, 3.0, *BAR_Z)
for p in (p1l, p2l):
    link = link.cut(lcyl(1.5, BAR_Z[0] - 1, BAR_Z[1] + 1, *p))
LEVER_W = place(lever.clean(), "abd"); LINK_W = place(link.clean(), "abd")
add("thumb_abd_lever", LEVER_W, 17, "printed")
add("thumb_abd_link", LINK_W, "bar", "printed")
add("dowel_3x10_abd", place(lcyl(1.49, lz - 4.6, lz + 5.4, *p1l), "abd"), 17, "hardware")
zs = BOSS_H + SPL_H
scr = lcyl(3.0, CB_Z, CB_Z + 3.0).fuse(lcyl(1.25, zs - 5.5, CB_Z))
add("screw_M3x8_abd_lever", place(scr, "abd"), 17, "fastener")

def hull_solid(points, grow=0.6):
    from scipy.spatial import ConvexHull
    from OCP.ShapeFix import ShapeFix_Solid
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Sewing
    from OCP.TopoDS import TopoDS
    pts = np.unique(np.round(points / 1.5) * 1.5, axis=0)
    h = ConvexHull(pts); c = pts[h.vertices].mean(0)
    pts = pts + grow * (pts - c) / np.maximum(np.linalg.norm(pts - c, axis=1), 1e-9)[:, None]
    h = ConvexHull(pts)
    sew = BRepBuilderAPI_Sewing(1e-4)
    for tri in h.simplices:
        sew.Add(cq.Face.makeFromWires(cq.Wire.makePolygon([V(*pts[i]) for i in tri], close=True)).wrapped)
    sew.Perform()
    return cq.Shape.cast(ShapeFix_Solid().SolidFromShell(TopoDS.Shell_s(sew.SewedShape())))

# clearance envelopes of the moving linkage over the whole abduction range
ABD_STEPS = list(range(ABD_MIN, ABD_MAX + 1, 10))
def linkage_sweep():
    m = MIN_CLR + 0.1
    lv = slot2d((0, 0), p1l, 7.5 + m, 5.0 + m, 4.5 + m, LOW_Z[0] - m, UP_Z[1] + m)
    bar = slot2d(p1l, p2l, 4.5 + m, 4.5 + m, 3.0 + m, BAR_Z[0] - m, BAR_Z[1] + m)
    lvw = place(lv.clean(), "abd"); barw = place(bar.clean(), "abd")
    lv_poses, bar_poses = [], []
    for th in ABD_STEPS:
        M = rot(S_abd, a_ax, th)
        p1 = M[:3, :3] @ P1 + M[:3, 3]
        lv_poses.append(lvw.rotate(V(*S_abd), V(*(S_abd + a_ax)), th))
        bar_poses.append(barw.translate(V(*(p1 - P1))))
    return lv_poses, bar_poses

LV_POSES, BAR_POSES = linkage_sweep()
SWEEP_SOLIDS = LV_POSES + BAR_POSES          # exact poses, used for point sampling
def verts(shapes):
    out = []
    for s_ in shapes:
        v, _ = s_.tessellate(0.2, 0.4)
        out += [[q.x, q.y, q.z] for q in v]
    return np.array(out)
# convex hulls of pose groups: one boolean-friendly solid per 50 deg of travel
SWEEP = [hull_solid(verts(group[lo:lo + 6]), grow=0.2) for group in (LV_POSES, BAR_POSES) for lo in (0, 5)]

# thumb CMC base swept over abduction, approximated by faceted convex hulls (keeps booleans fast)
cmc = [p for p in PARTS if p["link"] == 16 and p["kind"] == "printed"]
CMC_SWEEP = []
for p in cmc:
    v, _ = p["shape"].tessellate(0.3, 0.5)
    P = np.array([[q.x, q.y, q.z] for q in v])
    for lo in (ABD_MIN, ABD_MIN + 50):
        cloud = []
        for th in range(lo, lo + 51, 10):
            M = rot(A2pt, a_ax, th); cloud.append(P @ M[:3, :3].T + M[:3, 3])
        CMC_SWEEP.append(hull_solid(np.vstack(cloud), grow=MIN_CLR + 0.1))
log("  CMC sweep hulls", len(CMC_SWEEP), [s.isValid() for s in CMC_SWEEP], [round(volume(s)) for s in CMC_SWEEP])

# ------------------------------------------------------------------ 5. palm tendons and idlers
log("palm tendon routing")
def upstream_tendon_point(k, axis, value, tol=0.5):
    lim = [-500.0, 500.0] * 3; lim[2 * axis] = value - tol; lim[2 * axis + 1] = value + tol
    bb = sols[k].intersect(box(*lim)).BoundingBox()
    return np.array([bb.center.x, bb.center.y, bb.center.z])

def tangent_point(p, c, r, prefer):
    d = p - c; L = np.linalg.norm(d); a = np.arccos(r / L); base = np.arctan2(d[1], d[0])
    cands = [(c + r * np.array([np.cos(base + s * a), np.sin(base + s * a)]), base + s * a) for s in (1, -1)]
    return min(cands, key=lambda q: prefer(q[0]))

TENDONS = {}                  # name -> polyline
IDLERS = []                   # (name, centre, axis)
FINGER_TENDON = {"index": 98, "middle": 137, "ring": 205, "pinky": 289}
for f, k in FINGER_TENDON.items():
    zc_up = -29.0 if f == "pinky" else -16.0
    e = upstream_tendon_point(k, 2, zc_up, 1.0) * SCALE
    z_top = -24.0 if f != "pinky" else -43.5
    z_bend = -33.0 if f != "pinky" else -53.0
    y_t = -11.5 if f != "pinky" else -13.5
    y_b = {"index": -13.5, "middle": -12.5, "ring": -13.8, "pinky": -13.5}[f]   # >= 1.5 mm past servos and spools
    x_f = float(e[0]); P0 = np.array([x_f, y_t, z_top]); P1t = np.array([x_f, y_b, z_bend])
    Sx, Sy, Sz = layout()[f]
    r = SPOOL[f][0]; yg = Sy - GROOVE_ABOVE_CASE
    c2 = np.array([Sx, Sz]); p2 = np.array([x_f, z_bend])
    q, ang = tangent_point(p2, c2, r, lambda q: abs(q[0] - p2[0]) - 0.001 * q[1])
    path = [P0, P1t, np.array([q[0], yg, q[1]])]
    sgn = 1.0 if q[0] >= Sx else -1.0
    for t in np.linspace(0, np.radians(100), 8)[1:]:          # wrap down around the spool
        aa = ang - sgn * t
        path.append(np.array([Sx + r * np.cos(aa), yg, Sz + r * np.sin(aa)]))
    TENDONS[f] = path
    IDLERS.append((f, np.array([x_f, y_b - 3.75, z_bend]), np.array([1.0, 0, 0])))
    log("  %s entry x=%.1f, run angle %.1f deg" % (f, x_f, np.degrees(np.arctan2(np.hypot(q[0]-x_f, yg-y_b), z_bend - q[1]))))

def horizontal_wrap(name, entry):
    Sx, Sy, Sz = layout()[name]; r = SPOOL[name][0]; zg = Sz + GROOVE_ABOVE_CASE
    c2 = np.array([Sx, Sy]); p2 = np.array(entry[:2])
    q, ang = tangent_point(p2, c2, r, lambda q: -q[0])
    pts = [np.array([q[0], q[1], zg])]
    u, w = q - c2, p2 - q
    sgn = 1.0 if u[0] * w[1] - u[1] * w[0] > 0 else -1.0
    for t in np.linspace(0, np.radians(100), 8)[1:]:
        aa = ang - sgn * t
        pts.insert(0, np.array([Sx + r * np.cos(aa), Sy + r * np.sin(aa), zg]))
    return pts

# CMC flex: straight from spool to the upstream idler on the A2 axis
entry = np.array([24.0, -21.75, -113.4])
TENDONS["flex"] = horizontal_wrap("flex", entry) + [entry]
# thumb pull: spool -> palm idler -> upstream idler on the A2 axis
entry = np.array([30.5, -21.75, -130.6])
G1 = np.array([7.5, -18.5, layout()["pull"][2] + GROOVE_ABOVE_CASE - 1.0])   # x: cord >= 1.5 mm from DS3215_flex and insert_M4_middle
TENDONS["pull"] = horizontal_wrap("pull", G1) + [G1, entry]
d1 = G1 - TENDONS["pull"][-3]; d2 = entry - G1
d1 /= np.linalg.norm(d1); d2 /= np.linalg.norm(d2)
ax = np.cross(d1, d2); ax /= np.linalg.norm(ax)
inward = d2 - d1; inward /= np.linalg.norm(inward)
IDLERS.append(("pull", G1 + inward * 3.75, ax))

TUNNEL_R = CORD_R + MIN_CLR
TUNNELS = {n: tube([tuple(p) for p in path], TUNNEL_R) for n, path in TENDONS.items()}
for n, path in TENDONS.items():
    add(f"tendon_palm_{n}", compound([cyl_between(a, b, CORD_R) for a, b in zip(path[:-1], path[1:]) if np.linalg.norm(b - a) > 0.05]), 0, "flex")

# upstream tendon segments outside the palm, scaled
log("scaled finger/thumb tendon segments")
for r in MAP:
    if r["cat"] != "tendon":
        continue
    k = r["k"]; s = scaled(k)
    if k in (98, 137, 205):   s = s.intersect(box(-200, 200, -200, 200, -24.0, 300))
    elif k == 289:            s = s.intersect(box(-200, 200, -200, 200, -43.5, 300))
    elif k in (207, 258):     s = s.intersect(box(-200, 300, -300, -21.75, -300, 100))
    for sub in s.Solids():
        add("tendon_link", sub, r["g"], "flex")

for name, c, a in IDLERS:
    add(f"bearing_683ZZ_idler_{name}", cyl_between(c - a * 1.5, c + a * 1.5, 3.5).cut(cyl_between(c - a * 2, c + a * 2, 1.5)), 0, "hardware")
    add(f"dowel_3x10_idler_{name}", cyl_between(c - a * 5, c + a * 5, 1.5), 0, "hardware")

# ------------------------------------------------------------------ 6. keep-out tests
thumb_pts = []
for p in PARTS:
    if p["link"] == 16 and p["kind"] == "printed":
        v, _ = p["shape"].tessellate(0.3, 0.5)
        P = np.array([[q.x, q.y, q.z] for q in v])
        for th in ABD_STEPS:
            M = rot(A2pt, a_ax, th); thumb_pts.append(P @ M[:3, :3].T + M[:3, 3])
thumb_tree = cKDTree(np.vstack(thumb_pts))
lever_pts = []
for s in SWEEP_SOLIDS:
    v, t = s.tessellate(0.5, 0.5)
    P = np.array([[q.x, q.y, q.z] for q in v]); tri = P[np.array(t)]
    w = np.random.default_rng(0).dirichlet((1, 1, 1), (len(tri), 12))
    lever_pts.append(np.einsum("nkj,njc->nkc", w, tri).reshape(-1, 3))
lever_tree = cKDTree(np.vstack(lever_pts))

def blocked(P, margin=0.6):
    """boolean mask: points that fall inside a servo / spool / screw-head envelope"""
    hit = np.zeros(len(P), bool)
    for n in SERVOS:
        R, o = pose(n); L = (P - o) @ R
        x, y, z = L[:, 0], L[:, 1], L[:, 2]
        yc = SV_L/2 - SHAFT_OFF; zt = -SV_H + TAB_Z; m = CLR + margin
        hit |= (abs(x) < SV_W/2 + m) & (y > -SHAFT_OFF - m) & (y < SV_L - SHAFT_OFF + m) & (z > -SV_H - m) & (z < m)
        hit |= (abs(x) < SV_W/2 + m) & (abs(y - yc) < TAB_L/2 + m) & (z > zt - margin) & (z < zt + TAB_T + 4.6 + margin)
        hit |= (x*x + y*y < (BOSS_D/2 + 1 + margin)**2) & (z > -1) & (z < BOSS_H + SPL_H + 1)
        if n in SPOOL:
            hit |= (x*x + y*y < (SPOOL[n][1] + MIN_CLR + margin)**2) & (abs(z - GROOVE_ABOVE_CASE) < SPOOL_H/2 + MIN_CLR + margin)
    for path in TENDONS.values():
        for a, b in zip(path[:-1], path[1:]):
            d = b - a; L2 = d @ d
            if L2 < 1e-6: continue
            t = np.clip((P - a) @ d / L2, 0, 1)
            hit |= np.linalg.norm(P - a - t[:, None] * d, axis=1) < TUNNEL_R + margin
    for name, c, a in IDLERS:
        d = P - c; al = d @ a
        hit |= (abs(al) < 5.5 + margin) & (np.linalg.norm(d - al[:, None] * a, axis=1) < 4.0 + margin)
    dd, _ = thumb_tree.query(P, distance_upper_bound=1.6); hit |= np.isfinite(dd)
    dd, _ = lever_tree.query(P, distance_upper_bound=1.2); hit |= np.isfinite(dd)
    return hit

# ------------------------------------------------------------------ 7. palm cavity
log("lofting palm envelope")
Z_TOP = -34.0
cavity = loft(WALL, -156.0, Z_TOP)
outer = loft(0.4, -158.4, Z_TOP + 4)
A2pin_c = np.array([20.571, -14.5, -80.525]) * SCALE
a2u = ABD_AXIS_UP
keep_a2 = cyl_between(A2pin_c - a2u * 33, A2pin_c + a2u * 33, 12.0)
keep_pinky = box(-85, -54, -24, 7, -60, -28)
keep_base = box(-90, 70, -16, 40, -40, Z_TOP + 1)        # dorsal anchors of the MCP knuckles
KEEPS = [keep_a2, keep_pinky]

def rib_grid(y0, y1):
    slabs = [box(x - RIB_T/2, x + RIB_T/2, y0, y1, -160, Z_TOP - 2) for x in np.arange(-66, 50, RIB_PITCH_X)]
    slabs += [box(-90, 70, y0, y1, z - RIB_T/2, z + RIB_T/2) for z in np.arange(-138, -40, RIB_PITCH_Z)]
    return slabs[0].fuse(*slabs[1:])

def hollow(shape, label, cav=None):
    """remove the palm cavity from a scaled upstream shell but keep the functional regions"""
    r = shape.cut(cavity if cav is None else cav)
    for i, k in enumerate(KEEPS):
        part = shape.intersect(k)
        if volume(part) > 1.0:
            r = r.fuse(part)
    log(f"  {label}: {volume(shape):.0f} -> {volume(r):.0f} mm3")
    return r
log("  cavity valid", cavity.isValid(), "volume", round(volume(cavity)))

_MESH = {}
def y_hits(solid, x, z):
    """y coordinates where the line (x, *, z) crosses the solid's surface (tessellated)"""
    key = id(solid)
    if key not in _MESH:
        v, t = solid.tessellate(0.1, 0.3)
        P = np.array([[p.x, p.y, p.z] for p in v]); _MESH[key] = (solid, P[np.array(t)])
    T = _MESH[key][1]
    q = np.array([x + 0.0137, z + 0.0091])
    a, b, c = T[:, 0][:, [0, 2]], T[:, 1][:, [0, 2]], T[:, 2][:, [0, 2]]
    m = (np.minimum(np.minimum(a, b), c) <= q).all(1) & (np.maximum(np.maximum(a, b), c) >= q).all(1)
    a, b, c = a[m], b[m], c[m]; Y = T[m][:, :, 1]
    v0, v1, v2 = b - a, c - a, q - a
    den = v0[:, 0] * v1[:, 1] - v1[:, 0] * v0[:, 1]
    ok = np.abs(den) > 1e-12
    u = np.where(ok, (v2[:, 0] * v1[:, 1] - v1[:, 0] * v2[:, 1]) / np.where(ok, den, 1), -1)
    w = np.where(ok, (v0[:, 0] * v2[:, 1] - v2[:, 0] * v0[:, 1]) / np.where(ok, den, 1), -1)
    ins = ok & (u >= 0) & (w >= 0) & (u + w <= 1)
    ys = np.sort(Y[ins, 0] + u[ins] * (Y[ins, 1] - Y[ins, 0]) + w[ins] * (Y[ins, 2] - Y[ins, 0]))
    return ys[np.concatenate(([True], np.diff(ys) > 1e-4))] if len(ys) else ys

def inside_solid(solid, pts):
    return np.array([(y_hits(solid, p[0], p[2]) < p[1]).sum() % 2 == 1 for p in pts])

UPSTREAM_BORES = [(-44.21, -84.0, 4.0), (27.3, -26.71, 3.25), (-49.96, -37.82, 3.25), (35.45, -56.42, 3.0)]   # x, z, r

def plugged(shape, side):
    """close the old front-to-back screw bores (side +1 dorsal shell, -1 palmar shell)"""
    for x, z, r in UPSTREAM_BORES:
        x, z, r = x * SCALE, z * SCALE, r * SCALE + 0.3
        ys = []
        for th in np.linspace(0, 2 * np.pi, 8, endpoint=False):
            h = y_hits(shape, x + (r + 0.6) * np.cos(th), z + (r + 0.6) * np.sin(th))
            if len(h):
                ys.append(h[-1] if side > 0 else h[0])
        if len(ys) < 5:
            log("    plug skipped at", (round(x, 1), round(z, 1))); continue
        y_out = float(np.median(ys))
        y_in = 0.0 if side > 0 else -3.0
        # OCC can return an invalid solid when a plug grazes existing edges: nudge until it is clean
        for dr, dy, dout in ((0, 0, 0.1), (0.2, 0.3, 0.6), (0.4, 0.6, 0.35), (-0.25, 1.1, 0.2), (0.65, 0.15, 0.8)):
            y0, y1 = sorted((y_in + side * dy, y_out - side * dout))
            trial = shape.fuse(cyl_between((x, y0, z), (x, y1, z), r + dr))
            if is_valid(trial):
                shape = trial; break
        else:
            log("    plug not possible at", (round(x, 1), round(z, 1)))
    return shape

def main_solids(shape, min_vol=250.0):
    ss = sorted(solids_of(shape, min_vol), key=volume, reverse=True)
    return ss

palm_tools = [CLEAR[n] for n in SERVOS] + list(TUNNELS.values()) + SWEEP   # scaled upstream walls already clear the CMC base
idler_voids = [cyl_between(c - a * 2.0, c + a * 2.0, 4.3) for _, c, a in IDLERS]
idler_voids += [cyl_between(c - a * 5.0, c + a * 5.0, 1.55) for _, c, a in IDLERS]
link_voids = []
# fixed parts that must be seated in the shell
seated = [p["shape"] for p in PARTS if p["link"] == 0 and p["kind"] in ("printed", "hardware", "fastener")
          and not p["name"].startswith(("spool_", "screw_M4x10", "screw_M3x8"))]

log("hollowing the palm shells")
# 1.6 mm dorsal ribs are *left standing* when the cavity is removed (fusing separate rib solids into the
# shell afterwards produced non-manifold edges and broke every later boolean)
rib_zone = rib_grid(6.0, 45.0).intersect(loft(-1.0, -157.0, Z_TOP + 1).cut(loft(WALL + RIB_H, -154.0, Z_TOP - 2)))
REAR_WALL = hollow(plugged(scaled(161), +1), "rear", cavity.cut(rib_zone))
log("  rear wall valid", is_valid(REAR_WALL))
# the palmar shell is already a ~2 mm skin under the silicone pad, so it is not hollowed; anything
# of it that would touch a servo, spool or tendon is removed by the keep-out envelopes below
FRONT_WALL = plugged(scaled(168), -1)
log("  front: %.0f mm3 (not hollowed), valid %s" % (volume(FRONT_WALL), is_valid(FRONT_WALL)))

# ------------------------------------------------------------------ 8. boss placement
def sample_cyl(p0, p1, r, step=2.0):
    p0 = np.array(p0, float); p1 = np.array(p1, float); d = p1 - p0; L = np.linalg.norm(d); d /= L
    u = np.cross(d, [0, 0, 1.0]) if abs(d[2]) < 0.9 else np.cross(d, [1.0, 0, 0]); u /= np.linalg.norm(u); w = np.cross(d, u)
    pts = []
    for t in np.arange(0, L + 0.01, step):
        for rr in (0.0, r * 0.6, r):
            for th in np.linspace(0, 2 * np.pi, 12, endpoint=False):
                pts.append(p0 + d * t + rr * (np.cos(th) * u + np.sin(th) * w))
    return np.array(pts)

def y_span(solid, x, z):
    ys = y_hits(solid, x, z)
    return (ys[0], ys[-1]) if len(ys) >= 2 else None

seated_pts = []
for s in seated:
    bb = s.BoundingBox()
    seated_pts.append((np.array([bb.xmin, bb.ymin, bb.zmin]), np.array([bb.xmax, bb.ymax, bb.zmax])))
def near_seated(P, m=0.8):
    hit = np.zeros(len(P), bool)
    for lo, hi in seated_pts:
        hit |= np.all((P > lo - m) & (P < hi + m), axis=1)
    return hit

def spread(cands, n):
    """farthest-point selection"""
    if len(cands) <= n:
        return cands
    P = np.array([c[:2] for c in cands], float)
    chosen = [int(np.argmax(np.linalg.norm(P - P.mean(0), axis=1)))]
    while len(chosen) < n:
        d = np.min([np.linalg.norm(P - P[i], axis=1) for i in chosen], axis=0)
        chosen.append(int(np.argmax(d)))
    return [cands[i] for i in chosen]

for _k in KEEPS:
    _bb = _k.BoundingBox()
    seated_pts.append((np.array([_bb.xmin, _bb.ymin, _bb.zmin]), np.array([_bb.xmax, _bb.ymax, _bb.zmax])))

PARTING_Y = -3.0
log("placing front-to-back shell screws (M4)")
cands = []
for z in np.arange(-146, -42, 4.0):
    for x in np.arange(-74, 56, 3.0):
        span = y_span(cavity, x, z)
        if span is None or span[1] < 14 or span[0] > -12:
            continue
        P = sample_cyl((x, span[0] - 0.5, z), (x, span[1] + 0.5, z), 5.2)
        if blocked(P, 0.3).any() or near_seated(P).any():
            continue
        cands.append((float(x), float(z), span))
SHELL_SCREWS = spread(cands, 6)
log("  candidates", len(cands), "chosen", [(x, z) for x, z, _ in SHELL_SCREWS])
for x, z, _ in SHELL_SCREWS:      # keep later chassis pillars away from these
    seated_pts.append((np.array([x - 5.5, -45, z - 5.5]), np.array([x + 5.5, 45, z + 5.5])))

# ------------------------------------------------------------------ 9. servo chassis (finger plate + thumb sled)
log("finger servo plate")
L = layout()
PLATE_Y = (1.0, 9.0)
fp = None
for f in FINGERS:
    x, _, z = L[f]
    b = box(x - 14.5, x + 14.5, PLATE_Y[0], PLATE_Y[1], z - 24.0, z + 45.0)
    fp = b if fp is None else fp.fuse(b)
fp = fp.clean().intersect(loft(WALL + 0.3, -156.0, Z_TOP))
fp = cut_all(fp, [REAR_WALL, FRONT_WALL], "plate/walls")

def tab_inserts(n, depth=8.0, d=5.6):
    zt = -SV_H + TAB_Z; yc = SV_L/2 - SHAFT_OFF
    return [place(lcyl(d/2, zt - depth, zt + 0.1, dx, yc + dy), n)
            for dx in (-HOLE_DW/2, HOLE_DW/2) for dy in (-HOLE_DX/2, HOLE_DX/2)]

def insert_body(p, axis, name, link=0, od=5.2, length=6.0):      # od = printed hole for a 5.6 mm knurl
    p = np.array(p, float); a = np.array(axis, float)
    ring = cyl_between(p, p + a * length, od/2).cut(cyl_between(p - a, p + a * (length + 1), 2.0))
    add(name, ring, link, "hardware")

for n in SERVOS:
    zt = -SV_H + TAB_Z; yc = SV_L/2 - SHAFT_OFF
    R, o = pose(n)
    for dx in (-HOLE_DW/2, HOLE_DW/2):
        for dy in (-HOLE_DX/2, HOLE_DX/2):
            insert_body(to_world(n, (dx, yc + dy, zt)), -R[:, 2], f"insert_M4_{n}")

def chassis_pillars(part_pts_fn, y_back, label, n=4, xr=(-70, 52), zr=(-150, -40), r=5.2):
    out = []; stats = [0, 0, 0, 0, 0]
    for z in np.arange(zr[0], zr[1], 1.5):
        for x in np.arange(xr[0], xr[1], 2.0):
            if not part_pts_fn(x, z):
                continue
            stats[0] += 1
            span = y_span(cavity, x, z)
            if span is None or span[1] < y_back + 3:
                continue
            stats[1] += 1
            P = sample_cyl((x, y_back + 0.2, z), (x, span[1] + 0.5, z), r)
            if blocked(P, 0.2).any():
                continue
            stats[2] += 1
            if near_seated(P, 0.3).any():
                continue
            stats[3] += 1
            H = sample_cyl((x, y_back - 7.5, z), (x, y_back, z), 2.8)
            if blocked(H, 0.1).any():
                continue
            out.append((float(x), float(z), span))
    ch = spread(out, n)
    log(f"  {label} pillars: stages {stats}, {len(out)} candidates, chosen", [(x, z) for x, z, _ in ch])
    for x, z, _ in ch:
        seated_pts.append((np.array([x - r, y_back, z - r]), np.array([x + r, 45, z + r])))
    return ch

def plate_has(x, z):
    return inside_solid(fp, [(x + dx, (PLATE_Y[0] + PLATE_Y[1]) / 2, z + dz) for dx, dz in ((0, 0), (3.5, 0), (-3.5, 0), (0, 3.5), (0, -3.5))]).all()

cut_tools = []
for n in SERVOS:
    R, o = pose(n)
    cut_tools.append(servo_clearance(n))
for n in SERVOS:
    cut_tools += tab_inserts(n)
for x, z, _ in SHELL_SCREWS:
    cut_tools.append(cyl_between((x, -12.0, z), (x, 15.0, z), 2.6))
    cut_tools.append(cyl_between((x, 9.5, z), (x, 15.0, z), 4.2))
    cut_tools.append(cyl_between((x, PARTING_Y - 6.5, z), (x, PARTING_Y, z), 2.9))
cut_tools += [p["shape"] for p in PARTS if p["name"].startswith("screw_M4x10_")]
fp = cut_all(fp, cut_tools)
fp = cut_all(fp, list(TUNNELS.values()) + SWEEP + CMC_SWEEP + idler_voids)
fp = cut_all(fp, [s for s in seated])
FP_PILLARS = chassis_pillars(plate_has, PLATE_Y[1], "finger plate", 4, r=4.6)
for x, z, _ in FP_PILLARS:
    fp = fp.cut(cyl_between((x, PLATE_Y[0] + 1.0, z), (x, PLATE_Y[1] + 0.1, z), 2.8))

log("thumb servo sled")
DECK = 8.0
WEB_Y = (24.0, 30.0)
sled = None
def fuse(a, b):
    return b if a is None else a.fuse(b)
for n in ("flex", "pull", "abd"):
    zt = -SV_H + TAB_Z
    yc = SV_L/2 - SHAFT_OFF
    deck = lbox(-SV_W/2 - 4, SV_W/2 + 4, yc - TAB_L/2 - 5, yc + TAB_L/2 + 5, zt - DECK, zt)
    sled = fuse(sled, place(deck, n))
# web on the dorsal side and ribs joining the three decks to it
sled = fuse(sled, box(-52, 40, WEB_Y[0], WEB_Y[1], -142, -106))
for n, x0, x1 in (("flex", 6.0, 30.0), ("pull", -44.0, -20.0), ("abd", -48.0, -30.0)):
    R, o = pose(n)
    zc = float(to_world(n, (0, SV_L/2 - SHAFT_OFF, -SV_H + TAB_Z - DECK/2))[2])
    sled = sled.fuse(box(x0, x1, o[1] + (8.0 if n != "abd" else 6.0), WEB_Y[1] - 0.5, zc - DECK/2, zc + DECK/2))
# clevis for the thumb-pull palm idler
_, gc, ga = [i for i in IDLERS if i[0] == "pull"][0]
clevis = cyl_between(gc - ga * 4.8, gc + ga * 4.8, 4.0)
arm = tube([tuple(gc + ga * 3.4), tuple(gc + ga * 3.4 + np.array([0, 0, -18.0]))], 2.0)
clevis = clevis.fuse(arm).fuse(tube([tuple(gc - ga * 3.4), tuple(gc - ga * 3.4 + np.array([0, 0, -18.0]))], 2.0))
sled = sled.fuse(clevis)
sled = sled.clean().intersect(loft(WALL + 0.3, -156.0, Z_TOP))
sled = cut_all(sled, [REAR_WALL, FRONT_WALL], "sled/walls")
sled = cut_all(sled, CMC_SWEEP, "sled/cmc")
# thumb pivot support taken from the upstream servo frame (A2 axis bosses)
a2_support = scaled(261).intersect(cyl_between(A2pin_c - a2u * 30, A2pin_c + a2u * 30, 11.0))
for s in solids_of(a2_support, 80):
    sled = sled.fuse(s)
log("  A2 support volume", round(volume(a2_support)))
sled = cut_all(sled, cut_tools)
sled = cut_all(sled, [TUNNELS[n] for n in TUNNELS] + SWEEP + idler_voids)
sled = cut_all(sled, seated)
sled = sled.cut(fp)

def web_has(x, z):
    return inside_solid(sled, [(x + dx, (WEB_Y[0] + WEB_Y[1]) / 2, z + dz) for dx, dz in ((0, 0), (3, 0), (-3, 0), (0, 3), (0, -3))]).all()
SL_PILLARS = chassis_pillars(web_has, WEB_Y[1], "thumb sled", 3, xr=(-50, 39), zr=(-142, -104))
for x, z, _ in SL_PILLARS:
    sled = sled.cut(cyl_between((x, WEB_Y[0] - 0.5, z), (x, WEB_Y[1] + 0.1, z), 2.8))

fp_solids = main_solids(fp); sled_solids = main_solids(sled)
log("  finger plate solids", [round(volume(s)) for s in fp_solids], " sled solids", [round(volume(s)) for s in sled_solids])
for i, s in enumerate(fp_solids):
    add("chassis_finger_plate", s, 0, "printed")
for i, s in enumerate(sled_solids):
    add("chassis_thumb_sled", s, 0, "printed")
CHASSIS = fp_solids + sled_solids

# ------------------------------------------------------------------ 10. palm shells
import common as _common
_common.LOG = log
log("rear (dorsal) shell")
rear = REAR_WALL
rear = cut_all(rear, palm_tools + idler_voids, "rear")
log("  rear after keep-outs: valid", is_valid(rear), round(volume(rear)))
def boss_y(x, z, y0, y1, r=5.0):
    return cyl_between((x, y0, z), (x, y1, z), r).intersect(outer)

adds = []
for x, z, _ in SHELL_SCREWS:
    adds.append(boss_y(x, z, PARTING_Y, 48.0))
for x, z, _ in FP_PILLARS:
    adds.append(boss_y(x, z, PLATE_Y[1], 48.0, 4.6))
for x, z, _ in SL_PILLARS:
    adds.append(boss_y(x, z, WEB_Y[1], 48.0, 5.2))
for b in adds:
    rear = fuse_valid(rear, cut_all(b, CHASSIS, "rear boss trim"), "rear boss")
log("  rear with bosses: valid", is_valid(rear), round(volume(rear)))
rear = cut_all(rear, [CLEAR[n] for n in SERVOS] + SWEEP, "rear2")
log("  rear after boss keep-outs: valid", is_valid(rear), round(volume(rear)))
# screw holes: counterbore from the back of the hand
def back_screw(x, z, head_y, tip_y, name):
    add(name, cyl_between((x, head_y, z), (x, head_y + 4.0, z), 3.5).fuse(cyl_between((x, tip_y, z), (x, head_y, z), 2.0)), 0, "fastener")
for x, z, span in SHELL_SCREWS:
    rear = cut_all(rear, [cyl_between((x, PARTING_Y - 1, z), (x, 48, z), 2.25), cyl_between((x, 10.0, z), (x, 48, z), 4.0)], "shell screw")
    back_screw(x, z, 10.0, -10.0, "screw_M4x20_shell")
    insert_body((x, PARTING_Y, z), (0, -1, 0), "insert_M4_shell")
for pillars, yb, nm, head in ((FP_PILLARS, PLATE_Y[1], "screw_M4x12_fingerplate", 15.0), (SL_PILLARS, WEB_Y[1], "screw_M4x10_sled", 34.0)):
    for x, z, span in pillars:
        hy = min(head, span[1] - 1.0) if nm.endswith("sled") else head
        rear = cut_all(rear, [cyl_between((x, yb - 1, z), (x, 48, z), 2.25), cyl_between((x, hy, z), (x, 48, z), 4.0)], "chassis screw")
        back_screw(x, z, hy, yb - 6.0, nm)
        insert_body((x, yb, z), (0, -1, 0), "insert_M4_chassis")

LATE = [p["shape"] for p in PARTS if p["link"] == 0 and p["name"].startswith(("insert_M4_", "screw_M4x"))]
rear = cut_all(rear, LATE, "rear3")
log("  rear after screws: valid", is_valid(rear), round(volume(rear)))
rs = main_solids(rear, 400)
log("  rear solids", [round(volume(s)) for s in rs])
for s in rs:
    add("palm_rear_shell", s, 0, "printed")

log("front (palmar) shell")
front = FRONT_WALL
front = cut_all(front, palm_tools, "front")
log("  front volume", round(volume(front)), "solids", [round(volume(x)) for x in front.Solids()])
adds = [boss_y(x, z, -48.0, PARTING_Y) for x, z, _ in SHELL_SCREWS]
# clevises that carry the four finger tendon idlers, grown from the palmar wall
for name, c, a in IDLERS:
    if name == "pull":
        continue
    cl = box(c[0] - 4.8, c[0] + 4.8, -48.0, c[1] + 2.2, c[2] - 3.6, c[2] + 3.6).intersect(outer)
    adds.append(cl.cut(box(c[0] - 1.7, c[0] + 1.7, c[1] - 4.2, c[1] + 5, c[2] - 6, c[2] + 6)))
for b in adds:
    front = fuse_valid(front, b, "front boss")
log("  front with bosses: valid", is_valid(front), round(volume(front)))
front = cut_all(front, [CLEAR[n] for n in SERVOS] + SWEEP + list(TUNNELS.values()) + idler_voids, "front2")
for x, z, _ in SHELL_SCREWS:
    front = cut_all(front, [cyl_between((x, PARTING_Y + 1, z), (x, PARTING_Y - 8.0, z), 2.8), cyl_between((x, PARTING_Y - 8.0, z), (x, PARTING_Y - 11, z), 2.2)], "front screw")
front = cut_all(front, seated + CHASSIS + LATE + rs, "front3")
fs = main_solids(front, 400)
log("  front solids", [round(volume(s)) for s in fs])
for s in fs:
    add("palm_front_shell", s, 0, "printed")

log("palm silicone pad")
pad = scaled(58)
pad = cut_all(pad, [CLEAR[n] for n in SERVOS] + SWEEP + CMC_SWEEP)
pad = cut_all(pad, fs + rs, "pad")
for s in main_solids(pad, 200):
    add("palm_pad", s, 0, "pad")

# ------------------------------------------------------------------ 11. save the state before print compensation
import fdm
meta = dict(abd=dict(S=S_abd.tolist(), P1=P1.tolist()), tendons={k: [list(map(float, q)) for q in v] for k, v in TENDONS.items()},
            idlers=[(n, c.tolist(), a.tolist()) for n, c, a in IDLERS],
            screws=dict(shell=[(x, z) for x, z, _ in SHELL_SCREWS], finger_plate=[(x, z) for x, z, _ in FP_PILLARS], sled=[(x, z) for x, z, _ in SL_PILLARS]))
fdm.save(os.path.join(CACHE, "pre_fdm"), PARTS, meta)
log("saved pre-FDM state,", len(PARTS), "parts")
if not os.environ.get("V2_SKIP_FDM"):
    fdm.run_stage(log)
