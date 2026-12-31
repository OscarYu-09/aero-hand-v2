"""Solid-overlap audit of the built hand.

usage: python audit.py POSE [out.json]      POSE = open | fist | abdNN | half | custom JSON of joint angles
Reports every pair of solids whose boolean common volume exceeds TOL (flexible parts excluded).
"""
import json, os, sys, time
from multiprocessing import Pool
import numpy as np
import cadquery as cq
from OCP.BinTools import BinTools
from OCP.TopoDS import TopoDS_Shape
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.TopTools import TopTools_ListOfShape
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.TopAbs import TopAbs_IN
from OCP.gp import gp_Pnt

from common import CACHE, volume, V
from kin import AXES, ABD_MIN, ABD_MAX, link_transforms, rot

TOL = 1e-3                                   # mm^3
PARTS_DIR = os.path.join(CACHE, "v2parts")
FIST_THUMB = dict(thumb_abd=25, thumb_flex=30, thumb_mcp=40, thumb_ip=40)   # abd relative to STEP pose
# largest interference-free finger flexion (MCP, PIP, DIP): the knuckles bottom out and the
# middle / ring tips reach the palm pad just short of 90 deg
FIST_FINGERS = dict(index=(88, 88, 88), middle=(85, 88, 75), ring=(85, 88, 75), pinky=(88, 88, 88))


def pose_angles(name):
    if name == "rest":                      # pose of the upstream STEP (abd = URDF 55 deg)
        return {}
    if name == "open":                      # flat hand: thumb fully abducted outwards
        return dict(thumb_abd=float(ABD_MIN))
    if name in ("fist", "half"):
        k = 1.0 if name == "fist" else 0.5
        q = {f"{f}_{s}": v * k for f, t in FIST_FINGERS.items() for s, v in zip(("mcp", "pip", "dip"), t)}
        q.update({a: b * k for a, b in FIST_THUMB.items()})
        return q
    if name.startswith("abd"):
        return dict(thumb_abd=float(name[3:]))
    return json.loads(name)


def load_parts():
    meta = json.load(open(os.path.join(PARTS_DIR, "manifest.json")))
    parts = []
    for p in meta["parts"]:
        s = TopoDS_Shape(); BinTools.Read_s(s, os.path.join(PARTS_DIR, p["name"] + ".brep"))
        parts.append(dict(p, shape=cq.Shape.cast(s)))
    return meta, parts


def _turn_spline(servo, M):
    from params import BOSS_H
    from servos import place
    from ds3215 import box
    above = place(box(-15, 15, -15, 15, BOSS_H + 0.01, 30), "abd")
    case = servo.copy().cut(above)
    spline = servo.copy().intersect(above.copy())
    return cq.Compound.makeCompound([case, _moved(spline, M)])


def _moved(s, M):
    from OCP.gp import gp_Trsf
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    t = gp_Trsf(); t.SetValues(*[float(v) for v in M[:3, :].ravel()])
    return cq.Shape.cast(BRepBuilderAPI_Transform(s.wrapped, t, True).Shape())


def posed(meta, parts, q):
    T = link_transforms(q)
    S = np.array(meta["abd"]["S"]); P1 = np.array(meta["abd"]["P1"]); th = q.get("thumb_abd", 0.0)
    a = AXES["thumb_abd"][1]
    T[17] = rot(S, a, th)
    B = np.eye(4); B[:3, 3] = (T[17][:3, :3] @ P1 + T[17][:3, 3]) - P1
    T["bar"] = B
    out = []
    for p in parts:
        M = T[p["link"]]
        s = p["shape"]
        if p["name"] == "DS3215_abd" and th:
            s = _turn_spline(s, T[17])              # the output spline rotates with the lever, the case does not
        if not np.allclose(M, np.eye(4)):
            from OCP.gp import gp_Trsf
            from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
            t = gp_Trsf(); t.SetValues(*[float(v) for v in M[:3, :].ravel()])
            s = cq.Shape.cast(BRepBuilderAPI_Transform(s.wrapped, t, True).Shape())
        out.append(dict(p, shape=s, moved=not np.allclose(M, np.eye(4))))
    return out


def bbox(s):
    b = Bnd_Box(); BRepBndLib.AddOptimal_s(s.wrapped, b, False, False)
    x0, y0, z0, x1, y1, z1 = b.Get()
    return np.array([x0, y0, z0]), np.array([x1, y1, z1])


_P = None
_V = None


def _sampled(a, b, pitch=0.35, cap=400000):
    """fallback when OCC's Common misbehaves: count grid points that lie inside both solids"""
    (a0, a1), (b0, b1) = bbox(a), bbox(b)
    lo, hi = np.maximum(a0, b0), np.minimum(a1, b1)
    if np.any(hi <= lo):
        return 0.0
    pitch = max(pitch, float(np.prod(hi - lo) / cap) ** (1 / 3))
    axes = [np.arange(l + pitch / 2, h, pitch) for l, h in zip(lo, hi)]
    ca = BRepClass3d_SolidClassifier(a.wrapped); cb = BRepClass3d_SolidClassifier(b.wrapped)
    small, large = (ca, cb) if volume(a) < volume(b) else (cb, ca)
    hits = 0
    for x in axes[0]:
        for y in axes[1]:
            for z in axes[2]:
                p = gp_Pnt(float(x), float(y), float(z))
                small.Perform(p, 1e-4)
                if small.State() != TopAbs_IN:
                    continue
                large.Perform(p, 1e-4)
                hits += large.State() == TopAbs_IN
    return hits * pitch ** 3


def common_volume(a, b, va, vb):
    """(overlap volume in mm^3, how it was obtained)"""
    lim = min(va, vb) * 1.001 + 0.5
    for fuzzy in (None, 1e-4, 1e-3):
        op = BRepAlgoAPI_Common()
        ac, bc = a.copy(), b.copy()             # OCC booleans edit their inputs
        la = TopTools_ListOfShape(); la.Append(ac.wrapped)
        lb = TopTools_ListOfShape(); lb.Append(bc.wrapped)
        op.SetArguments(la); op.SetTools(lb)
        if fuzzy:
            op.SetFuzzyValue(fuzzy)
        op.Build()
        if not op.IsDone():
            continue
        r = op.Shape()
        v = 0.0 if r.IsNull() else volume(cq.Shape.cast(r))
        if -TOL <= v <= lim:
            return max(v, 0.0), "exact"
    return _sampled(a, b), "sampled"


def _common(pair):
    i, j = pair
    v, how = common_volume(_P[i]["shape"], _P[j]["shape"], _V[i], _V[j])
    return i, j, v, how


def overlaps(P, only_relative=False, processes=None, notes=None):
    """only_relative: skip pairs whose relative position equals the rest pose (same link)"""
    global _P, _V
    _P = P
    _V = [abs(volume(p["shape"])) for p in P]
    bb = [bbox(p["shape"]) for p in P]
    pairs = []
    for i in range(len(P)):
        if P[i]["kind"] == "flex":
            continue
        for j in range(i + 1, len(P)):
            if P[j]["kind"] == "flex":
                continue
            if only_relative and P[i]["link"] == P[j]["link"]:
                continue
            if np.all(bb[i][0] < bb[j][1] - 1e-4) and np.all(bb[j][0] < bb[i][1] - 1e-4):
                pairs.append((i, j))
    with Pool(processes or os.cpu_count()) as pool:
        res = pool.map(_common, pairs, chunksize=1)
    if notes is not None:
        notes["sampled_pairs"] = [(P[i]["name"], P[j]["name"], v) for i, j, v, how in res if how == "sampled"]
    bad = [(P[i]["name"], P[j]["name"], v) for i, j, v, _ in res if v > TOL]
    return len(pairs), sorted(bad, key=lambda t: -t[2])


if __name__ == "__main__":
    t0 = time.time()
    name = sys.argv[1]
    meta, parts = load_parts()
    q = pose_angles(name)
    notes = {}
    n, bad = overlaps(posed(meta, parts, q), only_relative=bool(q), notes=notes)
    print(f"pose {name}: {len(parts)} parts, {n} candidate pairs, {len(bad)} overlapping, {time.time()-t0:.0f}s")
    for a, b, v in bad[:80]:
        print(f"  {v:10.3f}  {a}  <->  {b}")
    print("pairs where OCC's boolean was unusable and point sampling was used:", len(notes["sampled_pairs"]))
    for a, b, v in notes["sampled_pairs"][:20]:
        print(f"  sampled {v:8.3f}  {a}  <->  {b}")
    if len(sys.argv) > 2:
        json.dump(dict(pose=name, angles=q, pairs_checked=n, overlaps=bad, sampled=notes["sampled_pairs"]), open(sys.argv[2], "w"), indent=1)
