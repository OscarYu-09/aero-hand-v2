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

from common import CACHE, volume, V
from kin import AXES, ABD_MIN, ABD_MAX, link_transforms, rot

TOL = 1e-3                                   # mm^3
PARTS_DIR = os.path.join(CACHE, "v2parts")
FIST_THUMB = dict(thumb_abd=25, thumb_flex=30, thumb_mcp=40, thumb_ip=40)   # abd relative to STEP pose


def pose_angles(name):
    if name == "rest":                      # pose of the upstream STEP (abd = URDF 55 deg)
        return {}
    if name == "open":                      # flat hand: thumb fully abducted outwards
        return dict(thumb_abd=float(ABD_MIN))
    if name in ("fist", "half"):
        k = 1.0 if name == "fist" else 0.5
        q = {f"{f}_{s}": 90 * k for f in ("index", "middle", "ring", "pinky") for s in ("mcp", "pip", "dip")}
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
def _common(pair):
    i, j = pair
    op = BRepAlgoAPI_Common(_P[i]["shape"].wrapped, _P[j]["shape"].wrapped)
    if not op.IsDone():
        return i, j, -1.0
    return i, j, volume(cq.Shape.cast(op.Shape()))


def overlaps(P, only_relative=False, processes=None):
    """only_relative: skip pairs whose relative position equals the open pose (same link)"""
    global _P
    _P = P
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
    bad = [(P[i]["name"], P[j]["name"], v) for i, j, v in res if v > TOL or v < 0]
    return len(pairs), sorted(bad, key=lambda t: -t[2])


if __name__ == "__main__":
    t0 = time.time()
    name = sys.argv[1]
    meta, parts = load_parts()
    q = pose_angles(name)
    n, bad = overlaps(posed(meta, parts, q), only_relative=bool(q))
    print(f"pose {name}: {len(parts)} parts, {n} candidate pairs, {len(bad)} overlapping, {time.time()-t0:.0f}s")
    for a, b, v in bad[:80]:
        print(f"  {v:10.3f}  {a}  <->  {b}")
    if len(sys.argv) > 2:
        json.dump(dict(pose=name, angles=q, pairs_checked=n, overlaps=bad), open(sys.argv[2], "w"), indent=1)
