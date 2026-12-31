"""Minimum-distance check for everything that moves (target: >= MIN_CLR mm).

Checked
  * the full swept cylinder of each tendon spool against every other part
  * the abduction lever / link over 0..100 deg against every static part
  * the free tendon spans inside the palm against servos and structure
  * servo cases against each other
Functional contacts are excluded by name (a spool and its own servo / screw, linkage pivots,
idler bearings and guide holes, joint mating faces).

usage: python clearance.py [out.json]
"""
import json, os, sys
from multiprocessing import Pool
import numpy as np
import cadquery as cq
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.TopAbs import TopAbs_IN
from OCP.gp import gp_Pnt
from scipy.spatial import cKDTree

from params import *
from common import V, tube
from servos import SERVOS, place
from ds3215 import cyl
from audit import load_parts, posed, bbox
from kin import ABD_MIN, ABD_MAX

MIN_CLR = 1.5
CORD_R = 0.4


def dist(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    if d.IsDone() and d.Value() > 1e-6:
        return d.Value()
    return sampled_dist(a, b)        # OCC also reports 0 for a bogus "inner solution": confirm by sampling


def _surface(shape, per=0.04):
    rng = np.random.default_rng(0)
    v, t = shape.copy().tessellate(0.03, 0.15)
    P = np.array([[p.x, p.y, p.z] for p in v]); T = P[np.array(t)]
    area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1) / 2
    n = np.minimum((area / per).astype(int) + 1, 40000)
    idx = np.repeat(np.arange(len(T)), n); w = rng.dirichlet((1, 1, 1), len(idx))
    return np.vstack([np.einsum("ni,nij->nj", w, T[idx]), P])


def sampled_dist(a, b):
    """surface-to-surface distance from dense samples; 0 if samples of one lie inside the other"""
    A, B = _surface(a), _surface(b)
    d, i = cKDTree(B).query(A)
    if d.min() < 0.1:
        return 0.0
    for pts, solid in ((A, b), (B, a)):
        for s in solid.Solids():
            bb = bbox(s)
            inbox = pts[np.all((pts > bb[0]) & (pts < bb[1]), axis=1)]
            cl = BRepClass3d_SolidClassifier(s.wrapped)
            for p in inbox[:: max(1, len(inbox) // 300)]:
                cl.Perform(gp_Pnt(*map(float, p)), 1e-6)
                if cl.State() == TopAbs_IN:
                    return 0.0
    return float(d.min())


def near(a, b, m):
    return np.all(a[0] < b[1] + m) and np.all(b[0] < a[1] + m)


_JOBS = []                                     # (group, label, moving shape, other shape, other name)


def against(group, label, shape, parts, skip, need=MIN_CLR):
    bb = bbox(shape)
    for p in parts:
        if p["kind"] == "flex" or any(p["name"].startswith(s) for s in skip):
            continue
        if near(bb, p["bb"], need + 1.0):
            _JOBS.append((group, label, shape, p["shape"], p["name"]))


def _work(i):
    group, label, a, b, name = _JOBS[i]
    return group, label, name, dist(a, b)


def run():
    meta, parts = load_parts()
    for p in parts:
        p["bb"] = bbox(p["shape"])
    _JOBS.clear()

    for n in SERVOS:
        if n not in SPOOL:
            continue
        z0 = GROOVE_ABOVE_CASE - SPOOL_H / 2
        sweep = place(cyl(SPOOL[n][1], z0, z0 + SPOOL_H), n)
        against(f"spool_{n}", f"spool_{n}", sweep, parts, (f"spool_{n}", f"DS3215_{n}", f"screw_M3x8_spool_{n}"))

    linkage_skip = ("thumb_abd_lever", "thumb_abd_link", "screw_M3_pivot", "screw_M3x8_abd", "insert_M3_pivot",
                    "dowel_3x10_abd", "dowel_3x14", "DS3215_abd", "thumb_cmc_base")
    for th in range(ABD_MIN, ABD_MAX + 1, 10):
        P = posed(meta, parts, dict(thumb_abd=float(th)))
        static = [dict(p, bb=q["bb"]) for p, q in zip(P, parts) if p["link"] == 0]
        for m in P:
            if m["name"].startswith(("thumb_abd_lever", "thumb_abd_link", "screw_M3_pivot", "screw_M3x8_abd")):
                against(m["name"], f"{m['name']}@{th}", m["shape"], static, linkage_skip)

    for name, path in meta["tendons"].items():
        pts = [np.array(q) for q in path]
        seg = tube([tuple(q) for q in pts], CORD_R)
        guide = {"flex": "thumb_cmc_base", "pull": "thumb_cmc_base"}.get(name, f"{name}_finger_base")     # cord channel
        against(f"tendon_{name}", f"tendon_{name}", seg, parts, (f"spool_{name}", "bearing_683ZZ", "dowel_", "tendon", f"screw_M3x8_spool_{name}", guide))

    cases = [p for p in parts if p["kind"] == "servo"]
    for i, a in enumerate(cases):
        for b in cases[i + 1:]:
            _JOBS.append(("servo_to_servo", a["name"], a["shape"], b["shape"], b["name"]))

    print(len(_JOBS), "distance jobs", flush=True)
    summary, bad = {}, []
    with Pool(os.cpu_count()) as pool:
        for group, label, name, d in pool.imap_unordered(_work, range(len(_JOBS)), chunksize=1):
            if group not in summary or d < summary[group][0]:
                summary[group] = (d, f"{label} / {name}")
            if d < MIN_CLR - 1e-3 and group != "servo_to_servo":
                bad.append(dict(moving=label, other=name, distance=round(d, 3)))
    return summary, bad


def buried_cord(step=0.3):
    """length of each palm cord centreline that lies inside a printed part (the guides included)"""
    meta, parts = load_parts()
    printed = [(p, bbox(p["shape"])) for p in parts if p["kind"] in ("printed", "pad") and not p["name"].startswith("spool_")]
    out = {}
    for name, path in meta["tendons"].items():
        pts = []
        for a, b in zip(path[:-1], path[1:]):
            a, b = np.array(a), np.array(b)
            pts.append(a + np.linspace(0, 1, int(np.linalg.norm(b - a) / step) + 2)[:, None] * (b - a))
        pts = np.vstack(pts)
        for p, (lo, hi) in printed:
            sel = pts[np.all((pts > lo) & (pts < hi), axis=1)]
            n = 0
            for s in p["shape"].Solids():
                cl = BRepClass3d_SolidClassifier(s.wrapped)
                for q in sel:
                    cl.Perform(gp_Pnt(*map(float, q)), 1e-6)
                    n += cl.State() == TopAbs_IN
            if n:
                out[f"{name} in {p['name']}"] = round(n * step, 1)
    return out


if __name__ == "__main__":
    summary, bad = run()
    for k, v in summary.items():
        print(f"  {k:28s} min {v[0]:6.2f}  ({v[1]})")
    worst = {}
    for r in bad:
        key = (r["moving"].split("@")[0], r["other"])
        if key not in worst or r["distance"] < worst[key]:
            worst[key] = r["distance"]
    print(len(worst), "pairs below", MIN_CLR, "mm")
    blocked = buried_cord()
    print("palm cord centreline inside a printed part (mm):", blocked or "none")
    for (a, b), d in sorted(worst.items(), key=lambda t: t[1])[:60]:
        print(f"  {d:6.2f}  {a} <-> {b}")
    if len(sys.argv) > 1:
        json.dump(dict(min_clearance_target=MIN_CLR, summary=summary, violations=bad, buried_cord_mm=blocked), open(sys.argv[1], "w"), indent=1)
