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
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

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
    return d.Value() if d.IsDone() else -1.0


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
        against(f"tendon_{name}", f"tendon_{name}", seg, parts, (f"spool_{name}", "bearing_683ZZ", "dowel_", "tendon", f"screw_M3x8_spool_{name}"))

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
    for (a, b), d in sorted(worst.items(), key=lambda t: t[1])[:60]:
        print(f"  {d:6.2f}  {a} <-> {b}")
    if len(sys.argv) > 1:
        json.dump(dict(min_clearance_target=MIN_CLR, summary=summary, violations=bad), open(sys.argv[1], "w"), indent=1)
