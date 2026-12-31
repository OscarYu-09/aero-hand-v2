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
import numpy as np
import cadquery as cq
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from params import *
from common import V, tube
from servos import SERVOS, place
from ds3215 import cyl
from audit import load_parts, posed, bbox

MIN_CLR = 1.5
CORD_R = 0.4


def dist(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    return d.Value() if d.IsDone() else -1.0


def near(a, b, m):
    return np.all(a[0] < b[1] + m) and np.all(b[0] < a[1] + m)


def against(label, shape, parts, skip, results, need=MIN_CLR):
    bb = bbox(shape); best = (99.0, None)
    for p in parts:
        if p["kind"] == "flex" or any(p["name"].startswith(s) for s in skip):
            continue
        if not near(bb, p["bb"], need):
            continue
        d = dist(shape, p["shape"])
        if d < best[0]:
            best = (d, p["name"])
        if d < need - 1e-3:
            results.append(dict(moving=label, other=p["name"], distance=round(d, 3)))
    return best


def run():
    meta, parts = load_parts()
    for p in parts:
        p["bb"] = bbox(p["shape"])
    bad = []; summary = {}

    for n in SERVOS:
        if n not in SPOOL:
            continue
        z0 = GROOVE_ABOVE_CASE - SPOOL_H / 2
        sweep = place(cyl(SPOOL[n][1], z0, z0 + SPOOL_H), n)
        summary[f"spool_{n}"] = against(f"spool_{n}", sweep, parts, (f"spool_{n}", f"DS3215_{n}", f"screw_M3x8_spool_{n}"), bad)

    linkage_skip = ("thumb_abd_lever", "thumb_abd_link", "screw_M3_pivot", "screw_M3x8_abd", "insert_M3_pivot",
                    "nut_M3_pivot", "spacer_pivot", "DS3215_abd", "thumb_cmc_base")
    for th in range(0, 101, 10):
        P = posed(meta, parts, dict(thumb_abd=float(th)))
        static = [dict(p, bb=q["bb"]) for p, q in zip(P, parts) if p["link"] == 0]
        for m in P:
            if m["name"].startswith(("thumb_abd_lever", "thumb_abd_link", "screw_M3_pivot", "screw_M3x8_abd")):
                b = against(f"{m['name']}@{th}", m["shape"], static, linkage_skip, bad)
                key = m["name"]
                if key not in summary or b[0] < summary[key][0]:
                    summary[key] = b

    for name, path in meta["tendons"].items():
        pts = [np.array(q) for q in path]
        seg = tube([tuple(q) for q in pts], CORD_R)
        skip = (f"spool_{name}", "bearing_683ZZ", "dowel_", "tendon", f"screw_M3x8_spool_{name}")
        summary[f"tendon_{name}"] = against(f"tendon_{name}", seg, parts, skip, bad)

    cases = [p for p in parts if p["kind"] == "servo"]
    m = (99.0, None)
    for i, a in enumerate(cases):
        for b in cases[i + 1:]:
            d = dist(a["shape"], b["shape"])
            if d < m[0]:
                m = (d, f"{a['name']} / {b['name']}")
    summary["servo_to_servo"] = m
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
