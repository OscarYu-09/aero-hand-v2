"""Range of motion, one digit at a time: every other digit stays in the full-extension pose and each
sample is checked with the exact solid-overlap test used by audit.py.

usage: python rom.py                       writes ../rom.json
"""
import json, multiprocessing, os
from multiprocessing import Pool
import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

import audit
from audit import load_parts, posed
from kin import link_transforms
from common import volume
from params import SCALE, SPOOL
from handmodel import FINGERS, MCP_C, PIP_C, DIP_C, internal

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rom.json")
SCALE_T = SCALE
R_SPOOL = dict(finger=SPOOL["index"][0], flex=SPOOL["flex"][0], pull=SPOOL["pull"][0])
NEUTRAL = dict(thumb=(10, 0, 0), **{f: (0, 0) for f in FINGERS})


def servo_deg(pose):
    """servo rotation from the zero of each cord (deg); thumb abduction is 1:1 through the parallelogram"""
    abd, fl, th = pose["thumb"]
    out = dict(thumb_abd=abd, thumb_flex=SCALE_T * (2.5 * abd + 12.4931 * fl) / R_SPOOL["flex"],
               thumb_pull=SCALE_T * (2.5 * abd - 2.5 * fl + (9.4372 + 12.5) * th) / R_SPOOL["pull"])
    for f in FINGERS:
        m, p = pose[f]
        out[f] = SCALE_T * (MCP_C * m + (PIP_C + DIP_C) * p) / R_SPOOL["finger"]
    return {k: round(float(v), 1) for k, v in out.items()}


def quick_box(shape):
    b = Bnd_Box(); BRepBndLib.Add_s(shape.wrapped, b, True)          # fast, slightly generous
    x0, y0, z0, x1, y1, z1 = b.Get()
    return np.array([x0, y0, z0]), np.array([x1, y1, z1])


_vol, _box = {}, {}
BOOL_TIMEOUT = 90          # s without any boolean finishing


def pose_overlap(meta, parts, pool_unused, pose, base=NEUTRAL, first=False):
    """solid pairs that overlap among those whose relative position differs from the neutral pose"""
    q, q0 = internal(pose), internal(base)
    P = posed(meta, parts, q)
    T, T0 = link_transforms(q), link_transforms(q0)
    turned = abs(q["thumb_abd"] - q0["thumb_abd"]) > 1e-9

    def has_moved(link, name):
        if link in (17, "bar") or name == "DS3215_abd":
            return turned
        return not np.allclose(T[link], T0[link])

    moved = [has_moved(p["link"], p["name"]) for p in P]
    bb = []
    for p, m, rest in zip(P, moved, parts):
        if p["name"] not in _box:
            _box[p["name"]] = quick_box(rest["shape"]); _vol[p["name"]] = abs(volume(rest["shape"]))
        bb.append(quick_box(p["shape"]) if m or p.get("moved") else _box[p["name"]])
    pairs = []
    for i in range(len(P)):
        if P[i]["kind"] == "flex":
            continue
        for j in range(i + 1, len(P)):
            if P[j]["kind"] == "flex" or P[i]["link"] == P[j]["link"] or not (moved[i] or moved[j]):
                continue
            if np.all(bb[i][0] < bb[j][1] - 1e-4) and np.all(bb[j][0] < bb[i][1] - 1e-4):
                pairs.append((i, j))
    audit._P = P
    audit._V = [_vol[p["name"]] for p in P]
    found, done = [], set()
    pool = Pool(4)
    try:
        it = pool.imap_unordered(audit._common, pairs)
        for _ in pairs:
            try:
                i, j, v, _how = it.next(timeout=BOOL_TIMEOUT)
            except multiprocessing.TimeoutError:
                break                                   # an OCC boolean hung: sample the rest instead
            done.add((i, j))
            if v > audit.TOL:
                found.append((P[i]["name"], P[j]["name"], round(float(v), 3)))
                if first:
                    return found
    finally:
        pool.terminate()
    for i, j in pairs:
        if (i, j) not in done:
            v = audit._sampled(P[i]["shape"], P[j]["shape"], pitch=0.6, cap=40000)
            print("    sampled instead of boolean:", P[i]["name"], P[j]["name"], round(v, 3), flush=True)
            if v > audit.TOL:
                found.append((P[i]["name"], P[j]["name"], round(float(v), 3)))
    return found


def max_free(meta, parts, make, hi=90, lo=60):
    """largest integer angle in [lo, hi] without overlap (checked downwards from hi)"""
    first = None
    for a in range(hi, lo - 1, -1):
        bad = pose_overlap(meta, parts, None, make(a), first=first is not None)
        if not bad:
            return a, first
        first = first or bad[:3]
    return None, first


if __name__ == "__main__":
    meta, parts = load_parts()
    out = {}
    for f in FINGERS:
        row = {}
        for key, make in (("curl", lambda a: dict(NEUTRAL, **{f: (a, a)})),
                          ("mcp_only", lambda a: dict(NEUTRAL, **{f: (a, 0)})),
                          ("pip_dip_only", lambda a: dict(NEUTRAL, **{f: (0, a)}))):
            a, why = max_free(meta, parts, make)
            row[key] = dict(max=a, limited_by=why)
            print(f, key, a, why, flush=True)
        a = row["curl"]["max"]
        mid = [pose_overlap(meta, parts, None, dict(NEUTRAL, **{f: (k, k)})) for k in (22, 45, 67)]
        row["curl"]["intermediate_overlaps"] = sum(len(m) for m in mid)
        row["servo_deg_at_max"] = servo_deg(dict(NEUTRAL, **{f: (a, a)}))[f]
        out[f] = row
        json.dump(out, open(OUT, "w"), indent=1)

    def highest(make, top):
        """largest integer value in [0, top] that is overlap-free (bisection; overlap only grows with the angle)"""
        if not pose_overlap(meta, parts, None, make(top), first=True):
            return top, []
        lo, hi, why = 0, int(top), []
        while hi - lo > 1:
            mid = (lo + hi) // 2
            bad = pose_overlap(meta, parts, None, make(mid), first=True)
            if bad:
                hi, why = mid, bad[:3]
            else:
                lo = mid
        return lo, why

    thumb = dict(abd={}, flex=[], mcp_ip=[])
    for a in (10, 40, 70, 100):
        thumb["abd"][a] = pose_overlap(meta, parts, None, dict(NEUTRAL, thumb=(a, 0, 0)))[:3]
        print("thumb abd", a, thumb["abd"][a], flush=True)
    for a in (10, 40, 70, 100):
        fmax, why = highest(lambda v: dict(NEUTRAL, thumb=(a, v, 0)), 55)
        thumb["flex"].append(dict(abd=a, max=fmax, limited_by=why))
        print("thumb flex at abd", a, "->", fmax, why, flush=True)
        for fl in (0, round(fmax / 2), fmax):
            tmax, why = highest(lambda v: dict(NEUTRAL, thumb=(a, fl, v)), 90)
            thumb["mcp_ip"].append(dict(abd=a, flex=fl, max=tmax, limited_by=why))
            print("thumb mcp/ip at abd", a, "flex", fl, "->", tmax, why, flush=True)
    out["thumb"] = thumb
    json.dump(out, open(OUT, "w"), indent=1)
