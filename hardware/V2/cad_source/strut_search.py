"""Find straight struts that join loose pieces of the thumb sled and finger plate without entering any motion envelope.

usage: python strut_search.py   (after build.py; writes struts.json used by fdm.py)
"""
import json, os
import numpy as np
from scipy.spatial import cKDTree
import fdm
from common import *
from audit import posed
from kin import ABD_MIN, ABD_MAX
meta, parts = fdm.load(os.path.join(CACHE, "pre_fdm"))
rng = np.random.default_rng(1)

def surf(shape, per=0.5, cap=20000):
    v, t = shape.copy().tessellate(0.1, 0.4)
    P = np.array([[p.x, p.y, p.z] for p in v]); T = P[np.array(t)]
    area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1) / 2
    n = np.minimum((area / per).astype(int) + 1, cap)
    idx = np.repeat(np.arange(len(T)), n); w = rng.dirichlet((1, 1, 1), len(idx))
    return np.vstack([np.einsum("ni,nij->nj", w, T[idx]), P])

GROUPS = {"chassis_thumb_sled": ("chassis_thumb_sled_2", "chassis_thumb_sled_3"),     # main part: loose pieces
          "chassis_finger_plate": ("chassis_finger_plate_2",)}
pieces = set(GROUPS) | {p for v in GROUPS.values() for p in v}
static, moving = [], []
for p in parts:
    if p["name"] in pieces:
        continue
    if p["name"].startswith("spool_"):
        moving.append(surf(p["shape"], 0.6))                  # rotating: keep the full clearance
    elif p["link"] == 0 and p["kind"] != "flex":
        static.append(surf(p["shape"]))
    elif p["kind"] == "flex" and p["link"] == 0:
        moving.append(surf(p["shape"], 0.3))
thumb_links = {13, 14, 15, 16, 17, "bar"}
base = [p for p in parts if p["link"] in thumb_links and p["kind"] != "flex"]
for th in range(ABD_MIN, ABD_MAX + 1, 10):
    for fl in ({}, dict(thumb_flex=30, thumb_mcp=40, thumb_ip=40)):
        for p in posed(meta, base, dict(thumb_abd=float(th), **fl)):
            moving.append(surf(p["shape"], 1.2))
st = cKDTree(np.vstack(static)); mv = cKDTree(np.vstack(moving))
result = {}
for main_name, loose in GROUPS.items():
    M = surf([p for p in parts if p["name"] == main_name][0]["shape"], 1.5)
    mt = cKDTree(M)
    for piece in loose:
        found = []
        match = [p for p in parts if p["name"] == piece]
        if not match:
            continue
        S = surf(match[0]["shape"], 1.0); S = S[rng.choice(len(S), min(len(S), 700), replace=False)]
        for r in (5.0, 4.5, 4.0, 3.5, 3.0, 2.5, 2.0):
            cands = []
            for a in S:
                ds, js = mt.query(a, k=500, distance_upper_bound=55)
                for d, j in zip(ds[::7], js[::7]):
                    if np.isfinite(d):
                        cands.append((d, a, M[j]))
            cands.sort(key=lambda c: c[0])
            for d, a, b in cands:
                u = (b - a) / max(d, 1e-6)
                a2, b2 = a - u * 1.0, b + u * 1.0          # bury both ends
                L = np.linalg.norm(b2 - a2)
                P = a2 + (b2 - a2) * np.linspace(0, 1, int(L / 0.6) + 2)[:, None]
                if mv.query(P, distance_upper_bound=r + 1.5)[0].min() < r + 1.5:
                    continue
                if st.query(P, distance_upper_bound=r + 0.25)[0].min() < r + 0.25:
                    continue
                found = [a2, b2, r, float(d)]
                break
            if found:
                break
        print(piece, "strut:", None if not found else (np.round(found[0], 2).tolist(), np.round(found[1], 2).tolist(), found[2], round(found[3], 1)), flush=True)
        if found:
            result[piece] = dict(main=main_name, p0=found[0].tolist(), p1=found[1].tolist(), r=found[2])
json.dump(result, open(os.path.join(HERE, "struts.json"), "w"), indent=1)
