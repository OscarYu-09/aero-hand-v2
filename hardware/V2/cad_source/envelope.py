"""Palm envelope: lofted inset cross-sections of the scaled upstream palm shell."""
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
from params import *
from common import upstream_solids, V

PALM_SOLIDS = (161, 168, 261, 58)


def _cloud():
    sols = upstream_solids()
    tris = []
    for k in PALM_SOLIDS:
        v, t = sols[k].tessellate(0.08, 0.3)
        P = np.array([[p.x, p.y, p.z] for p in v]); tris.append(P[np.array(t)])
    return np.vstack(tris) * SCALE


def hull_section(T, z):
    d = T[:, :, 2] - z; pts = []
    for a, b in ((0, 1), (1, 2), (2, 0)):
        m = (d[:, a] * d[:, b]) < 0
        t = d[m, a] / (d[m, a] - d[m, b])
        pts.append(T[m, a, :2] + (T[m, b, :2] - T[m, a, :2]) * t[:, None])
    p = np.vstack(pts)
    return p, ConvexHull(p)


def radial_polygon(hull, inset, n=72):
    eq = hull.equations                     # n.x + c <= 0 inside
    centre = hull.points[hull.vertices].mean(0)
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    out = []
    for t in th:
        d = np.array([np.cos(t), np.sin(t)])
        nd = eq[:, :2] @ d
        slack = -(eq[:, :2] @ centre + eq[:, 2]) - inset
        r = np.min(np.where(nd > 1e-9, slack / np.where(nd > 1e-9, nd, 1), 1e9))
        out.append(centre + max(r, 1.0) * d)
    return np.array(out)


def loft(inset, z0, z1, step=6.0, _cache={}):
    T = _cache.get("T")
    if T is None:
        T = _cache["T"] = _cloud()
    zmin, zmax = T[:, :, 2].min(), T[:, :, 2].max()
    zs = np.linspace(z0, z1, int(np.ceil((z1 - z0) / step)) + 1)
    wires = []
    for z in zs:
        _, h = hull_section(T, float(np.clip(z, zmin + 0.6, zmax - 0.6)))
        poly = radial_polygon(h, inset)
        wires.append(cq.Wire.makePolygon([V(x, y, z) for x, y in poly], close=True))
    return cq.Solid.makeLoft(wires, True)
