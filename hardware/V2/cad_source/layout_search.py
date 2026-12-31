"""Automated 7x DS3215 layout search inside the scaled palm envelope.
All output shafts are parallel to Z (abduction servo parallel to the CMC axis, 20 deg).
Run: python layout_search.py <solid_tris.pkl>"""
import pickle, sys, itertools, numpy as np
from scipy.spatial import ConvexHull
from params import *

M = pickle.load(open(sys.argv[1], "rb"))
T = np.vstack([M[k] for k in (161, 168, 261, 58)]) * SCALE

def slice_hull(z):
    d = T[:, :, 2] - z; pts = []
    for a, b in ((0, 1), (1, 2), (2, 0)):
        m = (d[:, a] * d[:, b]) < 0
        t = d[m, a] / (d[m, a] - d[m, b])
        pts.append(T[m, a, :2] + (T[m, b, :2] - T[m, a, :2]) * t[:, None])
    p = np.vstack(pts)
    return ConvexHull(p).equations if len(p) > 3 else None

ZS = np.arange(-158, -20, 2.0)
HULLS = [slice_hull(z) for z in ZS]

def inside_depth(P):
    """min signed distance to envelope wall (positive = inside) for points (n,3)"""
    out = np.full(len(P), 1e9)
    idx = np.clip(np.round((P[:, 2] - ZS[0]) / 2.0).astype(int), 0, len(ZS) - 1)
    for i in np.unique(idx):
        m = idx == i
        if HULLS[i] is None: out[m] = -1e9; continue
        eq = HULLS[i]
        out[m] = -np.max(P[m, :2] @ eq[:, :2].T + eq[:, 2], axis=1)
    return out

if __name__ == "__main__":
    for z in (-40, -50, -60, -80, -100, -120, -140, -150, -155):
        h = slice_hull(z)
        xs = np.arange(-95, 75, 0.5); ys = np.arange(-50, 50, 0.5)
        X, Y = np.meshgrid(xs, ys); P = np.c_[X.ravel(), Y.ravel(), np.full(X.size, z)]
        d = inside_depth(P); m = d > WALL
        ym = lambda x0: (P[m & (abs(P[:,0]-x0)<0.3), 1].min(), P[m & (abs(P[:,0]-x0)<0.3), 1].max()) if (m & (abs(P[:,0]-x0)<0.3)).any() else None
        print(z, "inner x", P[m,0].min(), P[m,0].max(), "y", P[m,1].min(), P[m,1].max(), "| y@x=-60", ym(-60), "y@x=40", ym(40))
