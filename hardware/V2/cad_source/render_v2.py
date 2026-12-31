"""Render the built parts to PNG (software rasteriser, no GPU needed).

usage: python render_v2.py OUT_DIR [pose ...]
"""
import os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from audit import load_parts, posed, pose_angles

VIEWS = {"palmar": [[1, 0, 0], [0, 0, 1], [0, -1, 0]], "dorsal": [[-1, 0, 0], [0, 0, 1], [0, 1, 0]],
         "side": [[0, 1, 0], [0, 0, 1], [1, 0, 0]],
         "iso": [[0.819, 0.574, 0], [-0.329, 0.470, 0.819], [0.470, -0.671, 0.574]]}


def raster(tris, colors, view, W=1000, H=1200, bounds=None):
    R = np.array(view, float); p = tris @ R.T
    xy = p[..., :2]; z = p[..., 2]
    mn, mx = bounds if bounds is not None else (xy.reshape(-1, 2).min(0), xy.reshape(-1, 2).max(0))
    s = 0.95 * min(W / (mx - mn)[0], H / (mx - mn)[1]); c = (mn + mx) / 2
    u = (xy[..., 0] - c[0]) * s + W / 2; v = H / 2 - (xy[..., 1] - c[1]) * s
    n = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]); ln = np.linalg.norm(n, axis=1); ln[ln == 0] = 1; n /= ln[:, None]
    l = np.array((0.4, 0.6, 0.7)); l = l / np.linalg.norm(l)
    col = np.clip(colors * (0.30 + 0.70 * np.abs(n @ l))[:, None], 0, 1)
    zb = np.full((H, W), -1e18); img = np.ones((H, W, 3))
    x0 = np.floor(u.min(1)).astype(int); x1 = np.ceil(u.max(1)).astype(int)
    y0 = np.floor(v.min(1)).astype(int); y1 = np.ceil(v.max(1)).astype(int)
    for i in range(len(tris)):
        ax, ay, bx, by, cx, cy = u[i, 0], v[i, 0], u[i, 1], v[i, 1], u[i, 2], v[i, 2]
        den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(den) < 1e-12:
            continue
        xa = max(x0[i], 0); xb = min(x1[i], W - 1); ya = max(y0[i], 0); yb = min(y1[i], H - 1)
        if xa > xb or ya > yb:
            continue
        X, Y = np.meshgrid(np.arange(xa, xb + 1), np.arange(ya, yb + 1))
        w0 = ((by - cy) * (X - cx) + (cx - bx) * (Y - cy)) / den
        w1 = ((cy - ay) * (X - cx) + (ax - cx) * (Y - cy)) / den
        w2 = 1 - w0 - w1
        m = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        if not m.any():
            continue
        Z = w0 * z[i, 0] + w1 * z[i, 1] + w2 * z[i, 2]
        sub = zb[ya:yb + 1, xa:xb + 1]; m &= Z > sub
        sub[m] = Z[m]; img[ya:yb + 1, xa:xb + 1][m] = col[i]
    d = np.where(zb < -1e17, -1e4, zb)
    g = np.maximum(np.abs(d - np.roll(d, 1, 0)), np.abs(d - np.roll(d, 1, 1)))
    img[g > 1.5] *= 0.35
    return img


def colour(p):
    n = p["name"]
    if p["kind"] == "servo":
        return (0.20, 0.35, 0.75)
    if n.startswith("spool") or n.startswith("thumb_abd"):
        return (0.95, 0.55, 0.10)
    if n.startswith("tendon"):
        return (0.90, 0.10, 0.10)
    if p["kind"] == "flex":
        return (0.2, 0.7, 0.3)
    if p["kind"] in ("hardware", "fastener"):
        return (0.55, 0.55, 0.60)
    if n.startswith("chassis"):
        return (0.35, 0.65, 0.45)
    if p["kind"] == "pad":
        return (0.35, 0.35, 0.38)
    return (0.86, 0.83, 0.76)


def mesh(parts, hide=()):
    T = []; C = []
    for p in parts:
        if any(p["name"].startswith(h) for h in hide):
            continue
        v, t = p["shape"].tessellate(0.15, 0.4)
        P = np.array([[q.x, q.y, q.z] for q in v]); tri = P[np.array(t)]
        T.append(tri); C.append(np.tile(colour(p), (len(tri), 1)))
    return np.vstack(T), np.vstack(C)


def sheet(parts, path, views=("palmar", "dorsal", "side", "iso"), hide=()):
    T, C = mesh(parts, hide)
    plt.imsave(path, np.hstack([raster(T, C, VIEWS[v]) for v in views]))


if __name__ == "__main__":
    out = sys.argv[1]; os.makedirs(out, exist_ok=True)
    meta, parts = load_parts()
    for name in (sys.argv[2:] or ["open"]):
        P = posed(meta, parts, pose_angles(name))
        sheet(P, os.path.join(out, f"V2_{name}.png"))
        if name == "open":
            sheet(P, os.path.join(out, "V2_open_front_shell_removed.png"), views=("palmar", "iso"),
                  hide=("palm_front_shell", "palm_pad"))
        print("rendered", name)
