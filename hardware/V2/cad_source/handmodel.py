"""Surface-point model of the posed hand: kinematics, contact queries, underactuated closing.

Angles are URDF convention (the same as the upstream SDK): flexion 0 = straight, thumb_cmc_abd 0 = thumb
flat beside the palm, larger = more opposed.  pose = dict(thumb=(abd, flex, mcp_ip), index=(mcp, pip_dip), ...)
PIP = DIP and thumb MCP = IP because of the coupling cords.
"""
import numpy as np
from scipy.spatial import cKDTree

from kin import AXES, ABD_STEP_URDF, link_transforms

FINGERS = ("index", "middle", "ring", "pinky")
SEGS = ("prox", "med", "dist")
FLINK = {"index": (9, 5, 1), "middle": (10, 6, 2), "ring": (11, 7, 3), "pinky": (12, 8, 4)}
TLINK = dict(base=16, meta=15, prox=14, dist=13)
MCP_C, PIP_C, DIP_C = 12.4912, 7.3211, 9.0000          # upstream tendon moment arms, mm/rad
PEN = 0.5                                              # mm a soft pad may sink into an object


def internal(pose):
    abd, fl, th = pose["thumb"]
    q = dict(thumb_abd=abd - ABD_STEP_URDF, thumb_flex=fl, thumb_mcp=th, thumb_ip=th)
    for f in FINGERS:
        m, p = pose[f]
        q.update({f + "_mcp": m, f + "_pip": p, f + "_dip": p})
    return q


# ---- objects -------------------------------------------------------------------------------------
class Sphere:
    def __init__(self, c, r):
        self.c, self.r = np.array(c, float), r

    def sdf(self, p):
        return np.linalg.norm(p - self.c, axis=1) - self.r


class Cyl:
    def __init__(self, c, axis, r, h):
        a = np.array(axis, float)
        self.c, self.a, self.r, self.h = np.array(c, float), a / np.linalg.norm(a), r, h

    def sdf(self, p):
        d = p - self.c
        z = d @ self.a
        dr = np.linalg.norm(d - z[:, None] * self.a, axis=1) - self.r
        dz = np.abs(z) - self.h / 2
        return np.hypot(np.maximum(dr, 0), np.maximum(dz, 0)) + np.minimum(np.maximum(dr, dz), 0)


class Box:
    def __init__(self, c, R, half):
        self.c, self.R, self.half = np.array(c, float), np.array(R, float), np.array(half, float)

    def sdf(self, p):
        q = np.abs((p - self.c) @ self.R) - self.half
        return np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(axis=1), 0)


# ---- surface points ------------------------------------------------------------------------------
def _sample(shape, spacing, rng):
    v, tris = shape.tessellate(0.1, 0.3)
    V = np.array([[a.x, a.y, a.z] for a in v])
    T = np.array(tris)
    a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    n = np.cross(b - a, c - a)
    area = np.linalg.norm(n, axis=1) / 2
    n = n / np.maximum(2 * area, 1e-12)[:, None]
    k = rng.poisson(area / spacing ** 2)
    idx = np.repeat(np.arange(len(T)), k)
    r1, r2 = np.sqrt(rng.random(len(idx))), rng.random(len(idx))
    pts = (1 - r1)[:, None] * a[idx] + (r1 * (1 - r2))[:, None] * b[idx] + (r1 * r2)[:, None] * c[idx]
    return pts, n[idx]


def _unit(v):
    return v / np.linalg.norm(v)


class Hand:
    def __init__(self, parts, spacing=1.2, seed=1):
        rng = np.random.default_rng(seed)
        groups = {}
        cents = {p["name"]: np.array(p["shape"].Center().toTuple()) for p in parts}
        for p in parts:
            n, link = p["name"], p["link"]
            if p["kind"] not in ("printed", "upstream", "pad"):
                continue
            if link == 0:
                if not (n.startswith(("palm_front", "palm_pad")) or "finger_base" in n or "mcp_knuckle" in n):
                    continue
            elif link in (17, "bar"):
                continue
            pts, nor = _sample(p["shape"], spacing, rng)
            groups.setdefault(link, []).append((pts, nor))
        self.cloud = {k: (np.vstack([a for a, _ in v]), np.vstack([b for _, b in v])) for k, v in groups.items()}

        # palmar direction of every thumb segment = the way it moves when it flexes
        self.vpalm = {}
        for seg, link, joint in (("meta", 15, "thumb_flex"), ("prox", 14, "thumb_mcp"), ("dist", 13, "thumb_ip")):
            p0, ax = AXES[joint]
            c = self.cloud[link][0].mean(axis=0)
            self.vpalm[seg] = _unit(np.cross(ax, c - p0))
        pad = cents["thumb_distal_pad"] - cents["thumb_distal"]
        assert pad @ self.vpalm["dist"] > 0, "thumb pad is not on the palmar side"

        self.mask, self.radial, self.tip = {}, {}, {}
        for f in FINGERS:
            for seg, link in zip(SEGS, FLINK[f]):
                _, nor = self.cloud[link]
                self.mask[link] = nor @ np.array([0, -1, 0]) > 0.35
                self.radial[link] = nor @ np.array([1, 0, 0]) > 0.55
        for seg, link in TLINK.items():
            if seg == "base":
                continue
            self.mask[link] = self.cloud[link][1] @ self.vpalm[seg] > 0.35

        # finger tips: last 9 mm along the distal segment
        for key, link, joint in [(f, FLINK[f][2], f + "_dip") for f in FINGERS] + [("thumb", 13, "thumb_ip")]:
            pts = self.cloud[link][0]
            d = _unit(pts.mean(axis=0) - AXES[joint][0])
            t = (pts - AXES[joint][0]) @ d
            self.tip[key] = t > t.max() - 9.0
            # the tip used for segment angles lies on the kinematic axis of the straight (rest) digit
            prev, ax = AXES["thumb_mcp" if key == "thumb" else key + "_pip"][0], AXES[joint][1]
            u = AXES[joint][0] - prev
            u = _unit(u - (u @ ax) * ax)
            self.cloud["tip_" + key] = AXES[joint][0] + u * float(((pts - AXES[joint][0]) @ u).max())
        self.tree = {k: cKDTree(v[0]) for k, v in self.cloud.items() if isinstance(k, int)}

    # ---- kinematics ----
    def transforms(self, pose):
        return link_transforms(internal(pose))

    def points(self, T, link):
        M = T[link]
        return self.cloud[link][0] @ M[:3, :3].T + M[:3, 3]

    def normals(self, T, link):
        return self.cloud[link][1] @ T[link][:3, :3].T

    def joint_points(self, T, f):
        """MCP, PIP, DIP, tip of a finger, or CMC, MCP, IP, tip of the thumb, in the posed hand"""
        if f == "thumb":
            ref = [(15, AXES["thumb_flex"][0]), (15, AXES["thumb_mcp"][0]), (14, AXES["thumb_ip"][0]),
                   (13, self.cloud["tip_thumb"])]
        else:
            a, b, c = FLINK[f]
            ref = [(a, AXES[f + "_mcp"][0]), (a, AXES[f + "_pip"][0]), (b, AXES[f + "_dip"][0]),
                   (c, self.cloud["tip_" + f])]
        pts = [T[l][:3, :3] @ p + T[l][:3, 3] for l, p in ref]
        # the points on the joint axes are arbitrary along the axis: remove that component
        link, joint = (15, "thumb_mcp") if f == "thumb" else (FLINK[f][0], f + "_mcp")
        a = T[link][:3, :3] @ AXES[joint][1]
        return [pts[0]] + [p - ((p - pts[0]) @ a) * a for p in pts[1:]]

    # ---- queries ----
    def gap(self, T, link, obj, side="palm"):
        """(deepest sdf over the whole segment, smallest sdf over the requested side)"""
        d = obj.sdf(self.points(T, link))
        m = {"palm": self.mask.get(link), "radial": self.radial.get(link), "any": None}[side]
        return float(d.min()), float(d[m].min() if m is not None else d.min())

    def self_depth(self, T, moving, others):
        """approximate interpenetration depth between two sets of links (point-normal test)"""
        worst = 0.0
        for a in moving:
            pa = self.points(T, a)
            for b in others:
                if a == b:
                    continue
                Mi = np.linalg.inv(T[b]) if b in T else np.eye(4)
                q = pa @ Mi[:3, :3].T + Mi[:3, 3]
                d, i = self.tree[b].query(q, distance_upper_bound=4.0)
                ok = np.isfinite(d)
                if not ok.any():
                    continue
                s = np.einsum("ij,ij->i", q[ok] - self.cloud[b][0][i[ok]], self.cloud[b][1][i[ok]])
                deep = s < -0.6
                if deep.sum() > 3:
                    worst = max(worst, float(np.percentile(-s[deep], 90)))
        return worst

    # ---- underactuated closing ----
    def close_finger(self, f, obj, lim=(88.0, 88.0), step=1.0):
        """One tendon: both joints flex together; a blocked phalanx stops its joint and the other keeps
        going.  Returns (mcp, pip) of the largest tendon travel reachable without entering obj."""
        links = FLINK[f]

        def free(m, p):
            pose = dict(thumb=(55, 0, 0), **{g: (0, 0) for g in FINGERS})
            pose[f] = (m, p)
            T = link_transforms(internal(pose))
            return all(obj.sdf(self.points(T, l)).min() >= -PEN for l in links)

        travel = lambda m, p: MCP_C * m + (PIP_C + DIP_C) * p
        m = p = 0.0
        if not free(m, p):
            return None
        moves = ((1, 1), (0, 1), (1, 0), (1, -0.5), (-0.5, 1))
        for _ in range(600):
            for dm, dp in moves:
                m2 = min(max(m + dm * step, 0), lim[0]); p2 = min(max(p + dp * step, 0), lim[1])
                if travel(m2, p2) <= travel(m, p) + 0.05:
                    continue
                if free(m2, p2):
                    m, p = m2, p2
                    break
            else:
                break
        return (m, p)

    def close_thumb(self, abd, fl, obj, lim=90.0, step=1.5):
        def free(th):
            pose = dict(thumb=(abd, fl, th), **{g: (0, 0) for g in FINGERS})
            T = link_transforms(internal(pose))
            return all(obj.sdf(self.points(T, l)).min() >= -PEN for l in (16, 15, 14, 13))

        if not free(0.0):
            return None
        th = 0.0
        while th + step <= lim and free(th + step):
            th += step
        return th
