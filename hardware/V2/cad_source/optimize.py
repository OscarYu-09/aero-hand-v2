"""Simulated annealing over the 7 servo poses. usage: optimize.py solid_tris.pkl groups.json seed"""
import sys, json, pickle, numpy as np
from params import *
from layout_search import inside_depth
info = json.load(open(sys.argv[2])); M = pickle.load(open(sys.argv[1], "rb"))
seed = int(sys.argv[3]); rng = np.random.default_rng(seed)

A = np.array([-0.342, 0.0, 0.9397])                     # CMC abduction axis (upstream)
A2 = np.array([15.48, -14.5, -66.54]) * SCALE
P1r = (np.array([9.43, -26.14, -91.14]) - np.array([3.13, -15.67, -90.99])) * SCALE   # crank vector
P2 = np.array([28.0, -25.0, -83.0]) * SCALE
def rot(v, ax, th):
    ax = ax / np.linalg.norm(ax); c, s = np.cos(th), np.sin(th)
    return v * c + np.cross(ax, v) * s + ax * (v @ ax)[..., None] * (1 - c) if v.ndim > 1 else v * c + np.cross(ax, v) * s + ax * (ax @ v) * (1 - c)

def box(lo, hi, step=2.5):
    g = [np.linspace(l, h, max(2, int(np.ceil((h - l) / step)) + 1)) for l, h in zip(lo, hi)]
    return np.stack(np.meshgrid(*g, indexing="ij"), -1).reshape(-1, 3)

# servo point cloud in local frame: shaft axis = +z through origin, z=0 is case TOP face,
# case long axis along +y_local from -SHAFT_OFF to SV_L-SHAFT_OFF
def servo_points(R_fl):
    case = box((-SV_W/2, -SHAFT_OFF, -SV_H), (SV_W/2, SV_L-SHAFT_OFF, 0))
    zt = -SV_H + TAB_Z
    yc = SV_L/2 - SHAFT_OFF
    tabs = np.vstack([box((-SV_W/2, yc - TAB_L/2, zt), (SV_W/2, -SHAFT_OFF, zt+TAB_T+3)),
                      box((-SV_W/2, SV_L-SHAFT_OFF, zt), (SV_W/2, yc + TAB_L/2, zt+TAB_T+3))])
    g = GROOVE_ABOVE_CASE
    rr = np.linspace(0, R_fl, 6); th = np.linspace(0, 2*np.pi, 40)
    spool = np.array([(r*np.cos(t), r*np.sin(t), z) for r in rr for t in th for z in np.linspace(g-SPOOL_H/2, g+SPOOL_H/2, 4)])
    return case, tabs, spool

LOCAL = {n: servo_points(SPOOL[n][1]) for n in SPOOL}
LOCAL["abd"] = servo_points(10.0)
NAMES = ["index", "middle", "ring", "pinky", "flex", "pull", "abd"]
FINGERS = ["index", "middle", "ring", "pinky"]
YTOP = -12.0                       # world y of the finger-servo case top face (groove at y=-18.5)
FIX = {"index": [28.0, YTOP, -68.0, 0.0], "middle": [1.0, YTOP, -86.0, 0.0], "ring": [-28.0, YTOP, -68.0, 0.0], "pinky": [-55.0, YTOP, -86.0, 0.0]}
FZ = {"index": (33.5, -30.0), "middle": (0.0, -30.0), "ring": (-33.5, -30.0), "pinky": (-66.0, -46.0)}
# tendon entry points (from finger side) x,y
ENTRY = {"index": (22.3*SCALE, -6.3), "middle": (0.0, -6.0), "ring": (-22.3*SCALE, -6.3), "pinky": (-43.9*SCALE, -9.0),
         "flex": (24.0, -18.0), "pull": (30.4, -18.0)}
ENTRY_Z = {"flex": -113.0, "pull": -131.0}

def place(name, v):
    """v = (x, y, z_top, yaw) -> world case, tabs, spool point sets"""
    x, y, zt, yaw = v
    c, s = np.cos(yaw), np.sin(yaw)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    if name == "abd":                # axis = -A (output down), local z -> -A
        ez = -A
        ex = np.cross(np.array([0, 1.0, 0]), ez); ex /= np.linalg.norm(ex)
        ey = np.cross(ez, ex)
        R = np.column_stack([ex, ey, ez]) @ Rz
    elif name in FINGERS:            # shaft -> -Y (palmar), case long axis -> +Z
        R = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])
    else:
        R = Rz
    o = np.array([x, y, zt])
    return [p @ R.T + o for p in LOCAL[name]], R, o

# static keep-outs -----------------------------------------------------------------
keep = []
# finger bases (scaled) with springs region
for k in (133, 292, 188, 284):
    b = np.array(info[k]["bb"]) * SCALE
    keep.append((b[:3] - 1.0, b[3:] + 1.0))
# thumb mount: A2 pin, idler pulleys, CMC base sweep
keep.append((np.array([19., -33, -141]), np.array([44., -12, -94])))
def keep_pen(P):
    n = 0
    for lo, hi in keep:
        n += np.all((P > lo) & (P < hi), axis=1).sum()
    return n
# CMC base swept volume over abduction
base = np.vstack([M[s["k"]].reshape(-1, 3) for s in info if s["grp"] == 16 and s["vol"] > 100]) * SCALE
base = base[::7]
sweep = np.vstack([rot(base - A2, -A, np.radians(t)) + A2 for t in range(0, 101, 10)])
from scipy.spatial import cKDTree
sweep_tree = cKDTree(sweep)

def bar_points(S):
    out = []
    for t in np.radians(np.arange(0, 101, 10)):
        p1 = S + rot(P1r, -A, t)
        p2 = A2 + rot(P2 - A2, -A, t)
        p2p = p2 - A * ((p2 - p1) @ A)          # bar lies in the plane through p1 normal to A
        for a in np.linspace(0, 1, 16):
            out.append(p1 + a * (p2p - p1))
        for a in np.linspace(0, 1, 5):
            out.append(S + a * (p1 - S))
    return np.array(out)

def seg_tangent(p, s, r):
    """tangent points from p to circle(s,r): return both"""
    d = p - s; L = np.linalg.norm(d)
    if L <= r + 0.5: return []
    a = np.arccos(r / L); base_ = np.arctan2(d[1], d[0])
    return [s + r*np.array([np.cos(base_+sg*a), np.sin(base_+sg*a)]) for sg in (1, -1)]

def evaluate(V, detail=False):
    pts = {}; pen = {}
    def add(k, v):
        if v: pen[k] = pen.get(k, 0) + float(v)
    for n in NAMES:
        (case, tabs, spool), R, o = place(n, V[n])
        pts[n] = (case, tabs, spool, R, o)
        d = inside_depth(case); add("wall_case_"+n, np.sum(np.maximum(0, WALL - d)) * 0.1 + np.sum(d < WALL - 0.3))
        d = inside_depth(tabs); add("wall_tab_"+n, np.sum(d < 1.0))
        d = inside_depth(spool); add("wall_spool_"+n, np.sum(d < WALL - 0.5) * 0.5)
        allp = np.vstack([case, tabs, spool])
        add("keep_"+n, keep_pen(allp) * 2)
        dd, _ = sweep_tree.query(allp, distance_upper_bound=2.5); add("cmcsweep_"+n, np.sum(np.isfinite(dd)) * 2)
    # pairwise: test points of j against the solid description of i
    def inside_servo(i, P, m=1.2):
        case, tabs, spool, R, o = pts[i]
        L = (P - o) @ R
        x, y, z = L[:, 0], L[:, 1], L[:, 2]
        yc = SV_L/2 - SHAFT_OFF; zt = -SV_H + TAB_Z
        ins = (abs(x) < SV_W/2 + m) & (y > -SHAFT_OFF - m) & (y < SV_L - SHAFT_OFF + m) & (z > -SV_H - m) & (z < m)
        ins |= (abs(x) < SV_W/2 + m) & (abs(y - yc) < TAB_L/2 + m) & (z > zt - 6) & (z < zt + TAB_T + 3 + m)
        Rf = (SPOOL[i][1] if i in SPOOL else 10.0)
        ins |= (x*x + y*y < (Rf + m)**2) & (abs(z - GROOVE_ABOVE_CASE) < SPOOL_H/2 + m)
        ins |= (x*x + y*y < (7 + m)**2) & (z > -1) & (z < GROOVE_ABOVE_CASE)
        return ins
    for i in NAMES:
        for j in NAMES:
            if i == j: continue
            c, t, s = pts[j][:3]
            add(f"col_{i}_{j}", inside_servo(i, np.vstack([c, t, s])).sum() * 1.0)
    # abduction linkage sweep
    S = pts["abd"][4] + pts["abd"][3] @ np.array([0, 0, GROOVE_ABOVE_CASE])
    bp = bar_points(S)
    bpr = np.vstack([bp + d for d in ([0,0,0],[0,0,3],[0,0,-3],[0,3,0],[0,-3,0])])
    for i in NAMES:
        if i != "abd": add("bar_"+i, inside_servo(i, bpr, 0.5).sum() * 1.0)
    add("bar_wall", np.sum(inside_depth(bp) < -6) * 0.3)
    d = inside_depth(np.array([S])); add("abd_crank_wall", max(0, 8 - d[0]) * 2)
    # tendons -----------------------------------------------------------------
    tend = {}
    for n in FINGERS:                              # straight run in the XZ plane of the spool groove
        x, _, zs, _ = V[n]; r = SPOOL[n][0]; p = np.array(FZ[n]); s = np.array([x, zs])
        best = None
        for q in seg_tangent(p, s, r):
            v = q - p; L = np.linalg.norm(v); ang = np.degrees(np.arctan2(v[0], -v[1]))
            if q[1] < s[1] - 0.6 * r: continue
            t = np.linspace(0, 1, 40)[:, None]
            seg = p + t * v
            seg3 = np.c_[seg[:, 0], np.linspace(-7.5, YTOP - GROOVE_ABOVE_CASE, 40), seg[:, 1]]
            hit = sum(inside_servo(i, seg3, 0.6).sum() for i in NAMES if i != n)
            cost = hit * 3 + max(0, abs(ang) - 12) * 0.5
            if best is None or cost < best[0]: best = (cost, q, ang, L)
        add("tend_" + n, best[0]); tend[n] = best
    for n in ("flex", "pull"):
        x, y, zt, yaw = V[n]; zg = zt + GROOVE_ABOVE_CASE; r = SPOOL[n][0]
        p = np.array(ENTRY[n]); s = np.array([x, y])
        best = None
        for q in seg_tangent(p, s, r):
            v = q - p; L = np.linalg.norm(v)
            if L < 1: continue
            yaw_t = np.degrees(np.arctan2(v[0], v[1]))
            zz = np.where(np.linspace(0, 1, 30) > 0.3, zg, ENTRY_Z[n])
            seg = p[None, :] + np.linspace(0, 1, 30)[:, None] * v[None, :]
            seg3 = np.c_[seg, zz]
            hit = sum(inside_servo(i, seg3, 0.8).sum() for i in NAMES if i != n)
            wall = np.sum(inside_depth(seg3[5:]) < 1.0)
            cost = hit * 3 + wall * 2 + max(0, abs(yaw_t) - 45) * 0.4
            if best is None or cost < best[0]: best = (cost, q, yaw_t, L)
        if best is None: add("tend_"+n, 500); continue
        add("tend_"+n, best[0]); tend[n] = best
        add("drop_"+n, max(0, abs(zg - ENTRY_Z[n]) - 26) * 2)
    soft = sum(abs(tend[n][2]) for n in ("flex", "pull") if n in tend) * 0.02
    soft += sum(abs(V[n][3] % (np.pi) - 0) > 1e-9 for n in NAMES)
    total = sum(pen.values()) + soft
    if detail: return total, pen, tend
    return total

# variable bounds: x, y, z_top
def rand_init():
    V = {}
    for n, x in zip(NAMES, (20, -10, -35, -55, 34, 10, -20)):
        fz = {"flex": -112, "pull": -115, "abd": -134}.get(n, -48.0)
        V[n] = [x + rng.uniform(-8, 8), rng.uniform(4, 14), fz + rng.uniform(-6, 6), 0.0 if rng.random() < 0.7 else np.pi]
        if n in FINGERS: V[n] = list(FIX[n])
    return V
BOUNDS = {"index": (-10, 50, -15, 25, -62, -44), "middle": (-30, 30, -15, 25, -75, -44), "ring": (-55, 10, -15, 25, -75, -44),
          "pinky": (-70, -20, -15, 25, -80, -55), "flex": (0, 45, -18, 25, -116, -108), "pull": (-25, 30, -18, 25, -116, -108),
          "abd": (-45, 0, -30, 5, -150, -120)}
def mutate(V, scale):
    W = {k: list(v) for k, v in V.items()}
    for _ in range(int(rng.integers(1, 3))):
        n = NAMES[4 + rng.integers(3)] if rng.random() < 0.75 else FINGERS[rng.integers(4)]
        if n in FINGERS:
            i = 0 if rng.random() < 0.5 else 2
            W[n][i] = float(np.clip(W[n][i] + rng.normal(0, scale * 0.3), FIX[n][i] - 5, FIX[n][i] + 5)); continue
        i = rng.integers(4)
        if i == 3:
            W[n][3] = float(rng.choice([0, np.pi, 0, np.pi, np.pi/2, -np.pi/2]))
        else:
            lo, hi = BOUNDS[n][2*i], BOUNDS[n][2*i+1]
            W[n][i] = float(np.clip(W[n][i] + rng.normal(0, scale), lo, hi))
    return W

if __name__ == "__main__":
    V = rand_init() if len(sys.argv) <= 5 else {k: list(v) for k, v in json.load(open(sys.argv[5]))["layout"].items()}
    cur = evaluate(V); best = (cur, V)
    N = int(sys.argv[4]) if len(sys.argv) > 4 else 4000
    for it in range(N):
        T_ = (60 if len(sys.argv) <= 5 else 8) * (0.003 ** (it / N)); sc = 10 * (0.08 ** (it / N))
        W = mutate(V, sc); e = evaluate(W)
        if e < cur or rng.random() < np.exp(-(e - cur) / T_):
            V, cur = W, e
            if e < best[0]: best = (e, W)
        if it % 1000 == 0: print(it, round(cur, 1), round(best[0], 1), flush=True)
    tot, pen, tend = evaluate(best[1], detail=True)
    print("BEST", round(tot, 2)); print({k: round(v, 1) for k, v in pen.items()})
    for n in NAMES: print(n, [round(float(a), 1) for a in best[1][n][:3]], round(float(np.degrees(best[1][n][3]))), "tendon_yaw=%.0f" % tend[n][2] if n in tend else "")
    json.dump({"layout": best[1], "score": tot}, open(f"layout_{seed}.json", "w"))
