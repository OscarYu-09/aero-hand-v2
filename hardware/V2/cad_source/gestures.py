"""The 12 hand configurations: definitions from the four cited papers, solver and contact checks.

usage: python gestures.py [NAME ...]       solve the named gestures (default: all) into ../gestures.json

Contact rules are the "grasp type correctness" rules of the AHAP appendix (Llop-Harillo et al. 2019);
class labels follow the GRASP taxonomy (Feix et al. 2016).  Object sizes are from the YCB object table
(Calli et al. 2015), which AHAP takes its objects from.  Grasps are kinematic: no forces, no stability.
"""
import json, multiprocessing, os, sys, time
import numpy as np
from scipy.optimize import differential_evolution

from audit import load_parts
from handmodel import FINGERS, SEGS, FLINK, TLINK, PEN, Hand, Sphere, Cyl, Box

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "gestures.json")
TOUCH = 1.5                      # mm: palmar surface closer than this counts as contact (soft pads)
LIM = {f: (88.0, 88.0) for f in FINGERS}          # single-finger limits from rom.py (PIP = DIP)
LIM["middle"] = LIM["ring"] = (87.0, 87.0)
RELAX = 45.0                     # curl of fingers that take no part in a precision grasp
_H = None                        # Hand model, shared with the optimiser's forked workers
STEP = 2.0
MARGIN = 0.8                     # mm the object must clear the open fingers (0 for the final, finer model)


def hand():
    return _H


def seg_links(f):
    return dict(zip(SEGS, FLINK[f]))


def angle_deg(a, b):
    c = abs(float(a @ b)) / (np.linalg.norm(a) * np.linalg.norm(b))
    return float(np.degrees(np.arccos(min(c, 1.0))))


def to_plane_deg(d, n):
    return 90.0 - angle_deg(d, n)


def thumb_axis(T):
    p = hand().joint_points(T, "thumb")
    return p[3] - p[1]


def thumb_plane_normal(T):
    from kin import AXES
    return T[15][:3, :3] @ AXES["thumb_mcp"][1]


def axis_from(yaw, pitch):
    y, p = np.radians(yaw), np.radians(pitch)
    return np.array([np.cos(y) * np.cos(p), np.sin(p), np.sin(y) * np.cos(p)])


def full(pose_thumb, **fingers):
    pose = dict(thumb=tuple(float(v) for v in pose_thumb))
    for f in FINGERS:
        v = fingers.get(f, 0.0)
        pose[f] = tuple(float(a) for a in v) if isinstance(v, (tuple, list)) else (float(v), float(v))
    return pose


STATIC = (0,)
THUMB_ALL = (16, 15, 14, 13)


def hand_penetration(T, thumb=True):
    """approximate depth (mm) of thumb vs fingers and palm, and finger vs neighbouring finger / palm"""
    h = hand(); worst = 0.0
    fl = [l for f in FINGERS for l in FLINK[f]]
    if thumb:
        worst = h.self_depth(T, (15, 14, 13), fl + [0])
    return max(worst, h.self_depth(T, [FLINK[f][2] for f in FINGERS], [0]))


def object_penetration(T, obj, skip=()):
    h = hand(); worst = 0.0
    for link in h.cloud:
        if isinstance(link, (int, np.integer)) and link not in skip:
            worst = max(worst, -float(obj.sdf(h.points(T, link)).min()) - PEN)
    return worst


def contacts(T, obj):
    """{segment: palmar gap in mm}, for thumb, fingers and palm"""
    h = hand(); out = {}
    for f in FINGERS:
        for s, l in seg_links(f).items():
            out[f"{f}_{s}"] = h.gap(T, l, obj)[1]
    for s in ("meta", "prox", "dist"):
        out[f"thumb_{s}"] = h.gap(T, TLINK[s], obj)[1]
    out["palm"] = float(obj.sdf(h.points(T, 0)).min())
    return out


def g(v):
    return min(max(v, 0.0), 60.0)


def close_all(obj):
    T = hand().transforms(full((10, 0, 0)))                  # the object must fit into the open hand
    if any(obj.sdf(hand().points(T, l)).min() < MARGIN for f in FINGERS for l in FLINK[f]):
        return None
    pose = {}
    for f in FINGERS:
        r = hand().close_finger(f, obj, lim=LIM[f], step=STEP)
        if r is None:
            return None
        pose[f] = r
    return pose


# =================================================================================================
# power grasps: place a virtual object, close every digit on it the way one tendon would
def enveloping(x, make, all_phalanges):
    obj, abd, flex = make(x), x[-2], x[-1]
    fingers = close_all(obj)
    th = hand().close_thumb(abd, flex, obj, step=STEP)
    if fingers is None or th is None:
        return 1000.0, None, obj
    pose = full((abd, flex, th), **fingers)
    T = hand().transforms(pose)
    c = contacts(T, obj)
    miss = lambda v: g(v - 1.0) + 0.05 * g(v)              # what the contact rule asks, plus a tie-breaker
    per = sorted(sum(miss(c[f"{f}_{s}"]) for s in SEGS) if all_phalanges
                 else min(miss(c[f"{f}_{s}"]) for s in SEGS) for f in FINGERS)
    score = sum(per[:3])
    score += 2 * miss(c["palm"]) + 2 * miss(min(c["thumb_dist"], c["thumb_prox"]))
    score += 10 * hand_penetration(T) + 10 * object_penetration(T, obj)
    return score, pose, obj


CYL = (51.0, 139.0)              # radius, height of the object being solved for
SPH = 48.0
# the AHAP objects tried for the two grasps the hand finds hardest (YCB dimensions)
VARIANTS = {"cylindrical": [("Master Chef can, dia 102 x 139 (T14)", (51.0, 139.0)), ("chips can, dia 75 x 250 (T05)", (37.5, 250.0))],
            "spherical": [("softball, dia 96 (T11)", 48.0), ("apple, dia 75 (T02)", 37.5),
                          ("mini soccer ball, dia 140 assumed (T20)", 70.0)]}
PRECISION = ("tip_to_tip", "pulp_pinch", "lateral_pinch", "tripod_pinch", "index_pointing")   # solved on the fine model


def f_cyl(x):
    make = lambda x: Cyl(x[:3], axis_from(x[3], x[4]), *CYL)
    score, pose, obj = enveloping(x, make, True)
    if pose:
        T = hand().transforms(pose)
        score += 0.5 * max(0.0, 63.0 - angle_deg(thumb_axis(T), obj.a))
    return score


def f_sph(x):
    return enveloping(x, lambda x: Sphere(x[:3], SPH), True)[0]


def f_dvg(x):
    make = lambda x: Cyl(x[:3], axis_from(x[3], x[4]), 11.5, 198.0)
    score, pose, obj = enveloping(x, make, False)
    if pose:
        T = hand().transforms(pose)
        score += 0.5 * max(0.0, to_plane_deg(obj.a, thumb_plane_normal(T)) - 25.0)
        score += 0.2 * max(0.0, angle_deg(thumb_axis(T), obj.a) - 40.0)
    return score


def f_hook(x):
    obj = Cyl((-15.0, x[0], x[1]), (1, 0, 0), 3.2, 180.0)
    fingers = close_all(obj)
    if fingers is None:
        return 1000.0
    pose = full((10, 0, 0), **fingers)
    T = hand().transforms(pose)
    c = contacts(T, obj)
    per = sorted((min(g(c[f"{f}_{s}"]) for s in SEGS), -(fingers[f][1] - fingers[f][0])) for f in FINGERS)
    return sum(a for a, _ in per[:3]) + 0.05 * sum(b for _, b in per[:3]) + 10 * object_penetration(T, obj)


def box_of(x):
    t = np.radians(x[3]); c, s = np.cos(t), np.sin(t)
    R = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    return Box(x[:3], R, (55.0, 17.5, 44.5))


def f_ext(x):
    obj, abd, flex = box_of(x), x[-2], x[-1]
    fingers = close_all(obj)
    th = hand().close_thumb(abd, flex, obj, step=STEP)
    if fingers is None or th is None:
        return 1000.0
    pose = full((abd, flex, th), **fingers)
    T = hand().transforms(pose)
    c = contacts(T, obj)
    n = obj.R[:, 1]
    per, bad_tilt = [], 0.0
    for f in FINGERS:
        d = hand().joint_points(T, f)
        tilt = to_plane_deg(d[3] - d[2], n)
        per.append(g(c[f"{f}_dist"] - 1.0) + g(c[f"{f}_med"] - 1.0) + 0.3 * max(0.0, tilt - 27.0))
        if c[f"{f}_dist"] <= TOUCH:
            bad_tilt += 0.3 * max(0.0, tilt - 27.0)
    score = sum(sorted(per)[:3]) + 3 * g(c["thumb_dist"]) + bad_tilt
    p = hand().joint_points(T, "thumb")
    score += 0.5 * max(0.0, float((p[3] - obj.c) @ n) + 12.0)      # thumb tip on the palmar face
    return score + 10 * hand_penetration(T) + 10 * object_penetration(T, obj)


# =================================================================================================
# precision grasps: solve the joint angles directly, then put the object between the contact surfaces
def pts_of(T, link, sel):
    h = hand()
    return h.points(T, link)[sel], h.normals(T, link)[sel]


def closest(A, B):
    from scipy.spatial import cKDTree
    d, i = cKDTree(B[0]).query(A[0])
    near = d <= d.min() + 1.0                     # average the contact patch: one point is too noisy
    unit = lambda v: v / max(np.linalg.norm(v), 1e-9)
    return (float(d.min()), A[0][near].mean(0), B[0][i[near]].mean(0),
            unit(A[1][near].mean(0)), unit(B[1][i[near]].mean(0)))


def pinch_pose(x, others=RELAX):
    ti, abd, flex, tt = x[:4]
    return full((abd, flex, tt), index=ti, middle=others, ring=others, pinky=others)


def f_tip(x):
    h = hand(); pose = pinch_pose(x); T = h.transforms(pose)
    d, *_ = closest(pts_of(T, 13, h.tip["thumb"]), pts_of(T, 1, h.tip["index"]))
    a, b = h.joint_points(T, "thumb"), h.joint_points(T, "index")
    u, v = a[3] - a[2], b[3] - b[2]
    ang = np.degrees(np.arccos(np.clip(u @ v / np.linalg.norm(u) / np.linalg.norm(v), -1, 1)))
    return abs(d - 0.5) + 10 * hand_penetration(T) + 0.05 * max(0.0, 80.0 - ang)


def marker_of(x, T):
    h = hand()
    d, a, b, na, nb = closest(pts_of(T, 13, h.mask[13]), pts_of(T, 1, h.mask[1]))
    u = (b - a) / max(d, 1e-9)
    e = np.cross(u, [0, 0, 1.0]); e /= np.linalg.norm(e); f = np.cross(u, e)
    ax = e * np.cos(np.radians(x[4])) + f * np.sin(np.radians(x[4]))
    return Cyl((a + b) / 2, ax, 5.25, 136.0), d, float(na @ nb), a, b


def f_pulp(x):
    h = hand(); pose = pinch_pose(x); T = h.transforms(pose)
    obj, d, opp, a, b = marker_of(x, T)
    score = abs(d - 10.0) + 4 * (1 + opp) + 10 * hand_penetration(T) + 5 * object_penetration(T, obj)
    score += max(0.0, 3.0 - float(obj.sdf(h.points(T, 0)).min()))        # no palm contact
    for key, p, link in (("thumb", a, 13), ("index", b, 1)):          # pads, not the very tips
        tip = T[link][:3, :3] @ h.cloud["tip_" + key] + T[link][:3, 3]
        score += 0.3 * max(0.0, 7.0 - float(np.linalg.norm(p - tip)))
    return score


def key_of(x, T):
    h = hand()
    best = None
    for link in (1, 5):
        r = closest(pts_of(T, 13, h.mask[13]), pts_of(T, link, h.radial[link]))
        if best is None or r[0] < best[0]:
            best = r
    d, a, b, na, nb = best
    u = (b - a) / max(d, 1e-9)
    e = np.cross(u, [0, 0, 1.0]); e /= np.linalg.norm(e); f = np.cross(u, e)
    e1 = e * np.cos(np.radians(x[4])) + f * np.sin(np.radians(x[4]))
    R = np.column_stack([e1, u, np.cross(e1, u)])
    c = (a + b) / 2 - e1 * 14.0                              # the pinch holds the head of the key
    return Box(c, R, (21.5, 1.1, 11.5)), d, float(na @ nb), a, b


def f_lat(x):
    h = hand(); pose = pinch_pose(x, others=75.0); T = h.transforms(pose)
    obj, d, opp, a, b = key_of(x, T)
    return abs(d - 2.0) + 4 * (1 + opp) + 10 * hand_penetration(T) + 5 * object_penetration(T, obj)


def tripod_parts(x):
    ti, tm, abd, flex, tt = x[:5]
    pose = full((abd, flex, tt), index=ti, middle=tm, ring=RELAX + 25, pinky=RELAX + 25)
    return pose, Sphere(x[5:8], 21.35)


def f_tri(x):
    h = hand(); pose, obj = tripod_parts(x); T = h.transforms(pose)
    t = h.gap(T, 13, obj)[1]
    i = h.gap(T, 1, obj)[1]
    m = min(h.gap(T, 6, obj, "radial")[1], h.gap(T, 2, obj, "radial")[1])
    return (abs(t) if t < 0 else t) + g(i) + g(m) + 10 * hand_penetration(T) + 10 * object_penetration(T, obj)


def f_point(x):
    h = hand()
    pose = full((x[0], x[1], x[2]), middle=(87, 87), ring=(87, 87), pinky=(88, 88))
    T = h.transforms(pose)
    d = min(closest(pts_of(T, 13, h.mask[13]), (h.points(T, l), h.normals(T, l)))[0] for l in (10, 6))
    return abs(d - 0.5) + 10 * hand_penetration(T)


# =================================================================================================
SEARCH = {
    # name: (objective, bounds, population multiplier, generations)
    "cylindrical": (f_cyl, [(-45, 35), (-135, -85), (-75, 50), (-30, 30), (-15, 15), (45, 100), (0, 55)], 18, 45),
    "spherical": (f_sph, [(-45, 40), (-165, -70), (-60, 85), (45, 100), (0, 55)], 20, 45),
    "diagonal_volar": (f_dvg, [(-45, 35), (-80, -50), (-115, -20), (20, 90), (-15, 15), (10, 100), (0, 55)], 18, 45),
    "hook": (f_hook, [(-90, -15), (-10, 95)], 40, 40),
    "extension": (f_ext, [(-30, 45), (-135, -50), (-10, 100), (-35, 75), (40, 100), (0, 55)], 18, 45),
    "tip_to_tip": (f_tip, [(15, 88), (30, 100), (0, 55), (0, 90)], 60, 150),
    "pulp_pinch": (f_pulp, [(15, 88), (30, 100), (0, 55), (0, 90), (0, 180)], 50, 150),
    "lateral_pinch": (f_lat, [(40, 88), (10, 90), (0, 55), (0, 90), (0, 180)], 50, 150),
    "tripod_pinch": (f_tri, [(15, 88), (15, 87), (30, 100), (0, 55), (0, 90), (-20, 90), (-140, -30), (-20, 120)],
                     25, 120),
    "index_pointing": (f_point, [(30, 100), (0, 55), (0, 90)], 40, 80),
}

STATIC_POSES = {"full_extension": full((10, 0, 0)), "platform": full((10, 0, 0))}


def solve_x(name):
    f, bounds, pop, gen = SEARCH[name]
    r = differential_evolution(f, bounds, popsize=pop, maxiter=gen, seed=7, tol=1e-9, atol=1e-9,
                               polish=False, workers=4, updating="deferred", init="sobol")
    return [float(v) for v in r.x], float(r.fun)


def realise(name, x):
    """(pose, object) of a solution vector, recomputed with the fine hand model"""
    if name in ("cylindrical", "spherical", "diagonal_volar", "extension"):
        obj = {"cylindrical": lambda: Cyl(x[:3], axis_from(x[3], x[4]), *CYL),
               "spherical": lambda: Sphere(x[:3], SPH),
               "diagonal_volar": lambda: Cyl(x[:3], axis_from(x[3], x[4]), 11.5, 198.0),
               "extension": lambda: box_of(x)}[name]()
        fingers = close_all(obj)
        th = hand().close_thumb(x[-2], x[-1], obj, step=STEP)
        assert fingers is not None and th is not None, name
        return full((x[-2], x[-1], th), **fingers), obj
    if name == "hook":
        obj = Cyl((-15.0, x[0], x[1]), (1, 0, 0), 3.2, 180.0)
        return full((10, 0, 0), **close_all(obj)), obj
    if name in ("tip_to_tip",):
        return pinch_pose(x), None
    if name == "pulp_pinch":
        pose = pinch_pose(x)
        return pose, marker_of(x, hand().transforms(pose))[0]
    if name == "lateral_pinch":
        pose = pinch_pose(x, others=75.0)
        return pose, key_of(x, hand().transforms(pose))[0]
    if name == "tripod_pinch":
        return tripod_parts(x)
    if name == "index_pointing":
        pose = full((x[0], x[1], x[2]), middle=(87, 87), ring=(87, 87), pinky=(88, 88))
        T = hand().transforms(pose)
        tip = hand().joint_points(T, "index")[3]
        return pose, Box(tip + np.array([0, 0, 4.0]), np.eye(3), (25.0, 25.0, 3.9))      # timer button face


def back_off(pose, meta, parts):
    """open thumb and index in half-degree steps until the exact solids no longer intersect"""
    from rom import pose_overlap
    p = dict(pose)
    for k in range(60):
        bad = pose_overlap(meta, parts, None, p)
        if not bad:
            return p, k
        abd, fl, th = p["thumb"]
        p["thumb"] = (abd, fl, max(th - 0.5, 0.0)) if k % 2 == 0 else (abd, max(fl - 0.5, 0.0), th)
        if any("index" in a or "index" in b for a, b, _ in bad) and k % 2 == 0:
            p["index"] = tuple(max(v - 0.5, 0.0) for v in p["index"])
    raise RuntimeError(f"still overlapping: {bad[:3]}")


def dump_obj(o):
    if o is None:
        return None
    if isinstance(o, Sphere):
        return dict(type="sphere", centre=o.c.tolist(), radius=o.r)
    if isinstance(o, Cyl):
        return dict(type="cylinder", centre=o.c.tolist(), axis=o.a.tolist(), radius=o.r, length=o.h)
    return dict(type="box", centre=o.c.tolist(), rotation=o.R.tolist(), half_extents=o.half.tolist())


def load_obj(d):
    if d is None:
        return None
    if d["type"] == "sphere":
        return Sphere(d["centre"], d["radius"])
    if d["type"] == "cylinder":
        return Cyl(d["centre"], d["axis"], d["radius"], d["length"])
    return Box(d["centre"], d["rotation"], d["half_extents"])


if __name__ == "__main__":
    multiprocessing.set_start_method("fork")          # workers inherit the hand model
    sys.modules["gestures"] = sys.modules["__main__"]  # gesture_check imports this module by name
    meta, parts = load_parts()
    coarse, fine = Hand(parts, spacing=2.0), Hand(parts, spacing=1.0)
    precise = Hand(parts, spacing=1.4)             # search model of the pinches
    names = sys.argv[1:] or list(STATIC_POSES) + list(SEARCH)
    done = json.load(open(OUT)) if os.path.exists(OUT) else {}
    for name in names:
        t0 = time.time()
        if name in VARIANTS:
            from gesture_check import checks
            best = None
            for label, size in VARIANTS[name]:
                if name == "cylindrical":
                    CYL = size
                else:
                    SPH = size
                _H, STEP, MARGIN = coarse, 2.0, 0.8
                x, score = solve_x(name)
                _H, STEP, MARGIN = fine, 1.0, 0.0
                pose, obj = realise(name, x)
                met = sum(c["ok"] for c in checks(fine, name, pose, obj))
                print(f"   {name} with {label}: {met} rules, score {score:.2f}", flush=True)
                if best is None or (met, -score) > best[0]:
                    best = ((met, -score), x, score, pose, obj, label)
            _, x, score, pose, obj, label = best
            done[name] = dict(pose={k: [round(float(v), 1) for v in p] for k, p in pose.items()},
                              object=dump_obj(obj), object_label=label, x=x, score=round(score, 2))
            json.dump(done, open(OUT, "w"), indent=1)
            print(f"{name:16} score {score:8.2f}  {time.time() - t0:5.0f}s  {done[name]['pose']}", flush=True)
            continue
        if name in STATIC_POSES:
            _H, STEP = fine, 0.5
            pose, obj, x, score = STATIC_POSES[name], None, None, 0.0
            if name == "platform":                 # plate lying on the most palmar points under it
                T = fine.transforms(pose)
                ymin = min(float(fine.points(T, l)[:, 1].min()) for l in fine.cloud if isinstance(l, (int, np.integer)))
                obj = Cyl((-10.0, ymin - 12.0, -40.0), (0, 1, 0), 129.0, 24.0)
        else:
            _H, STEP, MARGIN = precise if name in PRECISION else coarse, 2.0, 0.8
            x, score = solve_x(name)
            _H, STEP, MARGIN = fine, 1.0, 0.0
            pose, obj = realise(name, x)
        pose = {k: tuple(round(float(v), 1) for v in p) for k, p in pose.items()}
        pose, steps = back_off(pose, meta, parts)
        if steps:
            print(f"   {name}: backed off {steps} half-degree steps to clear the solids", flush=True)
        done[name] = dict(pose={k: [round(float(v), 1) for v in p] for k, p in pose.items()},
                          object=dump_obj(obj), x=x, score=round(score, 2))
        json.dump(done, open(OUT, "w"), indent=1)
        print(f"{name:16} score {score:8.2f}  {time.time() - t0:5.0f}s  {done[name]['pose']}", flush=True)
