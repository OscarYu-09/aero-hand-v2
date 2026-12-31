"""7-DoF / 16-joint kinematics of the V2 hand (axes from upstream Motion_Study mates, x SCALE).
Link ids follow the upstream rigid groups: 0 palm; index MCP/PIP/DIP = 9/5/1, middle 10/6/2,
ring 11/7/3, pinky 12/8/4; thumb CMC base 16, CMC flex 15, MCP 14, IP 13; abduction crank 17."""
import numpy as np
from params import SCALE

def _n(v):
    v = np.array(v, float); return v / np.linalg.norm(v)

def _j(p, d):
    return (np.array(p, float) * SCALE, _n(d))

AXES = {                                      # positive angle = flexion / opposition
    "index_mcp":  _j((26.32, -1.29, -0.75), (0.998, -0.035, -0.052)),
    "index_pip":  _j((32.85, -2.97, 41.96), (0.998, -0.035, -0.052)),
    "index_dip":  _j((29.67, -2.85, 64.16), (0.998, -0.035, -0.052)),
    "middle_mcp": _j((3.2, 0.0, 0.0), (1, 0, 0)),
    "middle_pip": _j((-7.54, -1.46, 43.0), (1, 0, 0)),
    "middle_dip": _j((3.2, -1.45, 65.0), (1, 0, 0)),
    "ring_mcp":   _j((-31.32, -1.46, -1.01), (0.998, 0.035, 0.052)),
    "ring_pip":   _j((-32.85, -2.97, 41.96), (0.998, 0.035, 0.052)),
    "ring_dip":   _j((-29.67, -2.85, 64.16), (0.998, 0.035, 0.052)),
    "pinky_mcp":  _j((-53.91, -4.21, -14.46), (0.992, 0.07, 0.105)),
    "pinky_pip":  _j((-46.48, -5.15, 29.54), (0.992, 0.07, 0.105)),
    "pinky_dip":  _j((-45.35, -5.06, 51.79), (0.992, 0.07, 0.105)),
    "thumb_abd":  _j((15.48, -14.5, -66.54), (0.342, 0.0, -0.94)),
    # thumb flexion axes taken from the STEP dowel pins (the motion study holds the thumb abducted)
    "thumb_flex": _j((35.65, -28.09, -79.21), (-0.524, -0.715, -0.462)),
    "thumb_mcp":  _j((59.05, -52.83, -67.51), (-0.524, -0.715, -0.462)),
    "thumb_ip":   _j((78.20, -73.52, -57.25), (-0.524, -0.715, -0.462)),
}
FINGER_LINKS = {"index": (9, 5, 1), "middle": (10, 6, 2), "ring": (11, 7, 3), "pinky": (12, 8, 4)}
THUMB_LINKS = (16, 15, 14, 13)
LINK_NAMES = {0: "palm", 16: "thumb_cmc_base", 15: "thumb_metacarpal", 14: "thumb_proximal", 13: "thumb_distal", 17: "thumb_abd_crank"}
for f, (a, b, c) in FINGER_LINKS.items():
    LINK_NAMES.update({a: f + "_proximal", b: f + "_medial", c: f + "_distal"})

# Joint angles are relative to the pose of the upstream STEP. For thumb abduction that pose is
# URDF abd = 55 deg, so the URDF range 0..100 deg is -55..+45 here (-55 = thumb fully open).
ABD_STEP_URDF = 55
# The linkage keep-outs are swept over the full -55..+45, but at -55 the thumb metacarpal touches the
# flex servo and its tab screw, so the usable (verified) range is -45..+45 = URDF 10..100 deg.
ABD_SWEEP_MIN = -ABD_STEP_URDF
ABD_MIN, ABD_MAX = -45, 100 - ABD_STEP_URDF
LIMITS = {"thumb_abd": ABD_MAX, "thumb_flex": 55, "thumb_mcp": 90, "thumb_ip": 90}
for f in FINGER_LINKS:
    for s in ("mcp", "pip", "dip"):
        LIMITS[f"{f}_{s}"] = 90

def rot(point, axis, deg):
    th = np.radians(deg); x, y, z = axis
    c, s = np.cos(th), np.sin(th)
    R = np.array([[c + x*x*(1-c), x*y*(1-c) - z*s, x*z*(1-c) + y*s],
                  [y*x*(1-c) + z*s, c + y*y*(1-c), y*z*(1-c) - x*s],
                  [z*x*(1-c) - y*s, z*y*(1-c) + x*s, c + z*z*(1-c)]])
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = point - R @ point
    return T

def link_transforms(q):
    """q: joint angles (deg) by AXES key -> {link id: 4x4}"""
    T = {0: np.eye(4)}
    for f, links in FINGER_LINKS.items():
        M = np.eye(4)
        for link, s in zip(links, ("mcp", "pip", "dip")):
            M = M @ rot(*AXES[f"{f}_{s}"], q.get(f"{f}_{s}", 0.0))
            T[link] = M
    M = np.eye(4)
    for link, s in zip(THUMB_LINKS, ("abd", "flex", "mcp", "ip")):
        M = M @ rot(*AXES[f"thumb_{s}"], q.get(f"thumb_{s}", 0.0))
        T[link] = M
    return T
