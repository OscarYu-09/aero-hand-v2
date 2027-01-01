"""Checks every solved gesture against the AHAP posture rules and the exact solid-overlap test.

usage: python gesture_check.py            adds servo angles, checks and overlaps to ../gestures.json
"""
import json, os
import numpy as np

from audit import load_parts
from gestures import (OUT, TOUCH, load_obj, angle_deg, to_plane_deg, thumb_plane_normal, seg_links)
from handmodel import FINGERS, SEGS, TLINK, Hand
from rom import pose_overlap, servo_deg

INFO = {
    # name: (title, AHAP code, Feix class, AHAP / YCB object, thumb position)
    "full_extension": ("Full hand extension", "-", "not a grasp (reference pose)", "none", "-"),
    "cylindrical": ("Cylindrical grip", "CG", "#1 Large Diameter: power, palm opposition, VF2 = 2-5", "Master Chef can, dia 102 x 139 (T14)", "abducted"),
    "spherical": ("Spherical grip", "SG", "#11 Power Sphere: power, palm opposition, VF2 = 2-5", "softball, dia 96 (T11)", "abducted"),
    "pulp_pinch": ("Pulp pinch", "PP", "#9 Palmar Pinch: precision, pad opposition, VF2 = 2", "small marker, dia 10.5 (T08)", "abducted"),
    "tripod_pinch": ("Tripod pinch", "TP", "#14 Tripod: precision, pad opposition, VF2 = 2-3", "golf ball, dia 42.7 (T21)", "abducted"),
    "lateral_pinch": ("Lateral pinch", "LP", "#16 Lateral: intermediate, side opposition, VF2 = 2", "key, 2.2 thick (T25)", "adducted"),
    "hook": ("Hook grip", "H", "#15 Fixed Hook: power, palm opposition, VF2 = 2-5", "rope, dia 6.4 (T19)", "adducted / out of the way"),
    "diagonal_volar": ("Diagonal volar grip", "DVG", "#4 Adducted Thumb (closest class, mapping made here)", "Phillips screwdriver, dia 23 (T06)", "adducted"),
    "extension": ("Extension grip", "EG", "#22 Parallel Extension: precision, pad opposition, VF2 = 2-5", "pudding box, 35 thick (T22)", "adducted"),
    "platform": ("Platform posture", "P", "not a grasp (non-prehensile, excluded by Feix)", "plate, dia 258 x 24 (T18)", "-"),
    "index_pointing": ("Index pointing", "IP", "not a grasp (AHAP non-grasping posture)", "timer button (T09)", "-"),
    "tip_to_tip": ("Tip-to-tip pinch", "- (not an AHAP type)", "#24 Tip Pinch: precision, pad opposition, VF2 = 2", "none (tips meet)", "abducted"),
}


def checks(h, name, pose, obj):
    import gestures
    gestures._H = h                                    # closest() / pts_of() work on this model
    T = h.transforms(pose)
    out = []

    def add(rule, value, ok):
        out.append(dict(rule=rule, measured=value, ok=bool(ok)))

    def gap(link, side="palm"):
        return h.gap(T, link, obj, side)[1]

    def fgap(f, seg, side="palm"):
        return gap(seg_links(f)[seg], side)

    def thumb_touch(segs=("prox", "dist")):
        d = {s: gap(TLINK[s]) for s in segs}
        s = min(d, key=d.get)
        return f"{s} phalanx gap {max(d[s], 0):.1f} mm", d[s] <= TOUCH

    def palm():
        d = float(obj.sdf(h.points(T, 0)).min())
        return f"gap {max(d, 0):.1f} mm", d <= TOUCH

    def all_phalanges():
        good = [f for f in FINGERS if all(fgap(f, s) <= TOUCH for s in SEGS)]
        part = {f: "".join(s[0] for s in SEGS if fgap(f, s) <= TOUCH) or "-" for f in FINGERS}
        txt = "; ".join(f"{f} {len(part[f].replace('-', ''))}/3 ({part[f]})" for f in FINGERS)
        return txt, len(good) >= 3

    def any_phalanx():
        good = [f for f in FINGERS if min(fgap(f, s) for s in SEGS) <= TOUCH]
        return f"{len(good)} fingers ({', '.join(good)})", len(good) >= 3

    def phalanx_angles():
        worst, who = 0.0, ""
        for f in list(FINGERS) + ["thumb"]:
            p = h.joint_points(T, f)
            for i in range(3):
                a = to_plane_deg(p[i + 1] - p[i], np.array([0, 1.0, 0]))
                if a > worst:
                    worst, who = a, f
        return worst, who

    if name == "full_extension":
        a, who = phalanx_angles()
        add("every phalanx lies in the palm plane (within 5 deg)", f"largest {a:.1f} deg ({who})", a <= 5)
    elif name == "platform":
        add("object contacts the palm", *palm())
        a, who = phalanx_angles()
        add("angle between every phalanx and the palm < 30 deg", f"largest {a:.1f} deg ({who})", a < 30)
    elif name == "index_pointing":
        d = min(gap(1, "any"), 60)
        add("palmar side or tip of the index distal phalanx contacts the object", f"gap {max(d, 0):.1f} mm", d <= TOUCH)
        o = min(min(gap(l, "any") for l in seg_links(f).values()) for f in ("middle", "ring", "pinky"))
        add("no other finger touches the button (extra check, not an AHAP rule)", f"nearest {o:.0f} mm", o > 10)
    elif name == "hook":
        add("object contacts the palmar side of at least 3 long fingers", *any_phalanx())
    elif name in ("cylindrical", "spherical"):
        if name == "cylindrical":
            p = h.joint_points(T, "thumb")
            a = angle_deg(p[3] - p[1], obj.a)
            add("thumb main axis vs object axis > 60 deg", f"{a:.0f} deg", a > 60)
        add("palmar side of the thumb contacts", *thumb_touch())
        add("all phalanges of at least 3 long fingers contact", *all_phalanges())
        add("palm contacts", *palm())
    elif name == "diagonal_volar":
        a = to_plane_deg(obj.a, thumb_plane_normal(T))
        add("thumb-phalanx plane vs object symmetry plane < 30 deg", f"{a:.0f} deg", a < 30)
        add("palmar side of the thumb contacts", *thumb_touch())
        add("palm contacts", *palm())
        add("at least 3 long fingers contact", *any_phalanx())
    elif name == "lateral_pinch":
        add("palmar side of the thumb distal phalanx contacts", *thumb_touch(("dist",)))
        d = min(fgap("index", s, "radial") for s in ("med", "dist"))
        add("radial side of the index finger contacts", f"gap {max(d, 0):.1f} mm", d <= TOUCH)
    elif name == "pulp_pinch":
        add("palmar side of the thumb distal phalanx contacts", *thumb_touch(("dist",)))
        d = fgap("index", "dist")
        add("palmar side of one long-finger distal phalanx contacts", f"index, gap {max(d, 0):.1f} mm", d <= TOUCH)
        o = min(min(fgap(f, s) for s in SEGS) for f in ("middle", "ring", "pinky"))
        add("no other long finger touches", f"nearest {o:.0f} mm", o > TOUCH)
        d = float(obj.sdf(h.points(T, 0)).min())
        add("no contact with the palm", f"nearest {d:.0f} mm", d > TOUCH)
    elif name == "tripod_pinch":
        add("palmar side of the thumb distal phalanx contacts", *thumb_touch(("dist",)))
        d = fgap("index", "dist")
        add("palmar side of the index distal phalanx contacts", f"gap {max(d, 0):.1f} mm", d <= TOUCH)
        d = min(fgap("middle", s, "radial") for s in ("med", "dist"))
        add("radial side of the middle finger contacts", f"gap {max(d, 0):.1f} mm", d <= TOUCH)
    elif name == "extension":
        add("palmar side of the thumb contacts", *thumb_touch())
        good, txt = [], []
        n = obj.R[:, 1]
        for f in FINGERS:
            m, d = fgap(f, "med"), fgap(f, "dist")
            p = h.joint_points(T, f)
            a = to_plane_deg(p[3] - p[2], n)
            txt.append(f"{f} med {max(m, 0):.1f} / dist {max(d, 0):.1f} mm, {a:.0f} deg")
            if m <= TOUCH and d <= TOUCH:
                good.append((f, a))
        add("distal and intermediate phalanges of at least 3 long fingers contact", f"{len(good)} fingers", len(good) >= 3)
        touching = [f for f in FINGERS if fgap(f, "dist") <= TOUCH]
        angs = [to_plane_deg(h.joint_points(T, f)[3] - h.joint_points(T, f)[2], n) for f in touching]
        add("distal phalanx axes vs object side < 30 deg",
            f"largest {max(angs):.0f} deg" if angs else "no distal contact", bool(angs) and max(angs) < 30)
        p = h.joint_points(T, "thumb")
        s = float((p[3] - obj.c) @ n)
        add("thumb and fingers on opposite large faces", f"thumb tip {s:+.0f} mm from box mid-plane", s < 0)
        out.append(dict(rule="per finger", measured="; ".join(txt), ok=True, info=True))
    elif name == "tip_to_tip":
        from gestures import closest, pts_of
        d = closest(pts_of(T, 13, h.tip["thumb"]), pts_of(T, 1, h.tip["index"]))[0]
        add("thumb tip meets index tip (Feix tip pinch)", f"gap {d:.1f} mm", d <= TOUCH)
    return out


if __name__ == "__main__":
    meta, parts = load_parts()
    h = Hand(parts, spacing=0.8)
    data = json.load(open(OUT))
    for name, e in data.items():
        pose = {k: tuple(v) for k, v in e["pose"].items()}
        obj = load_obj(e["object"])
        e["info"] = dict(zip(("title", "ahap", "feix", "object", "thumb_position"), INFO[name]))
        e["info"]["object"] = e.get("object_label", e["info"]["object"])
        e["servo_deg"] = servo_deg(pose)
        e["checks"] = checks(h, name, pose, obj)
        T = h.transforms(pose)
        e["object_penetration_mm"] = round(max([0.0] + [-float(obj.sdf(h.points(T, l)).min())
                                           for l in h.cloud if isinstance(l, (int, np.integer))]), 2) if obj else 0.0
        e["solid_overlaps"] = pose_overlap(meta, parts, None, pose)
        ok = [c["ok"] for c in e["checks"] if not c.get("info")]
        e["rules_met"] = [sum(ok), len(ok)]
        abd, fl, th = pose["thumb"]
        e["sdk_joint_positions"] = [abd, fl, th, th] + [v for f in FINGERS for v in (pose[f][0], pose[f][1], pose[f][1])]
        json.dump(data, open(OUT, "w"), indent=1)
        print(f"{name:16} rules {sum(ok)}/{len(ok)}  sink {e['object_penetration_mm']} mm  overlaps {e['solid_overlaps'][:3]}", flush=True)
        for c in e["checks"]:
            print(f"      {'ok  ' if c['ok'] else 'FAIL'} {c['rule']}: {c['measured']}")
