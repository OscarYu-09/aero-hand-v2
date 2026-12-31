"""Last-step reliefs for screws that OCC could not subtract as modelled.

usage: python relief.py post            after fdm.py: CMC base / link clearance, cord channels, pad idler pockets
       python relief.py audit.json      then: reliefs for the screw overlaps an audit reports
For every audit overlap between a printed part (or insert) and a screw, the screw is replaced by a
two-step cylinder (head + shank, +0.02 mm) and that is subtracted.
"""
import json, os, sys
import numpy as np
import cadquery as cq

import fdm
from common import CACHE, V, box, cyl_between, volume, cut_all, is_valid


def proxy(screw):
    a, tip, length, rmax = fdm.screw_frame(screw)
    v, _ = screw.copy().tessellate(0.02, 0.2)
    P = np.array([[p.x, p.y, p.z] for p in v])
    head = tip - a * length
    h = (P - head) @ a
    rad = np.linalg.norm((P - head) - h[:, None] * a, axis=1)
    shank = float(rad[h > 0.6 * length].max())
    head_len = float(h[rad > shank + 0.3].max()) if (rad > shank + 0.3).any() else 0.0
    out = [cyl_between(head - a * 0.05, tip + a * 0.05, shank + 0.02)]
    if head_len > 0:
        out.append(cyl_between(head - a * 0.05, head + a * (head_len + 0.02), rmax + 0.02))
    return out


def cmc_link_relief(meta, by, gap=0.3):
    """remove from the CMC base everything the link's pin-2 end passes through (relative motion)"""
    from audit import _moved, bbox
    from kin import AXES, ABD_MIN, ABD_MAX, rot
    A, a = AXES["thumb_abd"]; a = a / np.linalg.norm(a)
    S = np.array(meta["abd"]["S"]); P1 = np.array(meta["abd"]["P1"])
    d = A - S; d -= a * (d @ a)
    P2 = P1 + d
    ball = cq.Solid.makeSphere(30.0, V(*P2), angleDegrees1=-90, angleDegrees2=90, angleDegrees3=360)
    end = by["thumb_abd_link"]["shape"].copy().intersect(ball)
    u = np.cross(a, d); u /= np.linalg.norm(u); w = np.cross(a, u)
    base = by["thumb_cmc_base"]; before = volume(base["shape"])
    for th in range(ABD_MIN, ABD_MAX + 1, 5):
        T16 = rot(A, a, th)
        p1 = rot(S, a, th)[:3, :3] @ P1 + rot(S, a, th)[:3, 3]
        B = np.eye(4); B[:3, 3] = p1 - P1
        moved = _moved(end, np.linalg.inv(T16) @ B)
        for off in (np.zeros(3), u * gap, -u * gap, w * gap, -w * gap, a * gap, -a * gap):
            t = moved.translate(V(*off))
            if volume(base["shape"].copy().intersect(t.copy())) > 1e-3:
                base["shape"] = cut_all(base["shape"], [t], "cmc relief")
    print(f"thumb_cmc_base relieved for the link: -{before - volume(base['shape']):.1f} mm3 of {before:.0f}, valid {is_valid(base['shape'])},"
          f" solids {len(base['shape'].Solids())}")


CHANNEL_R = 1.0                                       # 2 mm hole around the 0.8 mm cord


def cord_channels(meta, by):
    """Open the cord's way into the parts the new palm routing enters.

    Finger bases: the straight approach to the palm idler.  Thumb CMC base: the two cords from the
    palm arrive fixed in space while the base swings, so the slot is swept over the abduction range.
    """
    from kin import AXES, ABD_MIN, ABD_MAX, rot
    T = meta["tendons"]
    for f in ("index", "middle", "ring", "pinky"):
        P0, P1 = np.array(T[f][0]), np.array(T[f][1])
        u = (P0 - P1) / np.linalg.norm(P0 - P1)
        part = by[f + "_finger_base"]; before = volume(part["shape"])
        part["shape"] = cut_all(part["shape"], [cyl_between(P1 - u * 1.0, P0 + u * 1.0, CHANNEL_R)], f + " channel")
        print(f"{part['name']}: cord channel -{before - volume(part['shape']):.1f} mm3, valid {is_valid(part['shape'])}")
    A, a = AXES["thumb_abd"]
    part = by["thumb_cmc_base"]; before = volume(part["shape"])
    for n in ("pull", "flex"):
        p, q = np.array(T[n][-2]), np.array(T[n][-1])            # last fixed span, ends on the idler at the axis
        u = (q - p) / np.linalg.norm(q - p)
        for th in range(ABD_MIN, ABD_MAX + 1, 5):
            M = np.linalg.inv(rot(A, a, th))
            p2, q2 = M[:3, :3] @ p + M[:3, 3], M[:3, :3] @ (q + u * 0.8) + M[:3, 3]
            tool = cyl_between(p2, q2, CHANNEL_R)
            if volume(part["shape"].copy().intersect(tool.copy())) > 0.02:
                part["shape"] = cut_all(part["shape"], [tool], f"cmc {n} slot {th}")
    print(f"thumb_cmc_base: cord slots -{before - volume(part['shape']):.1f} mm3 of {before:.0f}, valid {is_valid(part['shape'])},"
          f" solids {len(part['shape'].Solids())}")


def idler_slots(meta, by):
    """The four finger idlers sit in the palmar shell between two blind bores, so a 10 mm pin cannot
    be put in.  Open a U-slot to the outer palm face: bearing and pin drop in from outside, the palm
    pad covers them, a drop of CA on the pin ends keeps them there."""
    part = by["palm_front_shell"]; before = volume(part["shape"])
    for n, c, ax in meta["idlers"]:
        if n == "pull":
            continue                                    # open clevis on the sled, pin slides in from the end
        x, y, z = c
        part["shape"] = cut_all(part["shape"], [box(x - 5.0, x + 5.0, y - 16.0, y, z - 1.5, z + 1.5),
                                                box(x - 2.0, x + 2.0, y - 16.0, y, z - 4.3, z + 4.3)], "idler slot " + n)
    print(f"palm_front_shell: idler insertion slots -{before - volume(part['shape']):.0f} mm3, valid {is_valid(part['shape'])},"
          f" solids {len(part['shape'].Solids())}")


def pad_idlers(meta, by, parts):
    """pockets in the palm pad around the idler bearings and their pins"""
    for p in parts:
        if not p["name"].startswith("palm_pad"):
            continue
        before = volume(p["shape"])
        for n, c, ax in meta["idlers"]:
            if n == "pull":
                continue
            x, y, z = c                                  # a box: OCC could not subtract a cylinder from the pad here
            tool = box(x - 2.2, x + 2.2, y - 4.3, y + 4.3, z - 4.3, z + 4.3)
            if volume(p["shape"].copy().intersect(tool.copy())) > 0.02:
                p["shape"] = cut_all(p["shape"], [tool], "pad idler " + n)
        print(f"{p['name']}: idler pockets -{before - volume(p['shape']):.1f} mm3")


if __name__ == "__main__":
    d = os.path.join(CACHE, "v2parts")
    meta, parts = fdm.load(d)
    by = {p["name"]: p for p in parts}
    if sys.argv[1] == "post":
        cmc_link_relief(meta, by)
        cord_channels(meta, by)
        idler_slots(meta, by)
        pad_idlers(meta, by, parts)
        overlaps = []
    else:
        overlaps = json.load(open(sys.argv[1]))["overlaps"]
    for a, b, v in overlaps:
        for part, screw in ((a, b), (b, a)):
            if screw.startswith("screw_") and part in by and (by[part]["kind"] == "printed" or part.startswith("insert_")):
                before = volume(by[part]["shape"])
                by[part]["shape"] = cut_all(by[part]["shape"], proxy(by[screw]["shape"]), part)
                print(f"{part} relieved for {screw}: -{before - volume(by[part]['shape']):.2f} mm3, valid {is_valid(by[part]['shape'])}")
    fdm.save(d, parts, {k: v for k, v in meta.items() if k != "parts"})
