"""Straight-line driver access for every M3 / M4 screw (Loop 6).

A cylinder of the driver's blade radius is extended TOOL_LEN mm out of the screw head, and every
solid it meets is listed.  Parts that are only fitted *after* the screw in the build order do not
block it (they have to come off again for service; that is reported in the 'remove first' column).

usage: python tool_access.py [out.md]
"""
import os, re, sys
import numpy as np

from audit import load_parts
from fdm import Probe, screw_frame, bb, touches
from common import cyl_between, volume

TOOL_LEN = 40.0
BLADE_R = {"M3": 1.6, "M4": 2.0}                 # 2.5 mm / 3 mm hex keys (across corners / 2, rounded up)

# build order: a part can only obstruct a screw if it is fitted in the same or an earlier step.
# Steps 0-3 are two separate bench sub-assemblies (thumb sled, finger plate): they cannot obstruct
# each other until both go into the dorsal shell.
STEPS = ["finger and thumb linkages (bench)", "thumb sled: servos", "thumb sled: spools and lever", "finger plate: servos",
         "finger plate: spools", "both chassis into dorsal shell", "finger bases and springs", "palmar shell", "pads"]
THUMB, PLATE = ("flex", "pull", "abd"), ("index", "middle", "ring", "pinky")
JOIN = 5
FINGERS = ("index", "middle", "ring", "pinky", "thumb_")


def step_of(p):
    """(step, sub-assembly or None)"""
    n, link = p["name"], p["link"]
    if n.startswith("palm_pad"):
        return 8, None
    if n.startswith(("palm_front", "screw_M4x20", "insert_M4_shell")):
        return 7, None
    if n.startswith(("screw_M3x15_csk", "insert_M3")) or re.match(r"(index|middle|ring|pinky)_(finger_base|mcp_knuckle)", n):
        return 6, None
    if n.startswith(("screw_M4x12_finger", "screw_M4x10_sled", "palm_rear")):
        return JOIN, None
    servo = re.match(r"(?:DS3215|spool|screw_M3x8_spool|screw_M4x10|insert_M4)_(index|middle|ring|pinky|flex|pull|abd)", n)
    group = None
    if servo:
        group = "thumb" if servo.group(1) in THUMB else "plate"
    elif n.startswith(("chassis_thumb", "thumb_abd", "screw_M3x8_abd", "dowel_3x10_abd")):
        group = "thumb"
    elif n.startswith(("chassis_finger", "insert_M4_chassis")):
        group = "plate"
    if group:
        spool = n.startswith(("spool_", "screw_M3x8", "thumb_abd", "dowel_3x10_abd"))
        return (1 if group == "thumb" else 3) + int(spool), group
    if link not in (0, "bar"):
        return 0, None
    return JOIN, None


def blocks(q, s):
    """is q in the way while screw s is being driven for the first time?"""
    (kq, gq), (ks, gs) = step_of(q), step_of(s)
    if kq > ks:
        return False
    return not (ks < JOIN and gq and gs and gq != gs)


def main(out=None):
    meta, parts = load_parts()
    screws = [p for p in parts if p["name"].startswith("screw_")]
    boxes = [bb(p["shape"]) for p in parts]
    probes = {}
    rows = []
    for s in screws:
        size = "M4" if "M4" in s["name"] else "M3"
        a, tip, length, rmax = screw_frame(s["shape"])
        head = tip - a * length
        p0, p1 = head - a * 0.3, head - a * (0.3 + TOOL_LEN)
        r = BLADE_R[size]
        tool = cyl_between(p0, p1, r)
        tb = bb(tool)
        hits = []
        for i, q in enumerate(parts):
            if q is s or q["kind"] == "flex" or not touches(tb, boxes[i]):
                continue
            if i not in probes:
                probes[i] = Probe(q["shape"])
            pr = probes[i]
            if pr.near_line(p0, p1, r - 0.05) or any(pr.inside(p0 + (p1 - p0) * t) for t in np.linspace(0, 1, 41)):
                if volume(tool.intersect(q["shape"])) > 0.05:
                    hits.append(q)
        k = step_of(s)[0]
        blocking = sorted({q["name"] for q in hits if blocks(q, s)})
        later = sorted({q["name"] for q in hits if not blocks(q, s)})
        rows.append((s["name"], size, STEPS[k], blocking, later))
    n_ok = sum(not b for *_, b, _ in rows)
    lines = ["# Tool access audit (M3 / M4)", "",
             f"Driver envelope: blade radius {BLADE_R['M3']} mm (M3) / {BLADE_R['M4']} mm (M4), straight, {TOOL_LEN:.0f} mm long, on the screw axis.",
             f"**{n_ok} of {len(rows)} screws have a clear path at the build step where they are fitted.**", "",
             "| screw | size | build step | blocked by (already fitted) | remove first for service (fitted later or in the other chassis) |",
             "|---|---|---|---|---|"]
    for name, size, st, b, l in sorted(rows, key=lambda t: (not t[3], t[0])):
        lines.append(f"| {name} | {size} | {st} | {', '.join(b) or '-'} | {', '.join(l) or '-'} |")
    text = "\n".join(lines) + "\n"
    if out:
        open(out, "w").write(text)
    print(f"{n_ok}/{len(rows)} clear at build step")
    for name, size, st, b, l in rows:
        if b:
            print("  BLOCKED", name, "by", b)
    fingers_in_the_way = [(n, l) for n, _, _, _, l in rows if any(x.startswith(FINGERS) and not x.startswith("thumb_abd") for x in l)]
    print("screws whose service needs a finger part removed:", len(fingers_in_the_way))
    for n, l in fingers_in_the_way[:20]:
        print("  ", n, l)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else None)
