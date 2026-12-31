"""Open -> fist -> open animation (GIF) from the same poses the overlap audit uses.

usage: python animate.py ../renders/V2_kinematics.gif     render
       python animate.py --poses                          print the JSON poses to audit
The thumb starts abducted at the open end of its range; cords and springs are not drawn (they are
modelled at the rest pose only).
"""
import json, os, sys, tempfile
import numpy as np
from PIL import Image

from audit import load_parts, posed, pose_angles

STEPS = (0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0)


def angles(k):
    a, b = pose_angles("open"), pose_angles("fist")
    return {n: round(a.get(n, 0.0) + (b.get(n, 0.0) - a.get(n, 0.0)) * k, 2) for n in set(a) | set(b)}


if __name__ == "__main__":
    if sys.argv[1] == "--poses":
        for k in STEPS:
            print(k, json.dumps(angles(k), separators=(",", ":")))
        sys.exit()
    import render_views as rv
    meta, parts = load_parts()
    frames = []
    with tempfile.TemporaryDirectory() as tmp:
        for i, k in enumerate(STEPS):
            P = [p for p in posed(meta, parts, angles(k)) if p["kind"] != "flex"]
            png = os.path.join(tmp, f"{i:02d}.png")
            rv.render(rv.items(P, tag=f"f{i}:"), rv.ISO, png, size=(800, 1000))
            frames.append(Image.open(png).convert("P", palette=Image.ADAPTIVE))
    seq = frames + frames[-2:0:-1]
    hold = [600 if i in (0, len(STEPS) - 1) else 110 for i in range(len(seq))]
    seq[0].save(sys.argv[1], save_all=True, append_images=seq[1:], duration=hold, loop=0, optimize=True)
    print("frames", len(seq))
