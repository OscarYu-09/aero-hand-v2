"""Print-fit test coupon: the exact bore sizes used in the hand, in 3 steps each.

usage: python coupon.py          (writes ../stl_coupon/fit_coupon.stl and .step)
Print it first with the same filament and profile as the hand, pick the step that fits, and adjust
PIN_CLR_R / BEARING_CLR_R in params.py if the middle (nominal) hole is not the best one.
Rows, from the notched corner:  1.5 mm pin | 3 mm pin | 683ZZ OD | M3 insert | M4 insert
Columns:                        nominal -0.1 | nominal | nominal +0.1   (on the radius)
"""
import os
import cadquery as cq

from common import HERE, V
from params import PIN_CLR_R, BEARING_CLR_R

ROWS = [("pin 1.5", 0.75 + PIN_CLR_R, 8.0), ("pin 3", 1.5 + PIN_CLR_R, 8.0), ("683ZZ", 3.5 + BEARING_CLR_R, 3.2),
        ("insert M3", 2.0, 4.5), ("insert M4", 2.6, 6.0)]
PITCH_X, PITCH_Y, T = 14.0, 13.0, 9.0

if __name__ == "__main__":
    w, h = PITCH_X * 3 + 6, PITCH_Y * len(ROWS) + 6
    body = cq.Workplane("XY").box(w, h, T, centered=False).edges("|Z").fillet(2.0)
    body = body.cut(cq.Workplane("XY").polyline([(-0.1, -0.1), (6, -0.1), (-0.1, 6)]).close().extrude(T + 1))
    for j, (_, r, depth) in enumerate(ROWS):
        for i, d in enumerate((-0.1, 0.0, 0.1)):
            x, y = 3 + PITCH_X * (i + 0.5), 3 + PITCH_Y * (j + 0.5)
            body = body.cut(cq.Workplane("XY").workplane(offset=T - depth).center(x, y).circle(r + d).extrude(depth + 1))
    out = os.path.join(HERE, "..", "stl_coupon"); os.makedirs(out, exist_ok=True)
    cq.exporters.export(body, os.path.join(out, "fit_coupon.stl"), tolerance=0.01, angularTolerance=0.1)
    cq.exporters.export(body, os.path.join(out, "fit_coupon.step"))
    print("coupon written", round(w), "x", round(h), "x", T)
