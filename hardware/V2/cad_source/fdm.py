"""FDM print compensation and screw retention, applied to the finished part list.

 * dowel holes   : bore radius = pin radius + PIN_CLR_R in every printed part the pin crosses
 * bearing seats : any printed bore that holds a 683ZZ by its OD is re-bored to 3.5 + BEARING_CLR_R
 * M3 screws     : heat-set insert pocket where there is enough material, otherwise the printed
                   part is relieved to the screw's own form (self-tapping) and reported
"""
import numpy as np
import cadquery as cq
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder

from params import *
from common import V, cyl_between, volume

INSERT_M3_R, INSERT_M3_L = 2.0, 4.5


def cylinders(shape):
    out = []
    for f in shape.Faces():
        s = BRepAdaptor_Surface(f.wrapped)
        if s.GetType() == GeomAbs_Cylinder:
            c = s.Cylinder(); o = c.Location(); d = c.Axis().Direction()
            out.append((np.array([o.X(), o.Y(), o.Z()]), np.array([d.X(), d.Y(), d.Z()]), c.Radius(), f))
    return out


def bb(shape):
    b = shape.BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])


def touches(a, b):
    return np.all(a[0] < b[1]) and np.all(b[0] < a[1])


def safe_cut(part, tool, log):
    v0 = volume(part["shape"])
    try:
        r = part["shape"].cut(tool)
    except ValueError:
        log(f"    !! null cut on {part['name']}"); return
    v1 = volume(r)
    if -1.0 < v0 - v1 <= volume(tool) * 1.02 + 1.0:
        part["shape"] = r
    else:
        log(f"    !! implausible cut on {part['name']}: {v0:.0f} -> {v1:.0f}")


def screw_frame(shape):
    """axis (head -> tip), tip point and length of a scaled screw"""
    cyls = cylinders(shape)
    o, a, _, _ = max(cyls, key=lambda t: t[3].Area())
    v, _ = shape.tessellate(0.02, 0.2)
    P = np.array([[p.x, p.y, p.z] for p in v])
    h = (P - o) @ a
    rad = np.linalg.norm((P - o) - h[:, None] * a, axis=1)
    lo, hi = h.min(), h.max()
    r_lo = rad[h < lo + 0.8].max(); r_hi = rad[h > hi - 0.8].max()
    if r_lo > r_hi:                              # head at the low end: axis already points to the tip
        return a, o + a * hi, hi - lo
    return -a, o + a * lo, hi - lo


def ring_fill(hosts, tip, a, length, r0, r1):
    """fraction of an annulus around the screw tip that lies inside printed material"""
    u = np.cross(a, [0, 0, 1.0]) if abs(a[2]) < 0.9 else np.cross(a, [1.0, 0, 0]); u /= np.linalg.norm(u); w = np.cross(a, u)
    n = hit = 0
    for t in np.linspace(0.4, length - 0.3, 6):
        for r in (r0, r1):
            for th in np.linspace(0, 2 * np.pi, 10, endpoint=False):
                p = tip - a * t + r * (np.cos(th) * u + np.sin(th) * w)
                n += 1
                if any(np.all(p > lo) and np.all(p < hi) and s["shape"].isInside(V(*p)) for s, (lo, hi) in hosts):
                    hit += 1
    return hit / n


def apply(PARTS, log):
    printed = [p for p in PARTS if p["kind"] in ("printed", "pad")]
    report = dict(dowel_holes=0, bearing_seats=0, m3_inserts=0, m3_selftap=[])

    for pin in [p for p in PARTS if p["name"].startswith("dowel_")]:
        d, L = (float(x) for x in pin["name"].split("_")[1].split("x"))
        _, a, _, _ = cylinders(pin["shape"])[0]
        lo, hi = bb(pin["shape"]); c = (lo + hi) / 2
        bore = cyl_between(c - a * (L / 2 + 0.3), c + a * (L / 2 + 0.3), d / 2 + PIN_CLR_R)
        for p in printed:
            if touches(bb(bore), bb(p["shape"])) and volume(p["shape"].intersect(bore)) > 0.01:
                safe_cut(p, bore, log); report["dowel_holes"] += 1
    log("  dowel bores opened:", report["dowel_holes"])

    for br in [p for p in PARTS if p["name"].startswith("bearing_")]:
        _, a, _, _ = cylinders(br["shape"])[0]
        lo, hi = bb(br["shape"]); c = (lo + hi) / 2
        for p in printed:
            if not touches((lo - 0.5, hi + 0.5), bb(p["shape"])):
                continue
            for o, d, r, f in cylinders(p["shape"]):
                if abs(abs(d @ a) - 1) < 1e-3 and np.linalg.norm(np.cross(o - c, a)) < 0.15 and 3.4 <= r <= 3.75:
                    safe_cut(p, cyl_between(c - a * 1.6, c + a * 1.6, 3.5 + BEARING_CLR_R), log)
                    report["bearing_seats"] += 1
                    break
    log("  bearing OD seats re-bored:", report["bearing_seats"])

    screws = [p for p in PARTS if p["name"].startswith(("screw_M3x15_csk", "screw_M3_selftap", "screw_M3_flanged"))]
    inserts = []
    for s in screws:
        a, tip, length = screw_frame(s["shape"])
        L = min(INSERT_M3_L, max(length - 2.0, 2.0))
        hosts = [(p, bb(p["shape"])) for p in printed if touches(bb(s["shape"]), bb(p["shape"]))]
        fill = ring_fill(hosts, tip, a, L, 2.4, 2.9) if hosts else 0.0
        if fill >= 0.8:
            pocket = cyl_between(tip - a * L, tip + a * 0.6, INSERT_M3_R)
            for p, _ in hosts:
                safe_cut(p, pocket, log)
            ring = cyl_between(tip - a * L, tip, INSERT_M3_R).cut(cyl_between(tip - a * (L + 1), tip + a, 1.5))
            ring = ring.cut(s["shape"])
            inserts.append(dict(name=f"insert_M3_{len(inserts)+1}", shape=ring, link=s["link"], kind="hardware"))
            report["m3_inserts"] += 1
        else:
            report["m3_selftap"].append((s["name"], round(float(fill), 2)))
        for p, _ in hosts:                       # relieve the shank / head
            if volume(p["shape"].intersect(s["shape"])) > 1e-3:
                safe_cut(p, s["shape"], log)
    PARTS.extend(inserts)
    log("  M3 heat-set inserts:", report["m3_inserts"], " self-tapping:", report["m3_selftap"])
    return report
