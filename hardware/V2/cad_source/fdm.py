"""FDM print compensation and screw retention, applied to the finished part list.

 * dowel holes   : bore radius = pin radius + PIN_CLR_R in every printed part the pin crosses
 * bearing seats : any printed bore that holds a 683ZZ by its OD is re-bored to 3.5 + BEARING_CLR_R
 * M3 screws     : heat-set insert pocket where there is enough material, otherwise the printed
                   part is relieved to the screw's own form (self-tapping) and reported

build.py saves the parts as they are before this stage (cache/pre_fdm) and then calls run_stage();
`python fdm.py` repeats only this stage.
"""
import json, os, time
import numpy as np
import cadquery as cq
from scipy.spatial import cKDTree
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BinTools import BinTools
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.TopAbs import TopAbs_IN
from OCP.TopoDS import TopoDS_Shape
from OCP.gp import gp_Pnt

from params import *
import common
from common import V, CACHE, HERE, cyl_between, volume, cut_all, fuse_valid, repaired, is_valid

INSERT_M3_R, INSERT_M3_L = 2.0, 4.5


def save(d, parts, meta):
    os.makedirs(d, exist_ok=True)
    for f in os.listdir(d):
        os.remove(os.path.join(d, f))
    manifest = []
    for p in parts:
        BinTools.Write_s(p["shape"].wrapped, os.path.join(d, p["name"] + ".brep"))
        manifest.append(dict(name=p["name"], link=p["link"], kind=p["kind"], volume=volume(p["shape"])))
    json.dump(dict(meta, parts=manifest), open(os.path.join(d, "manifest.json"), "w"), indent=1)


def load(d):
    meta = json.load(open(os.path.join(d, "manifest.json")))
    parts = []
    for p in meta["parts"]:
        s = TopoDS_Shape(); BinTools.Read_s(s, os.path.join(d, p["name"] + ".brep"))
        parts.append(dict(name=p["name"], link=p["link"], kind=p["kind"], shape=cq.Shape.cast(s)))
    return meta, parts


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


class Probe:
    """fast 'is something of this part near that line' / 'is this point inside' queries"""
    def __init__(self, shape):
        v, t = shape.copy().tessellate(0.05, 0.3)
        P = np.array([[p.x, p.y, p.z] for p in v]); T = P[np.array(t)]
        area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1) / 2
        n = np.minimum((area / 0.06).astype(int) + 1, 4000)
        rng = np.random.default_rng(0)
        idx = np.repeat(np.arange(len(T)), n)
        w = rng.dirichlet((1, 1, 1), len(idx))
        self.tree = cKDTree(np.vstack([np.einsum("ni,nij->nj", w, T[idx]), P]))
        self.cls = BRepClass3d_SolidClassifier(shape.wrapped)
        self.box = bb(shape)

    def inside(self, p):
        if not (np.all(p > self.box[0]) and np.all(p < self.box[1])):
            return False
        self.cls.Perform(gp_Pnt(*[float(x) for x in p]), 1e-6)
        return self.cls.State() == TopAbs_IN

    def crosses(self, p0, p1, r):
        """material of the part comes within r of the segment (surface nearby, or the axis runs inside it)"""
        return self.near_line(p0, p1, r) or any(self.inside(p0 + (p1 - p0) * t) for t in np.linspace(0.02, 0.98, 9))

    def near_line(self, p0, p1, r):
        L = np.linalg.norm(p1 - p0)
        pts = p0 + (p1 - p0) * np.linspace(0, 1, int(L / 0.25) + 2)[:, None]
        d, _ = self.tree.query(pts, distance_upper_bound=r)
        return bool(np.isfinite(d).any())


def screw_frame(shape):
    """axis (head -> tip), tip point, length and max radius of a scaled screw"""
    cyls = cylinders(shape)
    o, a, _, _ = max(cyls, key=lambda t: t[3].Area())
    v, _ = shape.tessellate(0.02, 0.2)
    P = np.array([[p.x, p.y, p.z] for p in v])
    h = (P - o) @ a
    rad = np.linalg.norm((P - o) - h[:, None] * a, axis=1)
    lo, hi = h.min(), h.max()
    r_lo = rad[h < lo + 0.8].max(); r_hi = rad[h > hi - 0.8].max()
    if r_lo > r_hi:                              # head at the low end: axis already points to the tip
        return a, o + a * hi, hi - lo, rad.max()
    return -a, o + a * lo, hi - lo, rad.max()


def ring_fill(hosts, tip, a, length, r0, r1):
    """fraction of an annulus around the screw tip that lies inside printed material"""
    u = np.cross(a, [0, 0, 1.0]) if abs(a[2]) < 0.9 else np.cross(a, [1.0, 0, 0]); u /= np.linalg.norm(u); w = np.cross(a, u)
    n = hit = 0
    for t in np.linspace(0.4, length - 0.3, 6):
        for r in (r0, r1):
            for th in np.linspace(0, 2 * np.pi, 10, endpoint=False):
                p = tip - a * t + r * (np.cos(th) * u + np.sin(th) * w)
                n += 1
                if any(pr.inside(p) for _, pr in hosts):
                    hit += 1
    return hit / n


def fixups(parts, log):
    """small hardware-to-hardware conflicts found by the overlap audit"""
    by = {p["name"]: p for p in parts}
    pin, sv = by.get("dowel_3x10_idler_pull"), by.get("DS3215_flex")
    if pin and sv and volume(pin["shape"].copy().intersect(sv["shape"].copy())) > 1e-4:
        _, a, _, _ = cylinders(pin["shape"])[0]
        if (np.array(sv["shape"].Center().toTuple()) - np.array(pin["shape"].Center().toTuple())) @ a > 0:
            a = -a
        pin["shape"] = pin["shape"].translate(V(*(a * 0.15)))
        log("  pull idler pin moved 0.15 mm off the flex servo case")
    servo_inserts = [p for n, p in by.items() if n.startswith("insert_M4_") and not n.startswith(("insert_M4_shell", "insert_M4_chassis"))]
    for p in [p for n, p in by.items() if n.startswith("insert_M4_chassis")]:
        for q in servo_inserts:
            if touches(bb(p["shape"]), bb(q["shape"])) and volume(p["shape"].copy().intersect(q["shape"].copy())) > 1e-4:
                p["shape"] = p["shape"].copy().cut(q["shape"].copy())
                log(f"  {p['name']} trimmed where it met {q['name']}")


def bridge(parts, log):
    """join the thumb-pivot (A2) support and the pull-idler arm to the sled (struts.json, see strut_search.py)"""
    by = {p["name"]: p for p in parts}
    struts = json.load(open(os.path.join(HERE, "struts.json")))
    for name, s in struts.items():
        if name not in by:
            continue
        main = by[s.get("main", "chassis_thumb_sled")]
        strut = cyl_between(np.array(s["p0"]), np.array(s["p1"]), s["r"])
        joined = fuse_valid(fuse_valid(main["shape"], strut, "strut"), by[name]["shape"], name)
        if len(joined.Solids()) == 1:
            main["shape"] = joined.Solids()[0]
            parts.remove(by[name])
            log(f"  {name} joined to {main['name']} by a {2 * s['r']:.0f} mm strut")
        else:
            log(f"    !! {name} still separate ({len(joined.Solids())} solids)")


def apply(parts, log):
    printed = [p for p in parts if p["kind"] in ("printed", "pad")]
    report = dict(dowel_holes=0, bearing_seats=0, m3_inserts=0, m3_selftap=[])
    probes = {}
    boxes = {p["name"] + str(i): bb(p["shape"]) for i, p in enumerate(printed)}
    tools = [[] for _ in printed]

    def probe(i):
        if i not in probes:
            probes[i] = Probe(printed[i]["shape"])
        return probes[i]

    def nearby(box):
        return [i for i, p in enumerate(printed) if touches(box, boxes[p["name"] + str(i)])]

    for pin in [p for p in parts if p["name"].startswith("dowel_")]:
        d, L = (float(x) for x in pin["name"].split("_")[1].split("x"))
        _, a, _, _ = cylinders(pin["shape"])[0]
        lo, hi = bb(pin["shape"]); c = (lo + hi) / 2
        bore = cyl_between(c - a * (L / 2 + 0.3), c + a * (L / 2 + 0.3), d / 2 + PIN_CLR_R)
        for i in nearby(bb(bore)):
            if probe(i).crosses(c - a * (L / 2), c + a * (L / 2), d / 2 + PIN_CLR_R - 0.02):
                tools[i].append(bore); report["dowel_holes"] += 1
    log("  dowel bores:", report["dowel_holes"])

    for br in [p for p in parts if p["name"].startswith("bearing_")]:
        _, a, _, _ = cylinders(br["shape"])[0]
        lo, hi = bb(br["shape"]); c = (lo + hi) / 2
        for i in nearby((lo - 0.5, hi + 0.5)):
            for o, d, r, f in cylinders(printed[i]["shape"]):
                if abs(abs(d @ a) - 1) < 1e-3 and np.linalg.norm(np.cross(o - c, a)) < 0.15 and 3.4 <= r <= 3.75:
                    tools[i].append(cyl_between(c - a * 1.6, c + a * 1.6, 3.5 + BEARING_CLR_R))
                    report["bearing_seats"] += 1
                    break
    log("  bearing OD seats to re-bore:", report["bearing_seats"])

    screws = [p for p in parts if p["name"].startswith(("screw_M3x15_csk", "screw_M3_selftap", "screw_M3_flanged"))]
    inserts = []
    for s in screws:
        a, tip, length, rmax = screw_frame(s["shape"])
        L = min(INSERT_M3_L, max(length - 2.0, 2.0))
        hosts = [(i, probe(i)) for i in nearby(bb(s["shape"]))]
        fill = ring_fill(hosts, tip, a, L, 2.4, 2.9) if hosts else 0.0
        if fill >= 0.8:
            pocket = cyl_between(tip - a * L, tip + a * 0.6, INSERT_M3_R)
            ring = cyl_between(tip - a * L, tip, INSERT_M3_R).cut(cyl_between(tip - a * (L + 1), tip + a, 1.5))
            ring = cut_all(ring, [s["shape"]], "insert ring")
            inserts.append(dict(name=f"insert_M3_{len(inserts)+1}", shape=ring, link=s["link"], kind="hardware"))
            report["m3_inserts"] += 1
        else:
            pocket = None
            report["m3_selftap"].append((s["name"], round(float(fill), 2)))
        for i, pr in hosts:                       # relieve the shank / head and open the insert pocket
            if pr.crosses(tip - a * length, tip, rmax - 0.02):
                tools[i].append(s["shape"])
            if pocket is not None and pr.crosses(tip - a * L, tip, INSERT_M3_R + 0.3):
                tools[i].append(pocket)
    log("  M3 heat-set inserts:", report["m3_inserts"], " self-tapping:", report["m3_selftap"])

    common.LOG = log
    for i, p in enumerate(printed):
        if tools[i]:
            t0 = time.time()
            p["shape"] = cut_all(p["shape"], tools[i], p["name"])
            if time.time() - t0 > 30:
                log(f"    {p['name']}: {len(tools[i])} cuts, {time.time() - t0:.0f} s")
    parts.extend(inserts)
    return report


def run_stage(log):
    meta, parts = load(os.path.join(CACHE, "pre_fdm"))
    fixups(parts, log)
    bridge(parts, log)
    report = apply(parts, log)
    for p in parts:
        if p["kind"] in ("printed", "pad"):
            p["shape"] = repaired(p["shape"])
    invalid = [p["name"] for p in parts if p["kind"] in ("printed", "pad") and not is_valid(p["shape"])]
    log("  printable parts that fail the OCC validity check:", invalid)
    save(os.path.join(CACHE, "v2parts"), parts, dict(meta, fdm=report, invalid=invalid))
    log("saved", len(parts), "parts")


if __name__ == "__main__":
    T0 = time.time()
    run_stage(lambda *a: print(f"[{time.time()-T0:6.1f}s]", *a, flush=True))
