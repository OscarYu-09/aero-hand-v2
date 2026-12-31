"""Orient every printable part, pack build plates for Bambu Lab P1S and A1 mini, slice them.

usage: python print_plates.py [--no-slice]
Orientation: parts with pin holes are built along the hole axis (round holes, layers parallel to
the tendon pull); shells are built with their parting face down; everything else takes the
direction with the least overhang area.  Times and weights come from PrusaSlicer with a generic
0.4 mm / 0.2 mm profile (see SLICER_INI) - they are estimates, not Bambu Studio numbers.
"""
import json, os, re, shutil, subprocess, sys
import numpy as np
import cadquery as cq
import trimesh
from OCP.gp import gp_Trsf
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform

from common import HERE
from audit import load_parts
from kin import AXES, FINGER_LINKS

OUT = os.path.join(HERE, "..", "print")
PRINTERS = {"P1S": (256, 256, 256), "A1mini": (180, 180, 180)}
MARGIN, GAP = 4.0, 4.0
EXCLUDE = {256: (18.0, 28.0)}           # P1S / X1: front-left area reserved for the filament cutter

SLICER_INI = dict(
    nozzle_diameter=0.4, filament_diameter=1.75, layer_height=0.2, first_layer_height=0.2,
    perimeters=4, top_solid_layers=5, bottom_solid_layers=5, fill_density="30%", fill_pattern="gyroid",
    temperature=220, first_layer_temperature=220, bed_temperature=60, first_layer_bed_temperature=60,
    filament_density=1.24, filament_type="PLA",
    perimeter_speed=150, external_perimeter_speed=100, infill_speed=220, solid_infill_speed=180,
    top_solid_infill_speed=120, travel_speed=400, first_layer_speed=40, bridge_speed=40,
    default_acceleration=5000, max_volumetric_speed=14, machine_limits_usage="emit_to_gcode",
    machine_max_acceleration_x=10000, machine_max_acceleration_y=10000, machine_max_acceleration_extruding=10000,
    machine_max_feedrate_x=500, machine_max_feedrate_y=500,
    support_material=1, support_material_auto=1, support_material_threshold=40, support_material_style="organic",
    gcode_flavor="marlin2", skirts=0, brim_width=0, complete_objects=0,
)


def material(p):
    return "TPU95A" if p["kind"] == "pad" else "PLA-PETG"


def transform(shape, R, t):
    tr = gp_Trsf()
    tr.SetValues(*[float(v) for v in np.column_stack([R, t]).ravel()])
    return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, tr, True).Shape())


def rot_to_z(d):
    d = np.asarray(d, float); d = d / np.linalg.norm(d)
    u = np.cross(d, [1.0, 0, 0]) if abs(d[0]) < 0.9 else np.cross(d, [0, 1.0, 0]); u /= np.linalg.norm(u)
    v = np.cross(d, u)
    return np.array([u, v, d])                      # rows: new x, y, z


def mesh_of(shape, tol=0.08):
    v, t = shape.tessellate(tol, 0.3)
    return np.array([[p.x, p.y, p.z] for p in v]), np.array(t)


def overhang(V, T, R):
    P = V @ R.T
    tri = P[T]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = np.linalg.norm(n, axis=1) / 2
    ok = area > 1e-9
    nz = np.zeros(len(T)); nz[ok] = n[ok, 2] / (2 * area[ok])
    zc = tri[:, :, 2].mean(1); zmin = P[:, 2].min()
    need = (nz < -np.cos(np.radians(45))) & (zc > zmin + 0.6)
    bed = (nz < -0.98) & (zc <= zmin + 0.3)
    return float(area[need].sum()), float(area[bed].sum()), float(np.ptp(P[:, 2]))


def candidate_dirs(p, meta):
    n, link = p["name"], p["link"]
    X, Y, Z = np.eye(3)
    if n.startswith("palm_rear"):
        return [Y], "parting face on the bed"
    if n.startswith("palm_front"):
        return [-Y], "parting face on the bed"
    if n.startswith("chassis_finger"):
        return [Y, -Y], "flat plate"
    if n.startswith("thumb_abd"):
        a = AXES["thumb_abd"][1]
        return [a, -a], "flat, linkage loads in the layer plane"
    if n.startswith("spool_"):
        from servos import rotation
        a = rotation(n.split("_")[1])[:, 2]
        return [a, -a], "axis vertical, groove printed round"
    for f, links in FINGER_LINKS.items():
        if link in links or n.startswith(f + "_"):
            a = AXES[f + "_pip"][1]
            return [a, -a], "joint axis vertical: round pin holes, layers along the tendon"
    if link in (13, 14, 15):
        a = AXES["thumb_mcp"][1]
        return [a, -a], "joint axis vertical: round pin holes, layers along the tendon"
    if link == 16:
        a = AXES["thumb_flex"][1]; b = AXES["thumb_abd"][1]
        return [a, -a, b, -b], "a CMC joint axis vertical"
    return [X, -X, Y, -Y, Z, -Z], "least overhang"


def orient(p, meta):
    V_, T = mesh_of(p["shape"])
    dirs, why = candidate_dirs(p, meta)
    best = None
    for d in dirs:
        R = rot_to_z(d)
        over, bed, h = overhang(V_, T, R)
        score = over - 0.35 * bed + 0.8 * h
        if best is None or score < best[0]:
            best = (score, R, over, h)
    _, R, over, h = best
    Q = V_ @ R.T
    areas = []
    for ang in np.arange(0, 180, 5):
        c, s = np.cos(np.radians(ang)), np.sin(np.radians(ang))
        xy = Q[:, :2] @ np.array([[c, -s], [s, c]]).T
        ex = np.ptp(xy, axis=0)
        areas.append((ex[0] * ex[1], ang, ex))
    _, ang, ex = min(areas, key=lambda t: t[0])
    if ex[1] > ex[0]:
        ang += 90; ex = ex[::-1]
    c, s = np.cos(np.radians(ang)), np.sin(np.radians(ang))
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ R
    Q = V_ @ R.T
    return dict(name=p["name"], R=R, lo=Q.min(0), size=np.ptp(Q, axis=0), overhang=over, why=why,
                shape=p["shape"], material=material(p))


def pack(items, bed):
    """MaxRects-style bottom-left packing, parts may be turned by 90 deg"""
    W, H = bed[0] - 2 * MARGIN, bed[1] - 2 * MARGIN
    plates = []

    def place(plate, w, h):
        best = None
        for (fx, fy, fw, fh) in plate["free"]:
            if w <= fw + 1e-6 and h <= fh + 1e-6:
                key = (fy + h, fx)
                if best is None or key < best[0]:
                    best = (key, fx, fy)
        return best

    def split(plate, x, y, w, h):
        out = []
        for (fx, fy, fw, fh) in plate["free"]:
            if x >= fx + fw or x + w <= fx or y >= fy + fh or y + h <= fy:
                out.append((fx, fy, fw, fh)); continue
            if x > fx: out.append((fx, fy, x - fx, fh))
            if x + w < fx + fw: out.append((x + w, fy, fx + fw - x - w, fh))
            if y > fy: out.append((fx, fy, fw, y - fy))
            if y + h < fy + fh: out.append((fx, y + h, fw, fy + fh - y - h))
        keep = []
        for i, a in enumerate(out):
            inside = any(j != i and a[0] >= b[0] - 1e-6 and a[1] >= b[1] - 1e-6 and a[0] + a[2] <= b[0] + b[2] + 1e-6
                         and a[1] + a[3] <= b[1] + b[3] + 1e-6 and (a != b or j < i) for j, b in enumerate(out))
            if not inside:
                keep.append(a)
        plate["free"] = keep

    unplaced = []
    for it in sorted(items, key=lambda i: -(i["size"][0] * i["size"][1])):
        sx, sy = it["size"][0] + GAP, it["size"][1] + GAP
        if not ((sx - GAP <= W and sy - GAP <= H) or (sy - GAP <= W and sx - GAP <= H)) or it["size"][2] > bed[2]:
            unplaced.append(it["name"]); continue
        for plate in plates + [None]:
            if plate is None:
                plate = dict(free=[(0, 0, W + GAP, H + GAP)], items=[]); plates.append(plate)
                if bed[0] in EXCLUDE:
                    ex, ey = EXCLUDE[bed[0]]
                    split(plate, 0, 0, ex - MARGIN + GAP, ey - MARGIN + GAP)
            opts = []
            for turn, (w, h) in enumerate(((sx, sy), (sy, sx))):
                r = place(plate, w, h)
                if r:
                    opts.append((r[0], r[1], r[2], w, h, turn))
            if opts:
                _, x, y, w, h, turn = min(opts)
                split(plate, x, y, w, h)
                plate["items"].append((it, x + MARGIN, y + MARGIN, turn))
                break
    return plates, unplaced


def placed_shape(it, x, y, turn):
    R = it["R"]; lo = it["lo"]; size = it["size"]
    t = -lo
    s = transform(it["shape"], R, t)
    if turn:
        s = transform(s, np.array([[0, -1.0, 0], [1.0, 0, 0], [0, 0, 1.0]]), np.array([size[1], 0, 0]))
    return transform(s, np.eye(3), np.array([x, y, 0.0]))


def slice_plate(stl, bed, mat, tmp):
    cfg = dict(SLICER_INI)
    cfg["bed_shape"] = f"0x0,{bed[0]}x0,{bed[0]}x{bed[1]},0x{bed[1]}"
    cfg["max_print_height"] = bed[2]
    if mat.startswith("TPU"):
        cfg.update(filament_type="FLEX", filament_density=1.21, max_volumetric_speed=3.5, temperature=230,
                   first_layer_temperature=230, perimeters=2, fill_density="15%")
    ini = os.path.join(tmp, "p.ini")
    open(ini, "w").write("".join(f"{k} = {v}\n" for k, v in cfg.items()))
    gcode = os.path.join(tmp, "p.gcode")
    m = trimesh.load(stl)
    cx, cy = (m.bounds[0][:2] + m.bounds[1][:2]) / 2
    r = subprocess.run(["prusa-slicer", "--export-gcode", "--load", ini, "--center", f"{cx:.3f},{cy:.3f}",
                        "-o", gcode, stl], capture_output=True, text=True, timeout=1800)
    if r.returncode or not os.path.exists(gcode):
        return dict(error=(r.stderr or r.stdout)[-300:])
    txt = open(gcode, errors="ignore").read()
    g = re.search(r"; (?:total )?filament used \[g\] = ([\d.]+)", txt)
    tm = re.search(r"; estimated printing time \(normal mode\) = (.+)", txt)
    os.remove(gcode)
    return dict(grams=float(g.group(1)) if g else None, time=tm.group(1).strip() if tm else None)


def seconds(t):
    return sum(int(v) * {"d": 86400, "h": 3600, "m": 60, "s": 1}[u] for v, u in re.findall(r"(\d+)([dhms])", t or ""))


if __name__ == "__main__":
    do_slice = "--no-slice" not in sys.argv and shutil.which("prusa-slicer")
    meta, parts = load_parts()
    printable = [p for p in parts if p["kind"] in ("printed", "pad")]
    oriented = [orient(p, meta) for p in printable]
    shutil.rmtree(OUT, ignore_errors=True)
    tmp = os.path.join(os.environ.get("V2_CACHE", "/tmp"), "slice"); os.makedirs(tmp, exist_ok=True)
    report = {}
    for printer, bed in PRINTERS.items():
        d = os.path.join(OUT, printer); os.makedirs(d)
        report[printer] = dict(plates=[], unplaced=[])
        for mat in ("PLA-PETG", "TPU95A"):
            plates, un = pack([i for i in oriented if i["material"] == mat], bed)
            report[printer]["unplaced"] += un
            for n, plate in enumerate(plates, 1):
                shapes = [placed_shape(it, x, y, turn) for it, x, y, turn in plate["items"]]
                comp = cq.Compound.makeCompound(shapes)
                base = os.path.join(d, f"{printer}_{mat}_plate{n}")
                comp.exportStl(base + ".stl", 0.03, 0.2)
                asm = cq.Assembly(name=os.path.basename(base))
                for (it, *_), s in zip(plate["items"], shapes):
                    asm.add(cq.Workplane().add(s), name=it["name"])
                asm.export(base + ".step", write_pcurves=False)
                info = dict(file=os.path.basename(base), material=mat, parts=[it["name"] for it, *_ in plate["items"]])
                if do_slice:
                    info.update(slice_plate(base + ".stl", bed, mat, tmp))
                report[printer]["plates"].append(info)
                print(printer, info["file"], len(info["parts"]), "parts", info.get("grams"), "g", info.get("time"), info.get("error", ""), flush=True)
        print(printer, "unplaced:", report[printer]["unplaced"])
    json.dump(dict(plates=report, orientation={i["name"]: dict(why=i["why"], overhang_mm2=round(i["overhang"]),
              size_mm=[round(float(v), 1) for v in i["size"]]) for i in oriented}),
              open(os.path.join(OUT, "plates.json"), "w"), indent=1)

    # ---------------- guide
    lines = ["# AERO-HAND V2 - print plate guide", "",
             "Generated by `cad_source/print_plates.py`. Weights and times are PrusaSlicer estimates with a generic",
             "0.4 mm nozzle / 0.2 mm layer profile (4 walls, 30 % gyroid, organic supports). They are **not** Bambu Studio",
             "results: slice again with your own Bambu profile before planning a print.", "",
             "- PLA or PETG: structural parts. PETG (or PA-CF) is preferred for the chassis, spools and finger links.",
             "- TPU 95A: pads (optional; silicone casting as upstream also works).", ""]
    for printer, r in report.items():
        lines += [f"## {printer} ({'x'.join(str(v) for v in PRINTERS[printer])} mm)", "",
                  "| plate | material | parts | filament (g) | time |", "|---|---|---|---|---|"]
        tg = ts = 0
        for p in r["plates"]:
            lines.append(f"| `{p['file']}` | {p['material']} | {len(p['parts'])} | {p.get('grams', '-')} | {p.get('time', '-')} |")
            tg += p.get("grams") or 0; ts += seconds(p.get("time"))
        lines += [f"| **total** | | {sum(len(p['parts']) for p in r['plates'])} | **{tg:.0f}** | **{ts // 3600} h {ts % 3600 // 60} m** |", ""]
        if r["unplaced"]:
            lines += [f"Does not fit this bed: {', '.join(r['unplaced'])}", ""]
    lines += ["## Orientation per part", "", "| part | size X x Y x Z (mm) | overhang area (mm2) | rule |", "|---|---|---|---|"]
    for i in sorted(oriented, key=lambda i: i["name"]):
        lines.append(f"| {i['name']} | {' x '.join(f'{v:.0f}' for v in i['size'])} | {i['overhang']:.0f} | {i['why']} |")
    open(os.path.join(HERE, "..", "PRINT_PLATE_GUIDE.md"), "w").write("\n".join(lines) + "\n")
