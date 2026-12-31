"""Release package from the built parts: assembly STEP, printable STLs and BOM_V2.csv.

usage: python export.py            (run build.py first)
"""
import collections, csv, os, re, shutil
import numpy as np
import cadquery as cq

from common import HERE
from audit import load_parts
from render_v2 import colour

ROOT = os.path.join(HERE, "..")
STEP_DIR = os.path.join(ROOT, "step"); STL_DIR = os.path.join(ROOT, "stl")


def axial_size(shape):
    """(length along principal axis, largest diameter) of a fastener / pin"""
    v, _ = shape.tessellate(0.02, 0.2)
    P = np.array([[p.x, p.y, p.z] for p in v]); c = P.mean(0)
    _, vec = np.linalg.eigh(np.cov((P - c).T))
    best = None
    for k in range(3):                        # the axis is the one with the smallest radial spread
        a = vec[:, k]; h = (P - c) @ a
        r = np.linalg.norm((P - c) - h[:, None] * a, axis=1)
        if best is None or r.max() < best[1]:
            best = (float(np.ptp(h)), float(r.max()))
    return best[0], 2 * best[1]


def base_name(n):
    n = re.sub(r"(_\d+)$", "", n) if not re.search(r"x\d+$", n) else n
    n = re.sub(r"(screw_M4x10)_(index|middle|ring|pinky|flex|pull|abd)", r"\1", n)
    n = re.sub(r"(screw_M3x8)_spool_.*", r"\1", n)
    n = re.sub(r"screw_M3x8_abd_lever", "screw_M3x8", n)
    n = re.sub(r"(insert_M4)_(index|middle|ring|pinky|flex|pull|abd).*", r"\1", n)
    n = re.sub(r"(insert_M3)_.*", r"\1", n)
    n = re.sub(r"(bearing_683ZZ)_idler_.*", r"\1", n)
    n = re.sub(r"(dowel_3x10)_idler_.*", r"\1", n)
    return n


def printable(p):
    return p["kind"] in ("printed", "pad")


if __name__ == "__main__":
    meta, parts = load_parts()
    os.makedirs(STEP_DIR, exist_ok=True)
    shutil.rmtree(STL_DIR, ignore_errors=True); os.makedirs(STL_DIR)

    asm = cq.Assembly(name="AERO_HAND_V2")
    for p in parts:
        asm.add(cq.Workplane().add(p["shape"]), name=p["name"], color=cq.Color(*colour(p)))
    asm.export(os.path.join(STEP_DIR, "AERO_HAND_V2.step"), write_pcurves=False)
    print("assembly STEP written,", len(parts), "components")

    n_stl = 0
    for p in parts:
        if printable(p):
            cq.exporters.export(cq.Workplane().add(p["shape"]), os.path.join(STL_DIR, p["name"] + ".stl"),
                                tolerance=0.02, angularTolerance=0.15)
            n_stl += 1
    print(n_stl, "STL files")

    # ---------------- BOM
    qty = collections.Counter(); sizes = {}
    for p in parts:
        if p["kind"] in ("hardware", "fastener"):
            b = base_name(p["name"]); qty[b] += 1
            sizes.setdefault(b, []).append(axial_size(p["shape"]))
    notes = {
        "bearing_683ZZ": "3 x 7 x 3 mm ball bearing, used as a free-running cord pulley (joints and palm idlers)",
        "insert_M3": "M3 heat-set insert, OD 4.6 x 4 mm (hole modelled 4.0 x 4.5)",
        "insert_M4_shell": "M4 heat-set insert x 6 mm for a 5.2 mm hole (knurl OD about 5.6) (front shell)",
        "insert_M4_chassis": "M4 heat-set insert x 6 mm for a 5.2 mm hole (knurl OD about 5.6) (finger plate / thumb sled)",
        "insert_M4": "M4 heat-set insert x 6 mm for a 5.2 mm hole (knurl OD about 5.6) (servo tabs)",
        "screw_M4x10": "M4 x 10 socket head (servo mounting tabs)",
        "screw_M3x8": "M3 x 8 socket head (spools and abduction lever to the 25T spline)",
        "screw_M4x20_shell": "M4 x 20 socket head (dorsal shell to palmar shell)",
        "screw_M4x12_fingerplate": "M4 socket head, dorsal shell to finger plate (length: see size column)",
        "screw_M4x10_sled": "M4 socket head, dorsal shell to thumb sled (length: see size column)",
        "screw_M3_selftap": "M3 self-tapping screw (replaces upstream M2)",
        "screw_M3_flanged": "M3 flanged screw (replaces upstream M2)",
        "screw_M3x15_csk": "M3 countersunk, finger base mounting (replaces upstream M2)",
        "dowel_3x10_abd": "3 x 10 mm steel dowel, abduction lever to link",
        "spring": "joint return spring, upstream geometry x1.5 (custom / closest stock size)",
    }
    rows = [("item", "qty", "size_mm (length x max dia, as modelled)", "description"),
            ("DS3215 servo, 270 deg, 25T", 7, "40 x 20 x 40.5", "standard-size digital servo; verify dimensions with calipers")]
    for b in sorted(qty):
        L = np.array(sizes[b])
        lo, hi = L[:, 0].min(), L[:, 0].max()
        ln = f"{lo:.1f}" if hi - lo < 0.3 else f"{lo:.1f}-{hi:.1f}"
        desc = notes.get(b, "steel dowel pin" if b.startswith("dowel") else "")
        rows.append((b, qty[b], f"{ln} x {L[:, 1].max():.1f}", desc))
    rows += [("braided tendon cord 0.8 mm (UHMWPE)", "about 8 m", "-", "7 tendons incl. spare length"),
             ("crimp sleeves / stopper knots", 14, "-", "tendon terminations"),
             ("shim washer 3 x 5 x 0.5", "as needed", "-", "axial play at bearings"),
             ("silicone for pads (Shore 10A-30A)", "about 60 g", "-", "or print pads in TPU"),
             ]
    for p in sorted({re.sub(r"_\d+$", "", p["name"]) for p in parts if printable(p)}):
        k = sum(1 for q in parts if printable(q) and re.sub(r"_\d+$", "", q["name"]) == p)
        rows.append((f"PRINT {p}", k, "-", "TPU / cast silicone" if p.endswith("pad") else "PETG / PA-CF, see ASSEMBLY_MANUAL_V2.md"))
    with open(os.path.join(ROOT, "BOM_V2.csv"), "w", newline="") as f:
        csv.writer(f).writerows(rows)
    print("BOM rows", len(rows) - 1)
