"""Shared geometry helpers and upstream loader."""
import json, math, os
import numpy as np
import cadquery as cq
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_LabelSequence
from OCP.BinTools import BinTools
from OCP.TopoDS import TopoDS_Shape
from OCP.gp import gp_Trsf, gp_Pnt
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from params import *

HERE = os.path.dirname(os.path.abspath(__file__))
UPSTREAM_STEP = os.path.join(HERE, "..", "..", "CAD", "Aero_Hand_Open_Right.stp")
CACHE = os.environ.get("V2_CACHE", "/tmp/aero_v2_cache")
V = cq.Vector

def upstream_solids():
    """The 307 solids of the upstream right hand, cached as BREP for speed."""
    d = os.path.join(CACHE, "solids")
    if not os.path.exists(os.path.join(d, "306.brep")):
        os.makedirs(d, exist_ok=True)
        doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
        r = STEPCAFControl_Reader(); r.ReadFile(UPSTREAM_STEP); r.Transfer(doc)
        st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
        free = TDF_LabelSequence(); st.GetFreeShapes(free)
        sols = cq.Shape.cast(st.GetShape_s(free.Value(1))).Solids()
        assert len(sols) == 307, len(sols)
        for k, s in enumerate(sols):
            BinTools.Write_s(s.wrapped, os.path.join(d, f"{k:03d}.brep"))
    out = []
    for k in range(307):
        s = TopoDS_Shape(); BinTools.Read_s(s, os.path.join(d, f"{k:03d}.brep"))
        out.append(cq.Shape.cast(s))
    return out

def upstream_map():
    return json.load(open(os.path.join(HERE, "upstream_map.json")))

def layout():
    d = json.load(open(os.path.join(HERE, "layout.json")))
    return {k: v for k, v in d.items() if not k.startswith("_")}

def scale(shape, k=SCALE):
    t = gp_Trsf(); t.SetScale(gp_Pnt(0, 0, 0), k)
    return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, t, True).Shape())

def volume(shape):
    if shape is None or shape.wrapped.IsNull(): return 0.0
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(shape.wrapped, g); return g.Mass()

def solids_of(shape, min_vol=1.0):
    return [s for s in shape.Solids() if volume(s) > min_vol]

def compound(shapes):
    return cq.Compound.makeCompound(list(shapes))

def cyl_between(p0, p1, r):
    p0 = V(*p0); p1 = V(*p1); d = p1 - p0
    return cq.Solid.makeCylinder(r, d.Length, p0, d.normalized())

def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))

def tube(points, r):
    """Union of cylinders + spheres along a polyline (cord / clearance representation)."""
    parts = []
    for a, b in zip(points[:-1], points[1:]):
        if np.linalg.norm(np.subtract(b, a)) > 0.05:
            parts.append(cyl_between(a, b, r))
    for p in points[1:-1]:
        parts.append(cq.Solid.makeSphere(r, V(*p), angleDegrees1=-90, angleDegrees2=90, angleDegrees3=360))
    s = parts[0]
    for p in parts[1:]:
        s = s.fuse(p)
    return s


def drop_slivers(shape, min_shell=1.0, min_solid=20.0):
    """Remove zero-volume shells and crumbs that OCC booleans leave behind (they poison later booleans)."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid
    from OCP.BRep import BRep_Tool
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    from OCP.TopoDS import TopoDS

    def signed(sh):
        p = GProp_GProps(); BRepGProp.VolumeProperties_s(sh.wrapped, p); return p.Mass()

    out, changed = [], False
    for so in shape.Solids():
        shells = [(signed(sh), sh) for sh in so.Shells()]
        good = [t for t in shells if abs(t[0]) > min_shell and BRep_Tool.IsClosed_s(t[1].wrapped)]
        if not good or max(t[0] for t in good) < min_solid:
            changed = True; continue
        if len(good) == len(shells):
            out.append(so); continue
        changed = True
        good.sort(key=lambda t: -t[0])
        mk = BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(good[0][1].wrapped))
        for _, sh in good[1:]:
            mk.Add(TopoDS.Shell_s(sh.wrapped))
        out.append(cq.Shape.cast(mk.Solid()))
    if not changed or not out:
        return shape
    return out[0] if len(out) == 1 else cq.Compound.makeCompound(out)


# ---------------------------------------------------------------- booleans that must stay valid
LOG = print


def is_valid(shape):
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.BRepTools import BRepTools
    from OCP.BRep import BRep_Tool
    BRepTools.Clean_s(shape.wrapped)             # a cached render mesh makes the analyzer report false errors
    if not BRepCheck_Analyzer(shape.wrapped).IsValid():
        return False
    # the analyzer accepts open shells, so also insist on closed solids with no loose faces
    solids = shape.Solids()
    return (bool(solids) and all(BRep_Tool.IsClosed_s(sh.wrapped) for sh in shape.Shells())
            and sum(len(s.Faces()) for s in solids) == len(shape.Faces()))


def scaled_about_centre(shape, k, turn=0.0):
    from OCP.gp import gp_Trsf, gp_Pnt, gp_Ax1, gp_Dir
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    c = shape.Center(); o = gp_Pnt(c.x, c.y, c.z)
    t = gp_Trsf(); t.SetScale(o, k)
    if turn:                                     # moves the seam of a cylindrical boss / bore
        r = gp_Trsf(); r.SetRotation(gp_Ax1(o, gp_Dir(0, 1, 0)), np.radians(turn)); t.Multiply(r)
    return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, t, True).Shape())


def repaired(shape):
    """drop OCC debris and, if still invalid, run ShapeFix"""
    shape = drop_slivers(shape)
    if not is_valid(shape):
        from OCP.ShapeFix import ShapeFix_Shape
        f = ShapeFix_Shape(shape.wrapped); f.Perform()
        r = cq.Shape.cast(f.Shape())
        if is_valid(r) and abs(volume(r) - volume(shape)) < max(5.0, 0.002 * volume(shape)):
            return r
    return shape


def _inner_points(tool, n=12):
    """a few points well inside a cutting tool (used to see whether a boolean really removed it)"""
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.TopAbs import TopAbs_IN
    bb = tool.BoundingBox()
    lo = np.array([bb.xmin, bb.ymin, bb.zmin]); hi = np.array([bb.xmax, bb.ymax, bb.zmax])
    rng = np.random.default_rng(0); out = []
    classifiers = [BRepClass3d_SolidClassifier(s.wrapped) for s in tool.Solids()]
    for p in lo + (hi - lo) * rng.random((600, 3)):
        q = gp_Pnt(*[float(v) for v in p])
        for cl in classifiers:
            cl.Perform(q, 1e-3)
            if cl.State() == TopAbs_IN:
                out.append(q); break
        if len(out) >= n:
            break
    return out


def _still_solid_at(shape, points):
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.TopAbs import TopAbs_IN
    if not points:
        return False
    classifiers = [BRepClass3d_SolidClassifier(s.wrapped) for s in shape.Solids()]
    for q in points:
        for cl in classifiers:
            cl.Perform(q, 1e-3)
            if cl.State() == TopAbs_IN:
                return True
    return False


def cut_all(shape, tools, label=""):
    """Boolean difference that must come out *valid*.

    All tools are tried in one operation; if OCC returns something null, implausible or invalid the list
    is bisected, and a single offending tool is nudged by a few hundredths of a millimetre.
    """
    if not tools:
        return shape
    v0 = volume(shape)
    was_valid = is_valid(shape)                  # an input OCC already dislikes cannot be held to the check

    probe_points = [p for t in tools for p in _inner_points(t)]

    def good(r, lim):
        return (r is not None and -5.0 < v0 - volume(r) <= lim * 1.02 + 5.0 and (not was_valid or is_valid(r))
                and not _still_solid_at(r, probe_points))       # OCC sometimes "succeeds" without cutting

    def attempt(*t, **kw):
        try:
            return repaired(shape.copy().cut(*[x.copy() for x in t], **kw))   # OCC edits boolean inputs
        except ValueError:                      # OCC returned a null shape
            return None

    r = attempt(*tools)
    if good(r, sum(volume(t) for t in tools)):
        return r
    if len(tools) > 1:
        h = len(tools) // 2
        return cut_all(cut_all(shape, tools[:h], label), tools[h:], label)
    t = tools[0]
    for k, dv, turn, tol in ((1.0, (0.03, 0.02, 0.01), 0, None), (1.003, (0, 0, 0), 23, None), (1.0, (0, 0, 0), 0, 1e-3),
                             (1.0, (-0.04, 0.05, -0.03), 41, None), (1.008, (0.02, -0.03, 0.02), 0, 5e-3), (1.02, (0, 0, 0), 67, None)):
        u = scaled_about_centre(t, k, turn).translate(V(*dv))
        r = attempt(u) if tol is None else attempt(u, tol=tol)
        if good(r, volume(t) * k ** 3):
            return r
    LOG(f"    !! tool in {label} could not be applied cleanly (volume {volume(t):.0f} at {np.round(t.Center().toTuple(), 1)})")
    return shape


def fuse_valid(shape, add_, label=""):
    """union that must come out valid; the added boss is nudged if OCC trips on coincident geometry"""
    v0 = volume(shape)
    for k, dv, turn in ((1.0, (0, 0, 0), 0), (1.0, (0.03, 0.02, 0.01), 0), (1.0, (0, 0, 0), 37), (1.004, (0, 0, 0), 71),
                        (0.996, (-0.03, 0.02, -0.02), 13), (1.012, (0, 0, 0), 0), (1.03, (0.05, 0, 0.05), 53), (0.97, (0, 0.04, 0), 29)):
        try:
            r = repaired(shape.copy().fuse(scaled_about_centre(add_, k, turn).translate(V(*dv))))
        except ValueError:
            continue
        if is_valid(r) and v0 - 5.0 <= volume(r) <= v0 + volume(add_) * 1.1 + 5.0:
            return r
    LOG(f"    !! {label} could not be fused cleanly at {np.round(add_.Center().toTuple(), 1)}")
    return shape
