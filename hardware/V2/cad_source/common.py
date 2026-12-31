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
