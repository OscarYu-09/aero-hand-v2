"""High-resolution inspection renders (VTK, off-screen).

usage: python render_views.py OUT_DIR
Frame: X lateral (+ thumb side), Y + dorsal / - palmar, Z towards the finger tips.
"""
import os, sys
import numpy as np
import vtk

from audit import load_parts, posed, pose_angles
from render_v2 import colour

PALMAR = ((0, -1, 0), (0, 0, 1))          # (direction from the hand to the camera, up)
DORSAL = ((0, 1, 0), (0, 0, 1))
SIDE = ((1, 0, 0), (0, 0, 1))             # from the thumb side
TOP = ((0, 0, 1), (0, 1, 0))              # looking down the fingers
ISO = ((0.55, -0.72, 0.42), (0, 0, 1))

_mesh_cache = {}


def mesh(shape, key):
    if key not in _mesh_cache:
        v, t = shape.tessellate(0.06, 0.25)
        pts = vtk.vtkPoints()
        for p in v:
            pts.InsertNextPoint(p.x, p.y, p.z)
        cells = vtk.vtkCellArray()
        for tri in t:
            cells.InsertNextCell(3)
            for i in tri:
                cells.InsertCellPoint(i)
        pd = vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetPolys(cells)
        nm = vtk.vtkPolyDataNormals(); nm.SetInputData(pd); nm.SetFeatureAngle(35); nm.SplittingOn(); nm.Update()
        _mesh_cache[key] = nm.GetOutput()
    return _mesh_cache[key]


def actor(pd, rgb, opacity=1.0, offset=(0, 0, 0)):
    m = vtk.vtkPolyDataMapper(); m.SetInputData(pd)
    a = vtk.vtkActor(); a.SetMapper(m); a.SetPosition(*offset)
    p = a.GetProperty(); p.SetColor(*rgb); p.SetOpacity(opacity)
    p.SetAmbient(0.28); p.SetDiffuse(0.72); p.SetSpecular(0.18); p.SetSpecularPower(25)
    return a


def render(items, view, path, size=(2000, 2400), label=None, zoom=1.0, bounds=None):
    """items: list of (polydata, rgb, opacity, offset)"""
    ren = vtk.vtkRenderer(); ren.SetBackground(1, 1, 1)
    for it in items:
        ren.AddActor(actor(*it))
    ren.SetUseDepthPeeling(1); ren.SetMaximumNumberOfPeels(60); ren.SetOcclusionRatio(0.0)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.SetAlphaBitPlanes(1); win.SetMultiSamples(0)
    win.AddRenderer(ren); win.SetSize(size[0] * 2, size[1] * 2)          # 2x supersampling
    cam = ren.GetActiveCamera(); cam.ParallelProjectionOn()
    b = ren.ComputeVisiblePropBounds() if bounds is None else bounds          # fixed for animation frames
    c = np.array([(b[0] + b[1]) / 2, (b[2] + b[3]) / 2, (b[4] + b[5]) / 2])
    d = np.array(view[0], float); d /= np.linalg.norm(d)
    up = np.array(view[1], float); up -= d * (up @ d); up /= np.linalg.norm(up)
    right = np.cross(up, d)
    corners = np.array([[x, y, z] for x in b[0:2] for y in b[2:4] for z in b[4:6]]) - c
    half_h = np.abs(corners @ up).max(); half_w = np.abs(corners @ right).max()
    scale = max(half_h, half_w * size[1] / size[0]) * 1.06 / zoom
    cam.SetFocalPoint(*c); cam.SetPosition(*(c + d * 2000)); cam.SetViewUp(*up); cam.SetParallelScale(scale)
    ren.ResetCameraClippingRange()
    if label:
        t = vtk.vtkTextActor(); t.SetInput(label)
        tp = t.GetTextProperty(); tp.SetColor(0.1, 0.1, 0.1); tp.SetFontSize(64); tp.BoldOn()
        t.SetPosition(50, 50); ren.AddViewProp(t)
    win.Render()
    f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.SetInputBufferTypeToRGB(); f.ReadFrontBufferOff(); f.Update()
    rs = vtk.vtkImageResize(); rs.SetInputConnection(f.GetOutputPort())
    rs.SetResizeMethodToOutputDimensions(); rs.SetOutputDimensions(size[0], size[1], 1)
    w = vtk.vtkPNGWriter(); w.SetFileName(path); w.SetInputConnection(rs.GetOutputPort()); w.Write()
    win.Finalize()


def items(parts, keep=lambda p: True, opacity=lambda p: 1.0, offset=lambda p: (0, 0, 0), tag=""):
    out = []
    for p in parts:
        if keep(p):
            out.append((mesh(p["shape"], tag + p["name"]), colour(p), opacity(p), offset(p)))
    return out


def is_shell(p):
    return p["name"].startswith(("palm_front", "palm_rear", "palm_pad"))


def explode_offset(p):
    n = p["name"]
    if n.startswith("palm_pad"):
        return (0, -175, 0)
    if n.startswith("palm_front"):
        return (0, -125, 0)
    if n.startswith(("spool_", "screw_M3x8_spool")):
        return (0, -65 if not n.endswith(("flex", "pull")) else -40, 0 if not n.endswith(("flex", "pull")) else 25)
    if n.startswith("palm_rear"):
        return (0, 125, 0)
    if n.startswith(("screw_M4x20", "screw_M4x12", "screw_M4x10_sled")):
        return (0, 175, 0)
    if n.startswith("chassis_finger"):
        return (0, 55, 0)
    if n.startswith("chassis_thumb"):
        return (0, 40, -55)
    if n.startswith(("thumb_abd", "dowel_3x10_abd", "screw_M3x8_abd")):
        return (0, -40, -70)
    if n.startswith("screw_M4x10_"):
        return (0, -35, 0)
    if p["link"] in (13, 14, 15, 16):
        return (75, -15, 0)
    if p["link"] not in (0, "bar") or any(n.startswith(f + s) for f in ("index", "middle", "ring", "pinky") for s in ("_finger_base", "_mcp_knuckle")):
        return (0, 0, 70)
    return (0, 0, 0)


if __name__ == "__main__":
    out = sys.argv[1]; os.makedirs(out, exist_ok=True)
    meta, parts = load_parts()
    rest = posed(meta, parts, pose_angles("rest"))
    path = lambda n: os.path.join(out, n)

    for name, view in (("palmar", PALMAR), ("dorsal", DORSAL), ("side", SIDE), ("iso", ISO)):
        render(items(rest, tag="rest:"), view, path(f"V2_assembly_{name}.png"), label=f"AERO-HAND V2 - {name}")
    print("assembly views done")

    render(items(rest, offset=explode_offset, tag="rest:"), ISO, path("V2_exploded.png"), size=(2800, 2600), label="Exploded view")
    print("exploded done")

    for name, view in (("palmar", PALMAR), ("dorsal", DORSAL), ("iso", ISO)):
        render(items(rest, opacity=lambda p: 0.10 if is_shell(p) else 1.0, tag="rest:"), view,
               path(f"V2_xray_{name}.png"), label=f"Servo X-ray - {name}")
    print("x-ray done")

    def tcol(its):
        return [(pd, (0.9, 0.05, 0.05), o, off) for pd, c, o, off in its]
    ten = lambda p: p["name"].startswith("tendon")
    ghost = lambda p: not (p["kind"] == "servo" or p["name"].startswith(("spool", "bearing_683ZZ_idler", "thumb_abd")))
    base = items(rest, keep=lambda p: not ten(p) and not is_shell(p), opacity=lambda p: 0.16 if ghost(p) else 0.85, tag="rest:")
    fat = []
    for it in tcol(items(rest, keep=ten, tag="rest:")):
        nm = vtk.vtkPolyDataNormals(); nm.SetInputData(it[0]); nm.SplittingOff(); nm.Update()
        w = vtk.vtkWarpVector()                                   # thicken cords so they read at page size
        pd = nm.GetOutput(); pd.GetPointData().SetActiveVectors(pd.GetPointData().GetNormals().GetName())
        w.SetInputData(pd); w.SetScaleFactor(0.55); w.Update()
        fat.append((w.GetOutput(), it[1], 1.0, it[3]))
    for name, view in (("front", PALMAR), ("side", SIDE), ("top", TOP)):
        render(base + fat, view, path(f"V2_tendon_routing_{name}.png"), label=f"Tendon routing - {name}")
    print("tendon views done")

    for pose, title in (("open", "Open hand"), ("fist", "Closed fist")):
        P = posed(meta, parts, pose_angles(pose))
        P = [p for p in P if not (p["kind"] == "flex" and pose != "rest")]     # cords / springs are drawn only at rest
        for name, view in (("palmar", PALMAR), ("side", SIDE), ("iso", ISO)):
            render(items(P, tag=pose + ":"), view, path(f"V2_pose_{pose}_{name}.png"), size=(1600, 2000), label=f"{title} - {name}")
    print("pose views done")
