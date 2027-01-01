"""Renders of the gestures (with their virtual objects) and of the per-finger range of motion.

usage: python gesture_render.py poses            ../renders/gestures/*.png + gesture_overview.png
       python gesture_render.py rom              ../renders/rom_min_max.png + rom_one_finger.gif
       python gesture_render.py gifs [plan]      ../renders/gestures/*.gif + gesture_motion.json
                                                 ("plan": only choose and check the motion paths)
"""
import json, os, sys, tempfile
import numpy as np
import vtk
from PIL import Image, ImageDraw, ImageFont

import render_views as rv
from render_v2 import colour
from audit import load_parts
from kin import AXES, link_transforms, rot
from handmodel import FINGERS, FLINK, internal
from rom import NEUTRAL

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "..", "gestures.json")
ROMF = os.path.join(HERE, "..", "rom.json")
MOTION = os.path.join(HERE, "..", "gesture_motion.json")
REND = os.path.join(HERE, "..", "renders")

ISO = ((0.55, -0.72, 0.42), (0, 0, 1))
PINKY = ((-1, -0.18, 0.12), (0, 0, 1))
THUMB = ((1, -0.25, 0.15), (0, 0, 1))
PALM = ((0, -1, 0), (0, 0, 1))
TOP = ((0.12, -0.3, 1), (0, 1, 0))
LOW = ((0.4, -1, -0.45), (0, 0, 1))
VIEWS = {"full_extension": (PALM, ISO), "cylindrical": (ISO, PINKY), "spherical": (ISO, PINKY),
         "pulp_pinch": (ISO, THUMB), "tripod_pinch": (ISO, TOP), "lateral_pinch": (THUMB, ISO),
         "hook": (ISO, PINKY), "diagonal_volar": (PALM, ISO), "extension": (PINKY, ISO),
         "platform": (((1, -0.28, 0.1), (0, -1, 0)), ISO), "index_pointing": (ISO, PALM), "tip_to_tip": (THUMB, ISO)}
ORDER = ("full_extension", "cylindrical", "spherical", "pulp_pinch", "tripod_pinch", "lateral_pinch", "hook",
         "diagonal_volar", "extension", "platform", "index_pointing", "tip_to_tip")
OBJ_RGB = (0.20, 0.45, 0.85)


def font(size):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",):
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default(size)


def obj_poly(d):
    m = np.eye(4)
    if d["type"] == "sphere":
        s = vtk.vtkSphereSource(); s.SetRadius(d["radius"]); s.SetThetaResolution(72); s.SetPhiResolution(48)
        m[:3, 3] = d["centre"]
    elif d["type"] == "cylinder":
        s = vtk.vtkCylinderSource(); s.SetRadius(d["radius"]); s.SetHeight(d["length"]); s.SetResolution(96)
        a = np.array(d["axis"]); a = a / np.linalg.norm(a)                   # VTK cylinders run along Y
        e = np.cross(a, [0, 0, 1.0] if abs(a[2]) < 0.9 else [1.0, 0, 0]); e /= np.linalg.norm(e)
        m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = e, a, np.cross(e, a), d["centre"]
    else:
        s = vtk.vtkCubeSource()
        h = d["half_extents"]
        s.SetXLength(2 * h[0]); s.SetYLength(2 * h[1]); s.SetZLength(2 * h[2])
        m[:3, :3], m[:3, 3] = d["rotation"], d["centre"]
    mat = vtk.vtkMatrix4x4()
    for i in range(4):
        for j in range(4):
            mat.SetElement(i, j, float(m[i, j]))
    t = vtk.vtkTransform(); t.SetMatrix(mat)
    f = vtk.vtkTransformPolyDataFilter(); f.SetTransform(t); f.SetInputConnection(s.GetOutputPort()); f.Update()
    return f.GetOutput()


def hand_items(meta, parts, pose, tag=""):
    """render items of a pose; every part is tessellated once (at rest) and then moved with its link"""
    q = internal(pose)
    T = link_transforms(q)
    S, P1 = np.array(meta["abd"]["S"]), np.array(meta["abd"]["P1"])
    T[17] = rot(S, AXES["thumb_abd"][1], q["thumb_abd"])          # abduction lever and link, as in audit.posed
    T["bar"] = np.eye(4); T["bar"][:3, 3] = (T[17][:3, :3] @ P1 + T[17][:3, 3]) - P1
    P = [p for p in parts if p["kind"] != "flex"]
    out = []
    for p in P:
        pd = rv.mesh(p["shape"], "rest:" + p["name"])
        M = T[p["link"]]
        if not np.allclose(M, np.eye(4)):
            pd = moved(pd, M)
        out.append((pd, colour(p), 1.0, (0, 0, 0)))
    return P, out


def moved(pd, m):
    mat = vtk.vtkMatrix4x4()
    for i in range(4):
        for j in range(4):
            mat.SetElement(i, j, float(m[i, j]))
    t = vtk.vtkTransform(); t.SetMatrix(mat)
    f = vtk.vtkTransformPolyDataFilter(); f.SetTransform(t); f.SetInputData(pd); f.Update()
    return f.GetOutput()


THUMB_L, INDEX_L, MIDDLE_L = (13, 14, 15, 16), (1, 5, 9), (2, 6, 10)
CLOSE = {"pulp_pinch": (THUMB_L, INDEX_L), "tripod_pinch": (THUMB_L, INDEX_L, MIDDLE_L),
         "lateral_pinch": (THUMB_L, INDEX_L), "tip_to_tip": (THUMB_L, INDEX_L)}


def unit(v):
    return v / np.linalg.norm(v)


def closeup(name, e, posed_parts, its, png):
    """only the digits that take part, looking along the contact plane"""
    keep = [(p, it) for p, it in zip(posed_parts, its) if any(p["link"] in l for l in CLOSE[name])]
    pts = lambda link: np.vstack([np.array([it[0].GetPoint(i) for i in range(it[0].GetNumberOfPoints())])
                                  for p, it in keep if p["link"] == link])
    o = e["object"]
    if name == "pulp_pinch":
        d = unit(np.array(o["axis"]))                                   # along the marker
    elif name == "lateral_pinch":
        d = np.array(o["rotation"])[:, 0]                               # along the key
    else:
        a, b = pts(13), pts(1)
        if o:
            c = np.array(o["centre"])
        else:
            from scipy.spatial import cKDTree
            dist, i = cKDTree(b).query(a)
            c = (a[np.argmin(dist)] + b[i[np.argmin(dist)]]) / 2
        d = unit(np.cross(a.mean(0) - c, b.mean(0) - c))
    d = d if d @ np.array([1.0, -0.2, 0.4]) > 0 else -d
    up = np.array([0, 0, 1.0]) if abs(d[2]) < 0.85 else np.array([0, -1.0, 0])
    items = [it for _, it in keep]
    if o:
        items.append((obj_poly(o), OBJ_RGB, 0.55, (0, 0, 0)))
    rv.render(items, (tuple(d), tuple(up)), png, size=(800, 950))


def caption(im, title, sub=""):
    w = im.width
    head = Image.new("RGB", (w, 96 if sub else 60), "white")
    d = ImageDraw.Draw(head)
    d.text((18, 10), title, font=font(34), fill=(20, 20, 20))
    if sub:
        d.text((18, 56), sub, font=font(22), fill=(80, 80, 80))
    out = Image.new("RGB", (w, head.height + im.height), "white")
    out.paste(head, (0, 0)); out.paste(im, (0, head.height))
    return out


def poses_png():
    meta, parts = load_parts()
    data = json.load(open(DATA))
    os.makedirs(os.path.join(REND, "gestures"), exist_ok=True)
    thumbs = []
    with tempfile.TemporaryDirectory() as tmp:
        for k, name in enumerate(ORDER):
            e = data[name]
            pose = {a: tuple(b) for a, b in e["pose"].items()}
            P, it = hand_items(meta, parts, pose, name + ":")
            extra = []
            if name in CLOSE:
                png = os.path.join(tmp, name + "_close.png")
                closeup(name, e, P, it, png)
                extra = [Image.open(png).convert("RGB")]
            if e["object"]:
                it.append((obj_poly(e["object"]), OBJ_RGB, 0.42, (0, 0, 0)))
            ims = []
            for j, view in enumerate(VIEWS[name]):
                png = os.path.join(tmp, f"{name}{j}.png")
                rv.render(it, view, png, size=(800, 950))
                ims.append(Image.open(png).convert("RGB"))
            ims += extra
            pair = Image.new("RGB", (800 * len(ims), 950), "white")
            for j, im in enumerate(ims):
                pair.paste(im, (800 * j, 0))
            if extra:
                ImageDraw.Draw(pair).text((1620, 10), "close-up: participating digits only", font=font(26), fill=(80, 80, 80))
            p = e["pose"]
            sub = (f"thumb abd/flex/MCP-IP {p['thumb'][0]:.0f}/{p['thumb'][1]:.0f}/{p['thumb'][2]:.0f}    "
                   + "    ".join(f"{f} {p[f][0]:.0f}/{p[f][1]:.0f}" for f in FINGERS) + "   (MCP/PIP=DIP, deg)")
            code = e["info"]["ahap"]
            code = "not an AHAP type" if code.startswith("-") else "AHAP " + code
            title = f"{k + 1}. {e['info']['title']}   [{code}]   rules {e['rules_met'][0]}/{e['rules_met'][1]}"
            caption(pair, title, sub).save(os.path.join(REND, "gestures", f"{k + 1:02d}_{name}.png"), optimize=True)
            thumbs.append(caption(ims[0].resize((500, 594)), f"{k + 1}. {e['info']['title']}"))
            print(name, flush=True)
    sheet = Image.new("RGB", (4 * 500, 3 * thumbs[0].height), "white")
    for k, t in enumerate(thumbs):
        sheet.paste(t, (500 * (k % 4), t.height * (k // 4)))
    sheet.save(os.path.join(REND, "gesture_overview.png"), optimize=True)


def sweeps(rom):
    """(label, pose at value v, top value) : exactly one digit (and one of its drives) moves per sweep"""
    t = lambda abd, fl, th: dict(NEUTRAL, thumb=(abd, fl, th))
    out = [("thumb CMC abduction", lambda v: t(v, 0, 0), 10, 100),
           ("thumb CMC flexion (abd 40)", lambda v: t(40, v, 0), 0, 55),
           ("thumb MCP = IP (abd 40)", lambda v: t(40, 0, v), 0, 90)]
    for f in FINGERS:
        out.append((f"{f} MCP = PIP = DIP", lambda v, f=f: dict(NEUTRAL, **{f: (v, v)}), 0, rom[f]["curl"]["max"]))
    return out


def rom_png_gif():
    meta, parts = load_parts()
    rom = json.load(open(ROMF))
    with tempfile.TemporaryDirectory() as tmp:
        # min (ghost) over max (solid), one panel per digit
        panels = []
        for name in ("thumb",) + FINGERS:
            if name == "thumb":
                lo, hi, links = dict(NEUTRAL), dict(NEUTRAL, thumb=(70, 30, 45)), (16, 15, 14, 13)
                text = "abd 10-100, flex 0-55, MCP/IP 0-90 (coupled, see table)"
                hi_label = "shown: 10/0/0 and 70/30/45"
            else:
                m = rom[name]["curl"]["max"]
                lo, hi, links = dict(NEUTRAL), dict(NEUTRAL, **{name: (m, m)}), FLINK[name]
                text, hi_label = f"MCP = PIP = DIP 0-{m} deg", ""
            P, it = hand_items(meta, parts, hi, name + "hi:")
            it = [(a, (0.90, 0.35, 0.15) if p["link"] in links else b, c, d) for p, (a, b, c, d) in zip(P, it)]
            G, ghost = hand_items(meta, parts, lo, name + "lo:")
            it += [(a, (0.35, 0.55, 0.9), 0.28, d) for p, (a, b, c, d) in zip(G, ghost) if p["link"] in links]
            png = os.path.join(tmp, name + ".png")
            rv.render(it, THUMB if name != "thumb" else ISO, png, size=(700, 950))
            panels.append(caption(Image.open(png).convert("RGB"), name, f"{text}  {hi_label}"))
        sheet = Image.new("RGB", (3 * 700, 2 * panels[0].height), "white")
        for k, p in enumerate(panels):
            sheet.paste(p, (700 * (k % 3), p.height * (k // 3)))
        sheet.save(os.path.join(REND, "rom_min_max.png"), optimize=True)

        frames, hold = [], []
        for s, (label, make, lo, hi) in enumerate(sweeps(rom)):
            ups = []
            for i, v in enumerate(np.linspace(lo, hi, 7)):
                _, it = hand_items(meta, parts, make(float(v)), f"s{s}v{i}:")
                png = os.path.join(tmp, f"g{s}_{i}.png")
                rv.render(it, ISO, png, size=(600, 760))
                ups.append(caption(Image.open(png).convert("RGB"), label, f"{v:.0f} deg   (min {lo}, max {hi})"))
            seq = ups + ups[-2:0:-1]
            frames += [u.convert("P", palette=Image.ADAPTIVE, colors=128) for u in seq]
            hold += [500 if i in (0, 6) else 110 for i in range(len(seq))]
            print(label, flush=True)
        frames[0].save(os.path.join(REND, "rom_one_finger.gif"), save_all=True, append_images=frames[1:],
                       duration=hold, loop=0, optimize=True)


# ---- one animation per gesture ---------------------------------------------------------------------
STEPS = 12
RELAXED = dict(thumb=(40, 15, 20), **{f: (45, 45) for f in FINGERS})
# when each group of joints moves: (start, end) as fractions of the motion
ORDERS = {
    "all joints together":        dict(abd=(0, 1), thumb=(0, 1), fingers=(0, 1)),
    "thumb opposes, then close":  dict(abd=(0, 0.4), thumb=(0.4, 1), fingers=(0.4, 1)),
    "fingers first, then thumb":  dict(abd=(0, 0.5), thumb=(0.5, 1), fingers=(0, 0.7)),
    "thumb first, then fingers":  dict(abd=(0, 0.3), thumb=(0.3, 0.6), fingers=(0.6, 1)),
    "thumb last":                 dict(abd=(0.5, 0.75), thumb=(0.75, 1), fingers=(0, 0.5)),
}
SINK = 1.5             # mm a sampled hand point may be inside the virtual object on the way


def between(start, goal, order, t):
    def part(key):
        a, b = order[key]
        return float(np.clip((t - a) / (b - a), 0, 1))
    mix = lambda a, b, k: round(a + (b - a) * k, 2)
    th = [mix(start["thumb"][0], goal["thumb"][0], part("abd")),
          mix(start["thumb"][1], goal["thumb"][1], part("thumb")),
          mix(start["thumb"][2], goal["thumb"][2], part("thumb"))]
    return dict(thumb=tuple(th), **{f: tuple(mix(a, b, part("fingers")) for a, b in zip(start[f], goal[f]))
                                    for f in FINGERS})


def plan(meta, parts):
    """for every gesture the order of joint motion with no solid overlap and the least object penetration"""
    from gestures import load_obj
    from handmodel import Hand
    from rom import pose_overlap
    h = Hand(parts, spacing=1.0)
    data = json.load(open(DATA))
    out = {}
    for name in ORDER:
        e = data[name]
        goal = {k: tuple(v) for k, v in e["pose"].items()}
        start = RELAXED if name == "full_extension" else NEUTRAL
        obj = load_obj(e["object"])

        def depth(pose):
            if obj is None or name == "platform":            # the platform plate is brought to the still hand
                return 0.0
            T = h.transforms(pose)
            return max([0.0] + [-float(obj.sdf(h.points(T, l)).min()) for l in h.cloud if isinstance(l, (int, np.integer))])

        options = []
        for k, (label, order) in enumerate(ORDERS.items()):
            poses = [between(start, goal, order, i / STEPS) for i in range(STEPS + 1)]
            d = [depth(p) for p in poses]
            hit = [i for i, v in enumerate(d) if v > SINK]
            appear = hit[-1] + 1 if hit else 0               # first frame from which the object is clear
            options.append((appear, k, label, poses, d))
        best = None
        for appear, k, label, poses, d in sorted(options, key=lambda o: (o[0], o[1])):
            bad = []
            for i, p in enumerate(poses):
                found = pose_overlap(meta, parts, None, p, first=True)
                if found:
                    bad.append((i, found[0]))
                    break
            print(f"{name:16} '{label}': object from frame {appear}, solid overlap {bad or 'none'}", flush=True)
            if best is None or not bad:
                best = dict(order=label, object_from_frame=appear, overlaps=bad, poses=poses,
                            max_object_depth_mm=round(max(d[appear:]), 2))
            if not bad:
                break
        out[name] = best
        json.dump(out, open(MOTION, "w"))
    return out


def gifs():
    meta, parts = load_parts()
    motion = json.load(open(MOTION)) if os.path.exists(MOTION) and "plan" not in sys.argv else plan(meta, parts)
    if "plan" in sys.argv:
        return
    data = json.load(open(DATA))
    size = (480, 600)
    with tempfile.TemporaryDirectory() as tmp:
        for k, name in enumerate(ORDER):
            e, m = data[name], motion[name]
            scenes = []
            for i, pose in enumerate(m["poses"]):
                _, it = hand_items(meta, parts, {a: tuple(b) for a, b in pose.items()}, "")
                if e["object"] and i >= m["object_from_frame"]:
                    o = dict(e["object"])
                    if name == "platform":                   # comes down from the palm side
                        o["centre"] = [o["centre"][0], o["centre"][1] - 70 * (1 - i / STEPS), o["centre"][2]]
                    it.append((obj_poly(o), OBJ_RGB, 0.42, (0, 0, 0)))
                scenes.append(it)
            # one camera for all frames: fit it to everything that is ever drawn
            b = np.array([it[0].GetBounds() for s in scenes for it in s])
            bounds = [v for pair in zip(b[:, ::2].min(0), b[:, 1::2].max(0)) for v in pair]
            title = f"{k + 1}. {e['info']['title']}"
            sub = e["info"]["object"] if e["object"] else ("tips meet" if name == "tip_to_tip" else "no object")
            frames = []
            for i, it in enumerate(scenes):
                pair = Image.new("RGB", (size[0] * 2, size[1]), "white")
                for j, view in enumerate(VIEWS[name]):
                    png = os.path.join(tmp, f"{name}_{i}_{j}.png")
                    rv.render(it, view, png, size=size, bounds=bounds)
                    pair.paste(Image.open(png).convert("RGB"), (size[0] * j, 0))
                frames.append(caption(pair, title, sub).convert("P", palette=Image.ADAPTIVE, colors=128))
            seq = frames + frames[-2:0:-1]
            hold = [90] * len(seq)
            hold[0], hold[len(frames) - 1] = 800, 1600
            seq[0].save(os.path.join(REND, "gestures", f"{k + 1:02d}_{name}.gif"), save_all=True,
                        append_images=seq[1:], duration=hold, loop=0, optimize=True)
            print(name, "gif written", flush=True)


if __name__ == "__main__":
    {"poses": poses_png, "rom": rom_png_gif, "gifs": gifs}[sys.argv[1]]()
