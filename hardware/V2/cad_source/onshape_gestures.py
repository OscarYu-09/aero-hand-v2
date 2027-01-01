"""The 12 gestures of gestures.json as configurations of one Onshape Part Studio.

usage: python onshape_gestures.py build WORKDIR     flat STEP, FeatureScript and expected bounding boxes (offline)
       python onshape_gestures.py push  WORKDIR     upload them and create the "Gesture" configuration
       python onshape_gestures.py check WORKDIR     compare every configuration with the expected bounding boxes

The Part Studio holds every rigid part once, as modelled (springs and cords are left out: they cannot bend).
A custom feature, "Pose hand", moves the bodies of each link with the transform of the selected gesture and
creates the gesture's virtual object.  The poses are static: there are no mates to drag.
Keys come from ONSHAPE_ACCESS_KEY / ONSHAPE_SECRET_KEY; they are never written anywhere.
"""
import json, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
DATA = os.path.join(HERE, "..", "gestures.json")
FS_FILE = os.path.join(HERE, "pose_hand.fs")
ORDER = ("full_extension", "cylindrical", "spherical", "pulp_pinch", "tripod_pinch", "lateral_pinch", "hook",
         "diagonal_volar", "extension", "platform", "index_pointing", "tip_to_tip")
STEP_NAME = "AERO_HAND_V2_gesture_base.step"
STUDIO_NAME, FS_NAME = "AERO_HAND_V2_gestures", "pose_hand"


# ------------------------------------------------------------------ offline part
def bodies():
    """(part name, link, solid, colour) of every rigid body, as modelled"""
    import cadquery as cq
    from audit import load_parts
    from ds3215 import box
    from params import BOSS_H
    from servos import place
    from render_v2 import colour
    meta, parts = load_parts()
    out = []
    for p in parts:
        if p["kind"] == "flex":
            continue
        shapes = [(p["name"], p["link"], p["shape"])]
        if p["name"] == "DS3215_abd":              # the output spline turns with the lever, the case does not
            above = place(box(-15, 15, -15, 15, BOSS_H + 0.01, 30), "abd")
            shapes = [(p["name"], 0, p["shape"].copy().cut(above)),
                      (p["name"] + "_spline", 17, p["shape"].copy().intersect(above.copy()))]
        for name, link, shape in shapes:
            sols = shape.Solids()
            for k, s in enumerate(sols):
                out.append((name if len(sols) == 1 else f"{name}_{k + 1}", link, s, colour(p)))
    return meta, out


def transforms(meta, pose):
    """4x4 transform of every link from the as-modelled position (the same as audit.posed)"""
    from kin import AXES, link_transforms, rot
    from handmodel import internal
    q = internal(pose)
    T = link_transforms(q)
    S, P1 = np.array(meta["abd"]["S"]), np.array(meta["abd"]["P1"])
    T[17] = rot(S, AXES["thumb_abd"][1], q["thumb_abd"])
    T["bar"] = np.eye(4)
    T["bar"][:3, 3] = (T[17][:3, :3] @ P1 + T[17][:3, 3]) - P1
    return T


def num(x):
    return "0" if abs(x) < 1e-12 else f"{float(x):.15g}"


def vec(v):
    return "[" + ", ".join(num(x) for x in v) + "]"


def mat(M):
    u, _, vt = np.linalg.svd(np.array(M, float))        # exactly orthonormal, or opTransform rejects it
    return "[" + ", ".join(vec(row) for row in u @ vt) + "]"


def enum_name(g):
    return g.upper()


def object_fs(o):
    if not o:
        return "undefined"
    d = f'"type" : "{o["type"]}", "centre" : {vec(o["centre"])}'
    if o["type"] == "sphere":
        d += f', "radius" : {num(o["radius"])}'
    elif o["type"] == "cylinder":
        a = np.array(o["axis"], float)
        d += f', "axis" : {vec(a / np.linalg.norm(a))}, "radius" : {num(o["radius"])}, "length" : {num(o["length"])}'
    else:
        d += f', "rotation" : {mat(o["rotation"])}, "half" : {vec(o["half_extents"])}'
    return "{ " + d + " }"


def build(work):
    import cadquery as cq
    os.makedirs(work, exist_ok=True)
    meta, body = bodies()
    data = json.load(open(DATA))

    asm = cq.Assembly(name=STUDIO_NAME)
    for name, link, s, rgb in body:
        asm.add(cq.Workplane().add(s), name=name, color=cq.Color(*rgb))
    asm.export(os.path.join(work, STEP_NAME), write_pcurves=False)

    from audit import _moved

    def box6(shape):             # from the mesh: OpenCascade's analytic box is too large for the pads
        V = np.array([v.toTuple() for v in shape.copy().tessellate(0.02, 0.2)[0]])
        return [float(x) for x in np.concatenate([V.min(0), V.max(0)])]
    table = [(name, str(link), box6(s)) for name, link, s, _ in body]
    moving = [t for t in table if t[1] != "0"]
    links = sorted({t[1] for t in moving}, key=lambda k: (len(k), k))

    expected = {}
    for g in ORDER:
        T = transforms(meta, {k: tuple(v) for k, v in data[g]["pose"].items()})
        T = {str(k): v for k, v in T.items()}
        expected[g] = [box6(_moved(sh, T[l])) if l != "0" and not np.allclose(T[l], np.eye(4)) else rest
                       for (_, l, rest), (_, _, sh, _) in zip(table, body)]
    json.dump(dict(names=[t[0] for t in table], links=[t[1] for t in table], expected=expected),
              open(os.path.join(work, "expected.json"), "w"))

    L = []
    w = L.append
    w("// Generated by onshape_gestures.py from gestures.json. Edit there, not here.")
    w("")
    w("export enum Gesture")
    w("{")
    for k, g in enumerate(ORDER):
        w(f'    annotation {{ "Name" : "{k + 1}. {data[g]["info"]["title"]}" }}')
        w(f"    {enum_name(g)}" + ("," if k < len(ORDER) - 1 else ""))
    w("}")
    w("")
    w("// [link, bounding box of the body as modelled: min corner then max corner (mm)]")
    w("const BODIES = [")
    w(",\n".join(f'    ["{l}", {vec(b)}]' for _, l, b in moving))
    w("];")
    w("")
    w("// per gesture: link -> [rotation, translation (mm)], and the virtual object")
    w("const POSES = {")
    entries = []
    for g in ORDER:
        T = transforms(meta, {k: tuple(v) for k, v in data[g]["pose"].items()})
        T = {str(k): v for k, v in T.items()}
        move = ",\n".join(f'            "{l}" : [{mat(T[l][:3, :3])}, {vec(T[l][:3, 3])}]'
                          for l in links if not np.allclose(T[l], np.eye(4)))
        entries.append(f'    Gesture.{enum_name(g)} : {{\n        "move" : {{\n{move} }},\n'
                       f'        "object" : {object_fs(data[g]["object"])},\n'
                       f'        "label" : "{data[g].get("info", {}).get("object", "")}" }}')
    w(",\n".join(entries))
    w("};")
    w("")
    w(FEATURE)
    open(FS_FILE, "w").write("\n".join(L) + "\n")
    print(f"{len(body)} bodies ({len(moving)} move), {len(ORDER)} gestures; wrote {STEP_NAME} and pose_hand.fs")


FEATURE = r'''annotation { "Feature Type Name" : "Pose hand" }
export const poseHand = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Gesture" }
        definition.gesture is Gesture;
    }
    {
        const pose = POSES[definition.gesture];
        const solids = evaluateQuery(context, qBodyType(qEverything(EntityType.BODY), BodyType.SOLID));
        var boxes = [];
        for (var body in solids)
        {
            var bounds = [];       // stays empty for a body Onshape cannot measure (palm_rear_shell, which never moves)
            try silent
            {
                const b = evBox3d(context, { "topology" : body, "tight" : true });
                bounds = concatenateArrays([b.minCorner / millimeter, b.maxCorner / millimeter]);
            }
            boxes = append(boxes, bounds);
        }
        // find the body of every table entry by its bounding box
        var used = {};
        var members = {};
        var missing = 0;
        for (var entry in BODIES)
        {
            var best = -1;
            var bestScore = 1e9;
            for (var i = 0; i < size(solids); i += 1)
            {
                if (used[i] == true || size(boxes[i]) == 0)
                    continue;
                var score = 0;
                for (var k = 0; k < 6; k += 1)
                    score = max(score, abs(boxes[i][k] - entry[1][k]));
                if (score < bestScore)
                {
                    best = i;
                    bestScore = score;
                }
            }
            if (best < 0 || bestScore > 1.0)
            {
                missing += 1;
                continue;
            }
            used[best] = true;
            members[entry[0]] = members[entry[0]] == undefined ? [solids[best]] : append(members[entry[0]], solids[best]);
        }
        if (missing > 0)
            throw regenError("Pose hand: " ~ missing ~ " bodies of the hand were not found");

        var n = 0;
        for (var link, move in pose.move)
        {
            n += 1;
            opTransform(context, id + ("link" ~ n), {
                        "bodies" : qUnion(members[link]),
                        "transform" : transform(move[0] as Matrix, (move[1] as Vector) * millimeter) });
        }

        const thing = pose.object;
        if (thing != undefined)
        {
            const centre = (thing.centre as Vector) * millimeter;
            if (thing["type"] == "sphere")
                opSphere(context, id + "object", { "center" : centre, "radius" : thing.radius * millimeter });
            else if (thing["type"] == "cylinder")
            {
                const half = (thing.axis as Vector) * (thing.length / 2) * millimeter;
                fCylinder(context, id + "object", { "bottomCenter" : centre - half, "topCenter" : centre + half,
                            "radius" : thing.radius * millimeter });
            }
            else
            {
                const half = (thing.half as Vector) * millimeter;
                fCuboid(context, id + "object", { "corner1" : -half, "corner2" : half });
                opTransform(context, id + "placeObject", {
                            "bodies" : qCreatedBy(id + "object", EntityType.BODY),
                            "transform" : transform(thing.rotation as Matrix, centre) });
            }
            const made = qCreatedBy(id + "object", EntityType.BODY);
            setProperty(context, { "entities" : made, "propertyType" : PropertyType.NAME, "value" : "object: " ~ pose.label });
            setProperty(context, { "entities" : made, "propertyType" : PropertyType.APPEARANCE,
                        "value" : color(0.2, 0.45, 0.85, 0.45) });
        }
    });'''


# ------------------------------------------------------------------ Onshape
def state(work, **update):
    path = os.path.join(work, "onshape_state.json")
    s = json.load(open(path)) if os.path.exists(path) else {}
    if update:
        s.update(update)
        json.dump(s, open(path, "w"), indent=1)
    return s


def push(work):
    from onshape_push import req, DID
    s = state(work)
    wid = s.get("wid") or req("GET", f"/documents/{DID}")["defaultWorkspace"]["id"]
    s = state(work, wid=wid)

    if "studio" not in s:
        with open(os.path.join(work, STEP_NAME), "rb") as f:
            data = {"translate": "true", "flattenAssemblies": "true", "yAxisIsUp": "false", "allowFaultyParts": "true",
                    "storeInDocument": "true", "encodedFilename": STEP_NAME, "importInBackground": "true"}
            res = req("POST", f"/blobelements/d/{DID}/w/{wid}",
                      files={"file": (STEP_NAME, f, "application/octet-stream")}, data=data)
        import time
        tid = res["translationId"]
        for _ in range(120):
            time.sleep(20)
            t = req("GET", f"/translations/{tid}")
            if t["requestState"] != "ACTIVE":
                break
        print("import:", t["requestState"], t.get("failureReason") or "", t.get("resultElementIds"))
        assert t["requestState"] == "DONE"
        els = req("GET", f"/documents/d/{DID}/w/{wid}/elements")
        studios = [e for e in els if e["id"] in t["resultElementIds"] and e["elementType"] == "PARTSTUDIO"]
        assert len(studios) == 1, [e["name"] for e in studios]
        s = state(work, studio=studios[0]["id"])

    if "fs" not in s:
        e = req("POST", f"/featurestudios/d/{DID}/w/{wid}", json={"name": FS_NAME})
        s = state(work, fs=e["id"])

    cur = req("GET", f"/featurestudios/d/{DID}/w/{wid}/e/{s['fs']}")
    if "header" not in s:                    # the template of a new Feature Studio names the current std version
        head = [l for l in cur["contents"].splitlines() if l.startswith(("FeatureScript", "import("))]
        s = state(work, header="\n".join(head[:2]))
    cur["contents"] = s["header"] + "\n\n" + open(FS_FILE).read()
    req("POST", f"/featurestudios/d/{DID}/w/{wid}/e/{s['fs']}", json=cur)
    specs = req("GET", f"/featurestudios/d/{DID}/w/{wid}/e/{s['fs']}/featurespecs")
    spec = [x for x in specs.get("featureSpecs", []) if x.get("featureType") == "poseHand"]
    assert spec, "the FeatureScript did not compile"
    ns = spec[0]["namespace"]
    s = state(work, namespace=ns)
    print("Feature Studio compiled, namespace", ns)

    data_g = json.load(open(DATA))
    conf = req("GET", f"/elements/d/{DID}/w/{wid}/e/{s['studio']}/configuration")
    if not conf.get("configurationParameters"):
        conf = {k: conf[k] for k in ("serializationVersion", "sourceMicroversion", "libraryVersion") if k in conf}
        conf["btType"] = "BTConfigurationUpdateCall-2933"
        conf["configurationParameters"] = [{
            "btType": "BTMConfigurationParameterEnum-105", "parameterId": "Gesture", "parameterName": "Gesture",
            "enumName": "Gesture_conf", "namespace": "", "defaultValue": ORDER[0],
            "options": [{"btType": "BTMEnumOption-592", "option": g,
                         "optionName": f"{k + 1}. {data_g[g]['info']['title']}"} for k, g in enumerate(ORDER)]}]
        req("POST", f"/elements/d/{DID}/w/{wid}/e/{s['studio']}/configuration", json=conf)
        print("configuration input 'Gesture' created")

    value = lambda g: {"btType": "BTMParameterEnum-145", "enumName": "Gesture",          # no parameterId here
                       "namespace": ns, "value": enum_name(g)}
    feature = {"btType": "BTMFeature-134", "featureType": "poseHand", "name": "Pose hand", "namespace": ns,
               "parameters": [{"btType": "BTMParameterConfigured-2222", "parameterId": "gesture",
                               "configurationParameterId": "Gesture",
                               "values": [{"btType": "BTMConfiguredValueByEnum-1923", "enumName": "Gesture_conf",
                                           "namespace": "", "enumValue": g, "value": value(g)} for g in ORDER]}]}
    url = f"/partstudios/d/{DID}/w/{wid}/e/{s['studio']}/features"
    listed = req("GET", url)
    body = {"btType": "BTFeatureDefinitionCall-1406", "feature": feature,
            "serializationVersion": listed["serializationVersion"], "sourceMicroversion": listed["sourceMicroversion"],
            "libraryVersion": listed.get("libraryVersion")}
    old = [f for f in listed.get("features", []) if f.get("featureType") == "poseHand"]
    if old:
        feature["featureId"] = old[0]["featureId"]
        url += f"/featureid/{old[0]['featureId']}"
    r = req("POST", url, json=body)
    print("Pose hand feature:", r["featureState"]["featureStatus"])


# FeatureScript that reports the bounding box of every solid, object included
EVAL = '''function(context is Context, queries)
{
    var out = [];
    for (var body in evaluateQuery(context, qBodyType(qEverything(EntityType.BODY), BodyType.SOLID)))
    {
        var row = getProperty(context, { "entity" : body, "propertyType" : PropertyType.NAME });
        try silent
        {
            const b = evBox3d(context, { "topology" : body, "tight" : true });
            row = concatenateArrays([b.minCorner / millimeter, b.maxCorner / millimeter]);
        }
        out = append(out, row);          // a name instead of a box: Onshape cannot measure that body
    }
    return out;
}'''


def plain(v):
    """BTFSValue json -> python"""
    t = v.get("btType", "")
    if "Array" in t:
        return [plain(x) for x in v["value"]]
    return v.get("value")


def check(work):
    from onshape_push import req, DID
    s = state(work)
    exp = json.load(open(os.path.join(work, "expected.json")))
    data = json.load(open(DATA))
    bad = 0
    for g in ORDER:
        r = req("POST", f"/partstudios/d/{DID}/w/{s['wid']}/e/{s['studio']}/featurescript",
                params={"configuration": f"Gesture={g}"}, json={"script": EVAL})
        rows = plain(r["result"])
        skipped = [x for x in rows if isinstance(x, str)]
        got = np.array([x for x in rows if not isinstance(x, str)], float)
        assert all(exp["links"][exp["names"].index(n)] == "0" for n in skipped), skipped     # never a moving part
        worst, used = 0.0, set()
        for name, row in zip(exp["names"], exp["expected"][g]):
            if name in skipped:
                continue
            d = np.abs(got - row).max(axis=1)
            d[list(used)] = 1e9
            i = int(np.argmin(d)); used.add(i); worst = max(worst, float(d[i]))
        rest = [got[i] for i in range(len(got)) if i not in used]
        o = data[g]["object"]
        obj = "no object" if not rest else \
            f"object centre off by {np.linalg.norm((rest[0][:3] + rest[0][3:]) / 2 - o['centre']):.3f} mm"
        ok = worst < 1.0 and len(rest) == (1 if o else 0)
        bad += not ok
        print(f"{g:16} {len(rows)} bodies ({len(skipped)} not measurable: {', '.join(skipped)}), worst error {worst:.3f} mm, "
              f"{obj} {'ok' if ok else 'MISMATCH'}", flush=True)
    print("configurations that differ:", bad)
    return bad


if __name__ == "__main__":
    {"build": build, "push": push, "check": check}[sys.argv[1]](sys.argv[2])
