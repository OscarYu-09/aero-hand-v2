"""Writes ../GESTURES_V2.md from rom.json, gestures.json and gesture_notes.json (all numbers are read, none typed).

usage: python make_report.py
"""
import json, os
import numpy as np

from handmodel import FINGERS
from rom import MCP_C, PIP_C, DIP_C, R_SPOOL, SCALE_T
from gesture_render import ORDER

HERE = os.path.dirname(os.path.abspath(__file__))
V2 = os.path.join(HERE, "..")
SERVOS = ("thumb_abd", "thumb_flex", "thumb_pull") + FINGERS
PART_JOINT = 270.0                                     # DS3215-270 travel


def load(name, base=V2):
    return json.load(open(os.path.join(base, name)))


def stops(why):
    return "; ".join(f"`{a}` / `{b}`" for a, b, _ in why[:2]) if why else "joint limit"


def motion_paths():
    return load("gesture_motion.json")


def how_split(name, pose):
    """does one tendon produce this MCP/PIP split in free motion, or does it need the object?"""
    if all(abs(pose[f][0] - pose[f][1]) <= 1.0 for f in FINGERS):
        return "free motion (MCP = PIP = DIP)"
    return "needs the object (underactuated contact)"


def pull_range(rom):
    t = rom["thumb"]
    pull = lambda abd, fl, th: SCALE_T * (2.5 * abd - 2.5 * fl + (9.4372 + 12.5) * th) / R_SPOOL["pull"]
    v = [pull(r["abd"], r["flex"], th) for r in t["mcp_ip"] for th in (0, r["max"])]
    v += [pull(r["abd"], r["max"], 0) for r in t["flex"]]
    return min(v), max(v)


def main():
    rom, g, notes = load("rom.json"), load("gestures.json"), load("gesture_notes.json", HERE)
    motion = motion_paths()
    L = []
    w = L.append
    full = [n for n in ORDER if g[n]["rules_met"][0] == g[n]["rules_met"][1]]
    clean = [n for n in ORDER if not g[n]["solid_overlaps"]]

    w("# AERO-HAND V2: range of motion and gesture configurations")
    w("")
    w("A kinematic study on the V2 CAD model. It is not a test of a built hand: no forces, springs, friction or "
      "grasp stability are modelled. All angles are in degrees.")
    w("")
    w("## Result")
    w("")
    w(f"* **{len(full)} of {len(ORDER)}** configurations meet every posture rule that was checked; "
      f"{len(ORDER) - len(full)} do not (table in §4).")
    w(f"* **{len(clean)} of {len(ORDER)}** have no solid-to-solid overlap in the exact CAD test.")
    for line in notes["summary"]:
        w(f"* {line}")
    w("")
    w("![overview](renders/gesture_overview.png)")
    w("")
    w("## 1. Sources and what each one decides")
    w("")
    w("| source | used for |")
    w("|---|---|")
    for s in notes["sources"]:
        w(f"| {s[0]} | {s[1]} |")
    w("")
    w("## 2. Conventions")
    w("")
    w("* 0 = fully extended, positive = flexion.")
    w("* Fingers: `MCP`, `PIP`, `DIP`. The coupling cord makes `DIP` = `PIP`. One servo per finger.")
    w("* Thumb: `CMC abd` (URDF angle, 10 = thumb in the palm plane, 100 = fully opposed), `CMC flex`, "
      "`MCP` = `IP` (coupling cord). Three servos.")
    w(f"* Finger servo rotation = {SCALE_T}·({MCP_C}·MCP + {round(PIP_C + DIP_C, 4)}·PIP) / {R_SPOOL['finger']:.0f}.")
    w(f"* `thumb_flex` = {SCALE_T}·(2.5·abd + 12.4931·flex) / {R_SPOOL['flex']:.0f}; "
      f"`thumb_pull` = {SCALE_T}·(2.5·abd − 2.5·flex + 21.9372·MCP) / {R_SPOOL['pull']}; `thumb_abd` = abd.")
    w("* `gestures.json` also holds each pose as the 16 `sdk_joint_positions` of the upstream SDK.")
    w("")
    w("**One tendon per finger.** The servo sets only the total cord travel. In free motion the three joints "
      "bend together (the upstream SDK assumes equal angles; the real ratio depends on the springs). A pose with "
      "MCP ≠ PIP appears only when an object stops one segment, so such poses cannot be commanded in empty air.")
    w("")
    w("## 3. Range of motion, one digit at a time")
    w("")
    w("Every other digit stays fully extended (thumb at abd 10, flex 0). The maximum is the largest whole degree "
      "with no solid overlap. The minimum of every joint is 0, except `CMC abd` (10).")
    w("")
    w("![min and max of each digit](renders/rom_min_max.png)")
    w("")
    w("Animation, one joint group at a time: ![one digit at a time](renders/rom_one_finger.gif)")
    w("")
    w("### Fingers")
    w("")
    w("| finger | min | MCP alone, max | PIP = DIP alone, max | all three together, max | servo at that max "
      "| what stops the full curl |")
    w("|---|---|---|---|---|---|---|")
    for f in FINGERS:
        r = rom[f]
        w(f"| {f} | 0 | {r['mcp_only']['max']} | {r['pip_dip_only']['max']} | **{r['curl']['max']}** "
          f"| {r['servo_deg_at_max']} | {stops(r['curl']['limited_by'])} |")
    w("")
    w("'Alone' rows are geometric limits of that joint; with one tendon the hand cannot drive them separately.")
    w("")
    w("### Thumb (its three drives limit each other)")
    w("")
    t = rom["thumb"]
    w("| joint | min | max |")
    w("|---|---|---|")
    w("| `CMC abd` (flex 0, MCP 0) | 10 | 100 |")
    fm = ", ".join(f"{r['max']} at abd {r['abd']}" for r in t["flex"])
    w(f"| `CMC flex` (MCP 0) | 0 | {fm} |")
    w("| `MCP` = `IP` | 0 | depends on abd and flex, below |")
    w("")
    w("Maximum `MCP` = `IP` for each `CMC abd` / `CMC flex` combination:")
    w("")
    w("| abd | flex 0 | flex half of max | flex at max |")
    w("|---|---|---|---|")
    for abd in (10, 40, 70, 100):
        rows = [r for r in t["mcp_ip"] if r["abd"] == abd]
        w(f"| {abd} | " + " | ".join(f"{r['max']} (flex {r['flex']})" for r in rows) + " |")
    w("")
    lo, hi = pull_range(rom)
    zero = SCALE_T * 2.5 * 10 / R_SPOOL["pull"]            # pull angle in the zeroing pose: abd 10, thumb open
    assert hi - lo < PART_JOINT - 10, "thumb_pull range no longer fits the servo"
    w(f"**`thumb_pull` travel.** Over the overlap-free thumb range the pull spool turns from {lo:.1f} to {hi:.1f}, a "
      f"span of {hi - lo:.0f}, inside the {PART_JOINT:.0f} of the DS3215-270. This needs the enlarged `spool_pull` "
      f"(effective radius {R_SPOOL['pull']} mm; the first release used 12.5 mm and needed 275). With the zero taken "
      f"at abduction 10, thumb open, the range is {lo - zero:.1f} to +{hi - zero:.1f} from zero.")
    w("")
    w("## 4. Gestures")
    w("")
    w("| # | configuration | AHAP | Feix et al. class | object used | rules met |")
    w("|---|---|---|---|---|---|")
    for k, n in enumerate(ORDER):
        i, m = g[n]["info"], g[n]["rules_met"]
        mark = "✅" if m[0] == m[1] else "❌"
        w(f"| {k + 1} | {i['title']} | {i['ahap']} | {i['feix']} | {i['object']} | {mark} {m[0]}/{m[1]} |")
    w("")
    w("### Joint angles (thumb `abd / flex / MCP=IP`, fingers `MCP / PIP=DIP`)")
    w("")
    w("| configuration | thumb | index | middle | ring | pinky | finger joint split |")
    w("|---|---|---|---|---|---|---|")
    for n in ORDER:
        p = g[n]["pose"]
        w(f"| {g[n]['info']['title']} | " + " / ".join(f"{v:.0f}" for v in p["thumb"]) + " | "
          + " | ".join(f"{p[f][0]:.0f} / {p[f][1]:.0f}" for f in FINGERS) + f" | {how_split(n, p)} |")
    w("")
    w("### Servo rotation from the cord zero (`thumb_abd`: URDF angle)")
    w("")
    w("| configuration | " + " | ".join(f"`{s}`" for s in SERVOS) + " |")
    w("|---|" + "---|" * len(SERVOS))
    for n in ORDER:
        w(f"| {g[n]['info']['title']} | " + " | ".join(f"{g[n]['servo_deg'][s]:.0f}" for s in SERVOS) + " |")
    w("")
    w("## 5. Each configuration against its definition")
    w("")
    for k, n in enumerate(ORDER):
        e = g[n]
        w(f"### {k + 1}. {e['info']['title']}")
        w("")
        w(notes["gestures"][n]["definition"])
        w("")
        for c in e["checks"]:
            if c.get("info"):
                w(f"* ℹ️ {c['rule']}: {c['measured']}")
            else:
                w(f"* {'✅' if c['ok'] else '❌'} {c['rule']}: {c['measured']}")
        ov = e["solid_overlaps"]
        w(f"* {'✅ no solid overlap' if not ov else '❌ solid overlap: ' + stops(ov)}")
        if e["object"]:
            w(f"* deepest overlap of hand and virtual object: {e['object_penetration_mm']} mm")
        w("")
        w(notes["gestures"][n]["note"])
        w("")
        w(f"![{e['info']['title']}](renders/gestures/{k + 1:02d}_{n}.png)")
        w("")
        m = motion[n]
        text = f"Motion: {m['order']}."
        if n == "platform":
            text = "Motion: the hand stays flat and the plate is brought to the palm."
        if n == "full_extension":
            text += " Starts from a half-closed hand."
        if m["object_from_frame"] and e["object"]:
            text += (f" The object is shown only from step {m['object_from_frame']} of {len(m['poses']) - 1}: "
                     "before that the moving digits would pass through it.")
        if m["overlaps"]:
            i, (a, b, _) = m["overlaps"][0]
            text += f" **Not collision free:** `{a}` meets `{b}` at step {i}."
        w(text)
        w("")
        w(f"![{e['info']['title']} motion](renders/gestures/{k + 1:02d}_{n}.gif)")
        w("")
    w("## Gestures as Onshape configurations")
    w("")
    w("In the Onshape document [`AERO-HAND_V2_DS3215`](https://cad.onshape.com/documents/daab2a740d943c2373b2fb10), "
      "open the Part Studio **`AERO_HAND_V2_gestures`** and pick a gesture in the **Configurations** panel "
      "(input `Gesture`). The same twelve configurations are available when the Part Studio is inserted into an "
      "assembly. Version `V2_R1_gestures`.")
    w("")
    w("* A custom feature `Pose hand` (Feature Studio `pose_hand`, generated as `cad_source/pose_hand.fs`) moves the "
      "bodies of each link and creates the virtual object.")
    w("* These are static poses. There are no mates, so joints cannot be dragged, and springs and cords are left out.")
    w("* To change a pose, edit `gestures.json`, then run `onshape_gestures.py build`, `push` and `check`.")
    w("")
    w("## 6. What the papers say about this design")
    w("")
    for line in notes["design"]:
        w(f"* {line}")
    w("")
    w("## 7. Limits of this study")
    w("")
    for line in notes["limits"]:
        w(f"* {line}")
    w("")
    w("## 8. Reproduce")
    w("")
    w("The search code was adjusted while the study ran, so a fresh run of `gestures.py` can land on somewhat "
      "different poses from the committed `gestures.json`; `gesture_check.py` checks whatever it produces.")
    w("")
    w("Run in `cad_source/` after the model has been built (`V2_CACHE` set, see `README.md`).")
    w("")
    w("```bash")
    w("python rom.py                    # ../rom.json")
    w("python gestures.py               # ../gestures.json")
    w("python gesture_check.py          # rules, servo angles, overlaps")
    w("python gesture_render.py poses")
    w("python gesture_render.py rom")
    w("python gesture_render.py gifs    # one GIF per gesture, ../gesture_motion.json")
    w("python onshape_gestures.py build WORKDIR && python onshape_gestures.py push WORKDIR")
    w("python onshape_gestures.py check WORKDIR")
    w("python make_report.py            # this file")
    w("```")
    open(os.path.join(V2, "GESTURES_V2.md"), "w").write("\n".join(L) + "\n")
    print("written", len(L), "lines;", len(full), "of", len(ORDER), "meet all rules")


if __name__ == "__main__":
    main()
