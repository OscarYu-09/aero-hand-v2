# AERO-HAND V2: range of motion and gesture configurations

A kinematic study on the V2 CAD model. It is not a test of a built hand: no forces, springs, friction or grasp stability are modelled. All angles are in degrees.

## Result

* **10 of 12** configurations meet every posture rule that was checked; 2 do not (table in §4).
* **12 of 12** have no solid-to-solid overlap in the exact CAD test.
* Single finger, all joints together: index and pinky 0–88, middle and ring 0–87.
* Thumb: abduction 10–100, CMC flex 0–55 (only 0–37 at abd 10), MCP = IP up to 90 but as low as 42 when abduction and flex are both high.
* One design problem found: the thumb pull servo needs about 275° of travel for the full thumb range (§3).

![overview](renders/gesture_overview.png)

## 1. Sources and what each one decides

| source | used for |
|---|---|
| Feix et al. 2016, [The GRASP Taxonomy of Human Grasp Types](https://www.eng.yale.edu/grablab/pubs/Feix_THMS2016.pdf) | class name and number, power / intermediate / precision, opposition type, virtual fingers, thumb position |
| Llop-Harillo et al. 2019, [Anthropomorphic Hand Assessment Protocol](https://doi.org/10.1016/j.robot.2019.103259) (read from [KIT's open copy](https://publikationen.bibliothek.kit.edu/1000099552/47887013)) | the contact and angle rules used here as pass / fail checks, and the objects |
| Llop-Harillo et al. 2020, [Grasping ability and motion synergies in affordable tendon-driven prosthetic hands](https://doi.org/10.3389/fnbot.2020.00057) | which grasps such hands find hard and why; which fingers move together |
| Andrés-Esperanza et al. 2022, [Effect of the thumb orientation and actuation](https://pmc.ncbi.nlm.nih.gov/articles/PMC9775784/) | thumb design criteria |
| Calli et al. 2015, [YCB object set](https://arxiv.org/abs/1502.03143) | object dimensions |

## 2. Conventions

* 0 = fully extended, positive = flexion.
* Fingers: `MCP`, `PIP`, `DIP`. The coupling cord makes `DIP` = `PIP`. One servo per finger.
* Thumb: `CMC abd` (URDF angle, 10 = thumb in the palm plane, 100 = fully opposed), `CMC flex`, `MCP` = `IP` (coupling cord). Three servos.
* Finger servo rotation = 1.5·(12.4912·MCP + 16.3211·PIP) / 15.
* `thumb_flex` = 1.5·(2.5·abd + 12.4931·flex) / 12; `thumb_pull` = 1.5·(2.5·abd − 2.5·flex + 21.9372·MCP) / 12.5; `thumb_abd` = abd.
* `gestures.json` also holds each pose as the 16 `sdk_joint_positions` of the upstream SDK.

**One tendon per finger.** The servo sets only the total cord travel. In free motion the three joints bend together (the upstream SDK assumes equal angles; the real ratio depends on the springs). A pose with MCP ≠ PIP appears only when an object stops one segment, so such poses cannot be commanded in empty air.

## 3. Range of motion, one digit at a time

Every other digit stays fully extended (thumb at abd 10, flex 0). The maximum is the largest whole degree with no solid overlap. The minimum of every joint is 0, except `CMC abd` (10).

![min and max of each digit](renders/rom_min_max.png)

Animation, one joint group at a time: ![one digit at a time](renders/rom_one_finger.gif)

### Fingers

| finger | min | MCP alone, max | PIP = DIP alone, max | all three together, max | servo at that max | what stops the full curl |
|---|---|---|---|---|---|---|
| index | 0 | 88 | 89 | **88** | 253.5 | `index_medial` / `index_proximal_pad`; `index_medial` / `index_proximal` |
| middle | 0 | 88 | 90 | **87** | 250.7 | `middle_proximal` / `middle_finger_base`; `middle_distal` / `palm_pad` |
| ring | 0 | 88 | 89 | **87** | 250.7 | `ring_proximal_pad` / `ring_medial`; `ring_finger_base` / `ring_proximal` |
| pinky | 0 | 88 | 90 | **88** | 253.5 | `pinky_proximal` / `pinky_finger_base`; `pinky_distal` / `palm_pad` |

'Alone' rows are geometric limits of that joint; with one tendon the hand cannot drive them separately.

### Thumb (its three drives limit each other)

| joint | min | max |
|---|---|---|
| `CMC abd` (flex 0, MCP 0) | 10 | 100 |
| `CMC flex` (MCP 0) | 0 | 37 at abd 10, 55 at abd 40, 55 at abd 70, 55 at abd 100 |
| `MCP` = `IP` | 0 | depends on abd and flex, below |

Maximum `MCP` = `IP` for each `CMC abd` / `CMC flex` combination:

| abd | flex 0 | flex half of max | flex at max |
|---|---|---|---|
| 10 | 90 (flex 0) | 77 (flex 18) | 65 (flex 37) |
| 40 | 90 (flex 0) | 80 (flex 28) | 71 (flex 55) |
| 70 | 90 (flex 0) | 90 (flex 28) | 50 (flex 55) |
| 100 | 90 (flex 0) | 75 (flex 28) | 42 (flex 55) |

**Finding: `thumb_pull` runs out of travel.** Over the overlap-free thumb range the pull spool has to turn from -8.1 to 266.9, a span of 275. The DS3215-270 has 270, and the assembly manual starts it 10 inside an end stop. The extreme combinations (high abduction with MCP near 90) are therefore not all reachable. Either limit them in software, for example MCP ≤ 83 at abd 100, or enlarge the effective radius of `spool_pull` from 12.5 to at least 13.2 mm and re-run the CAD checks. The CAD has not been changed.

## 4. Gestures

| # | configuration | AHAP | Feix et al. class | object used | rules met |
|---|---|---|---|---|---|
| 1 | Full hand extension | - | not a grasp (reference pose) | none | ✅ 1/1 |
| 2 | Cylindrical grip | CG | #1 Large Diameter: power, palm opposition, VF2 = 2-5 | Master Chef can, dia 102 x 139 (T14) | ❌ 3/4 |
| 3 | Spherical grip | SG | #11 Power Sphere: power, palm opposition, VF2 = 2-5 | mini soccer ball, dia 140 assumed (T20) | ❌ 2/3 |
| 4 | Pulp pinch | PP | #9 Palmar Pinch: precision, pad opposition, VF2 = 2 | small marker, dia 10.5 (T08) | ✅ 4/4 |
| 5 | Tripod pinch | TP | #14 Tripod: precision, pad opposition, VF2 = 2-3 | golf ball, dia 42.7 (T21) | ✅ 3/3 |
| 6 | Lateral pinch | LP | #16 Lateral: intermediate, side opposition, VF2 = 2 | key, 2.2 thick (T25) | ✅ 2/2 |
| 7 | Hook grip | H | #15 Fixed Hook: power, palm opposition, VF2 = 2-5 | rope, dia 6.4 (T19) | ✅ 1/1 |
| 8 | Diagonal volar grip | DVG | #4 Adducted Thumb (closest class, mapping made here) | Phillips screwdriver, dia 23 (T06) | ✅ 4/4 |
| 9 | Extension grip | EG | #22 Parallel Extension: precision, pad opposition, VF2 = 2-5 | pudding box, 35 thick (T22) | ✅ 4/4 |
| 10 | Platform posture | P | not a grasp (non-prehensile, excluded by Feix) | plate, dia 258 x 24 (T18) | ✅ 2/2 |
| 11 | Index pointing | IP | not a grasp (AHAP non-grasping posture) | timer button (T09) | ✅ 2/2 |
| 12 | Tip-to-tip pinch | - (not an AHAP type) | #24 Tip Pinch: precision, pad opposition, VF2 = 2 | none (tips meet) | ✅ 1/1 |

### Joint angles (thumb `abd / flex / MCP=IP`, fingers `MCP / PIP=DIP`)

| configuration | thumb | index | middle | ring | pinky | finger joint split |
|---|---|---|---|---|---|---|
| Full hand extension | 10 / 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | free motion (MCP = PIP = DIP) |
| Cylindrical grip | 82 / 20 / 27 | 23 / 27 | 29 / 33 | 36 / 38 | 34 / 38 | needs the object (underactuated contact) |
| Spherical grip | 57 / 20 / 30 | 37 / 40 | 30 / 32 | 24 / 36 | 26 / 29 | needs the object (underactuated contact) |
| Pulp pinch | 30 / 54 / 3 | 54 / 54 | 45 / 45 | 45 / 45 | 45 / 45 | free motion (MCP = PIP = DIP) |
| Tripod pinch | 67 / 23 / 35 | 44 / 44 | 46 / 46 | 70 / 70 | 70 / 70 | free motion (MCP = PIP = DIP) |
| Lateral pinch | 42 / 31 / 30 | 61 / 61 | 75 / 75 | 75 / 75 | 75 / 75 | free motion (MCP = PIP = DIP) |
| Hook grip | 10 / 0 / 0 | 1 / 87 | 4 / 87 | 2 / 87 | 0 / 41 | needs the object (underactuated contact) |
| Diagonal volar grip | 40 / 52 / 1 | 79 / 64 | 72 / 69 | 75 / 74 | 80 / 75 | needs the object (underactuated contact) |
| Extension grip | 98 / 18 / 42 | 64 / 88 | 66 / 87 | 64 / 87 | 49 / 88 | needs the object (underactuated contact) |
| Platform posture | 10 / 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | free motion (MCP = PIP = DIP) |
| Index pointing | 72 / 22 / 56 | 0 / 0 | 87 / 87 | 87 / 87 | 88 / 88 | free motion (MCP = PIP = DIP) |
| Tip-to-tip pinch | 66 / 53 / 5 | 49 / 49 | 45 / 45 | 45 / 45 | 45 / 45 | free motion (MCP = PIP = DIP) |

### Servo rotation from the cord zero (`thumb_abd`: URDF angle)

| configuration | `thumb_abd` | `thumb_flex` | `thumb_pull` | `index` | `middle` | `ring` | `pinky` |
|---|---|---|---|---|---|---|---|
| Full hand extension | 10 | 3 | 3 | 0 | 0 | 0 | 0 |
| Cylindrical grip | 82 | 56 | 90 | 73 | 90 | 106 | 104 |
| Spherical grip | 57 | 50 | 90 | 112 | 90 | 89 | 79 |
| Pulp pinch | 30 | 93 | 2 | 156 | 130 | 130 | 130 |
| Tripod pinch | 67 | 57 | 106 | 126 | 131 | 202 | 202 |
| Lateral pinch | 42 | 61 | 81 | 175 | 216 | 216 | 216 |
| Hook grip | 10 | 3 | 3 | 143 | 147 | 144 | 67 |
| Diagonal volar grip | 40 | 94 | -1 | 203 | 203 | 214 | 222 |
| Extension grip | 98 | 59 | 135 | 224 | 225 | 222 | 205 |
| Platform posture | 10 | 3 | 3 | 0 | 0 | 0 | 0 |
| Index pointing | 72 | 57 | 161 | 0 | 251 | 251 | 254 |
| Tip-to-tip pinch | 66 | 103 | 16 | 142 | 130 | 130 | 130 |

## 5. Each configuration against its definition

### 1. Full hand extension

Reference pose, not a grasp: every joint at its extended end. It is the zero of all angles and cords.

* ✅ every phalanx lies in the palm plane (within 5 deg): largest 2.4 deg (pinky)
* ✅ no solid overlap

Thumb at abd 10, which puts it in the plane of the palm.

![Full hand extension](renders/gestures/01_full_extension.png)

### 2. Cylindrical grip

AHAP (CG): the thumb's main axis is more than 60° from the object's main axis, and the object touches the palmar sides of the thumb, of all phalanges of at least three long fingers, and the palm. Feix #1 Large Diameter: power grasp, palm opposition, thumb abducted.

* ✅ thumb main axis vs object axis > 60 deg: 86 deg
* ✅ palmar side of the thumb contacts: dist phalanx gap 0.0 mm
* ❌ all phalanges of at least 3 long fingers contact: index 1/3 (d); middle 1/3 (d); ring 2/3 (pd); pinky 3/3 (pmd)
* ✅ palm contacts: gap 0.2 mm
* ✅ no solid overlap
* deepest overlap of hand and virtual object: 0.4 mm

Coffee can (dia 102). **One rule fails:** only the pinky touches with all three phalanges; the segments of index, middle and ring that miss are 1–5 mm from the can. The smaller chips can (dia 75) met no more rules, and a second, larger search around this pose did not change which segments touch. Soft pads might close gaps this small; that is not modelled.

![Cylindrical grip](renders/gestures/02_cylindrical.png)

### 3. Spherical grip

AHAP (SG): the object touches the palmar sides of the thumb, of all phalanges of at least three long fingers, and the palm. Feix #11 Power Sphere: power grasp, palm opposition, thumb abducted.

* ✅ palmar side of the thumb contacts: dist phalanx gap 0.2 mm
* ❌ all phalanges of at least 3 long fingers contact: index 1/3 (d); middle 2/3 (pd); ring 2/3 (pd); pinky 3/3 (pmd)
* ✅ palm contacts: gap 1.1 mm
* ✅ no solid overlap
* deepest overlap of hand and virtual object: 0.59 mm

Mini soccer ball. **One rule fails:** only the pinky touches with all three phalanges; middle and ring touch with two, the index only with its distal one (gaps up to 12 mm). The softball (dia 96) met as many rules with worse contact and the apple (dia 75) fewer. A larger search around this pose did not change the result.

![Spherical grip](renders/gestures/03_spherical.png)

### 4. Pulp pinch

AHAP (PP): the object touches the palmar side of the thumb's distal phalanx and of one long finger's distal phalanx, and not the palm. Feix #9 Palmar Pinch: precision grasp, pad opposition.

* ✅ palmar side of the thumb distal phalanx contacts: dist phalanx gap 0.0 mm
* ✅ palmar side of one long-finger distal phalanx contacts: index, gap 0.0 mm
* ✅ no other long finger touches: nearest 37 mm
* ✅ no contact with the palm: nearest 24 mm
* ✅ no solid overlap
* deepest overlap of hand and virtual object: 0.45 mm

Marker (dia 10.5) held between the thumb and index pads. Middle, ring and pinky are parked at 45° to be out of the way; that value was chosen here, no source gives it.

![Pulp pinch](renders/gestures/04_pulp_pinch.png)

### 5. Tripod pinch

AHAP (TP): the object is touched by the radial side of the middle finger and by the palmar sides of the distal phalanges of thumb and index. Feix #14 Tripod: precision grasp, pad opposition.

* ✅ palmar side of the thumb distal phalanx contacts: dist phalanx gap 0.0 mm
* ✅ palmar side of the index distal phalanx contacts: gap 0.0 mm
* ✅ radial side of the middle finger contacts: gap 0.0 mm
* ✅ no solid overlap
* deepest overlap of hand and virtual object: 0.55 mm

Golf ball (dia 42.7). Ring and pinky are parked at 70° (chosen here).

![Tripod pinch](renders/gestures/05_tripod_pinch.png)

### 6. Lateral pinch

AHAP (LP): the object touches at least the palmar side of the thumb's distal phalanx and the radial side of the index. Feix #16 Lateral: intermediate grasp, side opposition, thumb adducted.

* ✅ palmar side of the thumb distal phalanx contacts: dist phalanx gap 0.0 mm
* ✅ radial side of the index finger contacts: gap 0.0 mm
* ✅ no solid overlap
* deepest overlap of hand and virtual object: 1.1 mm

Key modelled as a 43 × 23 × 2.2 plate. Middle, ring and pinky are parked at 75° (chosen here). The thumb abduction the search chose is a middle value, not a fully adducted thumb. The virtual key overlaps the modelled surfaces by about 1 mm, more than in the other grasps.

![Lateral pinch](renders/gestures/06_lateral_pinch.png)

### 7. Hook grip

AHAP (H): the object touches the palmar sides of at least three long fingers. Feix has #15 Fixed Hook, but excludes the gravity-dependent hook grip from the taxonomy.

* ✅ object contacts the palmar side of at least 3 long fingers: 4 fingers (index, middle, ring, pinky)
* ✅ no solid overlap
* deepest overlap of hand and virtual object: 0.49 mm

Rope (dia 6.4). MCP stays near 0° with PIP = DIP at 87°. With one tendon per finger this split forms only because the rope holds the proximal phalanges back; the hand cannot make this shape in empty air. The pinky wraps less: its MCP sits about 22 mm lower than the others, and the rope is straight.

![Hook grip](renders/gestures/07_hook.png)

### 8. Diagonal volar grip

AHAP (DVG): the plane of the thumb phalanges is within 30° of the object's symmetry plane, and the object touches the palmar sides of the thumb, the palm and at least three long fingers. Feix has no class with this name; #4 Adducted Thumb is the closest (a mapping made here).

* ✅ thumb-phalanx plane vs object symmetry plane < 30 deg: 22 deg
* ✅ palmar side of the thumb contacts: dist phalanx gap 0.0 mm
* ✅ palm contacts: gap 0.0 mm
* ✅ at least 3 long fingers contact: 4 fingers (index, middle, ring, pinky)
* ✅ no solid overlap
* deepest overlap of hand and virtual object: 0.53 mm

Screwdriver handle (dia 23) lying diagonally across the palm.

![Diagonal volar grip](renders/gestures/08_diagonal_volar.png)

### 9. Extension grip

AHAP (EG): the object touches the palmar sides of the distal and intermediate phalanges of at least three long fingers, and the thumb; the distal phalanx axes are within 30° of the object's side; for a box, thumb and fingers are on opposite large faces. Feix #22 Parallel Extension: precision grasp, pad opposition, thumb adducted.

* ✅ palmar side of the thumb contacts: dist phalanx gap 0.0 mm
* ✅ distal and intermediate phalanges of at least 3 long fingers contact: 3 fingers
* ✅ distal phalanx axes vs object side < 30 deg: largest 12 deg
* ✅ thumb and fingers on opposite large faces: thumb tip -19 mm from box mid-plane
* ℹ️ per finger: index med 0.8 / dist 0.2 mm, 2 deg; middle med 2.9 / dist 2.6 mm, 3 deg; ring med 0.6 / dist 0.2 mm, 0 deg; pinky med 0.4 / dist 0.0 mm, 12 deg
* ✅ no solid overlap
* deepest overlap of hand and virtual object: 0.52 mm

The AHAP rules are met, but the shape is **not the human one**. People keep PIP and DIP nearly straight here, with the thumb adducted; the pose found bends PIP = DIP to about 87° to lay the distal pads on the box, and abducts the thumb fully to reach the opposite face. Reference 3 names keeping the distal segments extended while the MCP flexes as the reason tendon-driven hands do badly at this grip.

![Extension grip](renders/gestures/09_extension.png)

### 10. Platform posture

AHAP (P): the object touches the palm, and every phalanx is within 30° of the palm. It is non-prehensile, so it is not in Feix's taxonomy.

* ✅ object contacts the palm: gap 0.0 mm
* ✅ angle between every phalanx and the palm < 30 deg: largest 2.4 deg (pinky)
* ✅ no solid overlap
* deepest overlap of hand and virtual object: 0.03 mm

Same joint angles as full extension. Plate (dia 258 × 24), shown with the palm up.

![Platform posture](renders/gestures/10_platform.png)

### 11. Index pointing

AHAP (IP): the palmar side or the tip of the index distal phalanx touches the object (a timer button). It is a non-grasping posture.

* ✅ palmar side or tip of the index distal phalanx contacts the object: gap 0.0 mm
* ✅ no other finger touches the button (extra check, not an AHAP rule): nearest 124 mm
* ✅ no solid overlap
* deepest overlap of hand and virtual object: 0.11 mm

Index fully extended, middle, ring and pinky at their full curl, thumb resting against the middle finger.

![Index pointing](renders/gestures/11_index_pointing.png)

### 12. Tip-to-tip pinch

Not one of AHAP's grasp types. Feix #24 Tip Pinch: precision grasp, pad opposition, thumb abducted. Checked here as: the tip of the thumb (its last 9 mm) meets the tip of the index.

* ✅ thumb tip meets index tip (Feix tip pinch): gap 0.4 mm
* ✅ no solid overlap

Middle, ring and pinky are parked at 45° (chosen here).

![Tip-to-tip pinch](renders/gestures/12_tip_to_tip.png)

## 6. What the papers say about this design

* **Thumb (reference 4).** Their advice is to drive thumb abduction separately from flexion. V2 has separate servos for both. The thumb pull cord still depends on both angles, so the software has to compensate for them.
* **Synergies (reference 3).** The long fingers moved largely together and the thumb separately, and one shared motor for middle, ring and little fingers was consistent with their data. V2 keeps one servo per finger. In the power grasps here each finger stops at its own angle (cylindrical grip: index MCP 23°, ring 36°), so a shared motor would need a differential to do the same.
* **Weak grasps (reference 3).** Extension grip, pulp pinch, spherical and cylindrical grip did worst in their tests; among the causes they name are distal segments that cannot stay extended, limited thumb opposition, a flat palm and low friction. On V2 the extension grip also needs bent distal joints, and the spherical and cylindrical grips are the two that fail a rule. Pulp pinch meets the rules here, but only kinematically.

## 7. Limits of this study

* Geometry only: no forces, springs, friction or grasp stability. AHAP also scores holding each object while the hand is turned 180°; that and the AHAP score itself need a built hand.
* 'Contact' means a gap of at most 1.5 mm. The virtual object may overlap the hand by about 1 mm, standing in for pad compression.
* Closing on an object takes the largest cord travel each finger reaches without entering it. Spring stiffness is ignored, so a real hand may settle into another MCP / PIP split.
* Objects are plain cylinders, spheres and boxes placed by an optimiser, not YCB meshes. The mini soccer ball diameter (140 mm) is assumed.
* The hand is 1.5 × the Aero Hand Open, larger than a typical human hand, while the objects keep their real size.
* There is no finger ab/adduction joint, so spread-finger shapes are not possible.
* The search is random-seeded and finite: a failed rule means no pose was found, not that none exists.
* These poses have not been uploaded to the Onshape document.

## 8. Reproduce

The search code was adjusted while the study ran, so a fresh run of `gestures.py` can land on somewhat different poses from the committed `gestures.json`; `gesture_check.py` checks whatever it produces.

Run in `cad_source/` after the model has been built (`V2_CACHE` set, see `README.md`).

```bash
python rom.py                    # ../rom.json
python gestures.py               # ../gestures.json
python gesture_check.py          # rules, servo angles, overlaps
python gesture_render.py poses
python gesture_render.py rom
python make_report.py            # this file
```
