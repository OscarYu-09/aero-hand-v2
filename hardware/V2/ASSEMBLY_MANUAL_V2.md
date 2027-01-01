# AERO-HAND V2 — Assembly Manual (right hand, 7 × DS3215)

Derived from the Aero Hand Open (Gen1) work instruction by Chestnut Robotics (formerly TetherIA),
licence CC BY-NC-SA 4.0. This derivative is shared under the same licence, non-commercial use only.

> **Status: CAD-verified, never physically built.** Lengths, fits and tensions below come from the CAD
> model. Treat the first build as a prototype: print the fit coupon first and dry-fit every step.

Related files: [`BOM_V2.csv`](BOM_V2.csv), [`PRINT_PLATE_GUIDE.md`](PRINT_PLATE_GUIDE.md),
[`TOOL_ACCESS.md`](TOOL_ACCESS.md), [`renders/`](renders/) ([animation](renders/V2_kinematics.gif)), [`step/AERO_HAND_V2.step`](step/AERO_HAND_V2.step).

---

## 0. Before you start

### 0.1 Check the servos
* All 7 servos must be the **270° version** of DS3215. A 180° servo cannot pull enough tendon.
* Measure one with calipers. The CAD assumes case 40.0 × 20.0 × 40.5 mm, tab length 54.5 mm,
  tab underside 27.5 mm above the case bottom, hole pitch 49.5 × 10.0 mm, 25T spline Ø5.95 × 4.5 mm,
  shaft 10 mm from one end of the case. Clones differ by up to 0.5 mm; 0.4 mm per side is built in.
* Label them **0–6**. Same order as upstream, so upstream firmware IDs can be reused (check before use):

| ID | function | CAD name | spool |
|---|---|---|---|
| 0 | thumb abduction (linkage) | `DS3215_abd` | `thumb_abd_lever` |
| 1 | thumb CMC flex | `DS3215_flex` | `spool_flex` |
| 2 | thumb MCP + IP pull | `DS3215_pull` | `spool_pull` |
| 3 | index | `DS3215_index` | `spool_index` |
| 4 | middle | `DS3215_middle` | `spool_middle` |
| 5 | ring | `DS3215_ring` | `spool_ring` |
| 6 | pinky | `DS3215_pinky` | `spool_pinky` |

### 0.2 Print
1. Print `stl_coupon/fit_coupon.stl` first. Rows: 1.5 mm pin, 3 mm pin, 683ZZ outer ring, M3 insert,
   M4 insert. Columns: nominal −0.1 / nominal / +0.1 mm. If the middle column does not fit, change
   `PIN_CLR_R` / `BEARING_CLR_R` in `cad_source/params.py` (or the slicer's XY compensation).
2. Print the plates in `print/` as listed in `PRINT_PLATE_GUIDE.md`.
3. Structural parts: PETG (or PA-CF). PLA works for a display build. Pads: TPU 95A or cast silicone.
4. Remove supports, run a drill through every pin hole by hand (1.5 mm and 3 mm), and run a 1.5 mm
   drill through the cord holes of the phalanges and `thumb_metacarpal` (the upstream "drill out" step,
   scaled ×1.5). Deburr every cord exit so that no sharp edge touches a tendon.

### 0.3 Tools and consumables
Hex keys 2.5 mm and 3 mm (at least 40 mm straight reach), soldering iron with an M3 / M4 insert tip,
1.5 mm and 3 mm drill bits, flush cutter, needle-nose pliers, threading wire, ruler, marker,
thin CA glue, medium thread locker (metal-to-metal only), servo tester.

---

## 1. Heat-set inserts

Set all inserts **before** anything is assembled. Press straight, stop when flush.

| qty | insert | where |
|---|---|---|
| 28 | M4 × 6 | servo tab seats: `chassis_finger_plate`, `chassis_thumb_sled` |
| 7 | M4 × 6 | bosses of `chassis_finger_plate` / `chassis_thumb_sled` that receive screws from the dorsal shell |
| 6 | M4 × 6 | `palm_front_shell` (shell-to-shell screws) |
| 20 | M3, OD 4.6 × 4 | finger base screws, MCP spring screws, coupling-cord pinch screws |

* One M3 screw (`screw_M3_selftap_3`, rear shell) has too little material for an insert: it self-taps.
* The five pinch screws (one per distal phalanx) clamp a cord under the screw head. Seat those inserts
  0.3 mm **below** the surface so the cord is clamped on plastic, not cut on the brass rim.

## 2. Bearings and pins

The 28 × 683ZZ (3 × 7 × 3) bearings are **free-running cord pulleys**: they sit on a 3 mm dowel with
their outer ring exposed. No outer ring is pressed into plastic. Check each one spins after assembly.

| location | bearings | axle |
|---|---|---|
| each `*_finger_base` | 1 | 3 × 14 |
| each `*_proximal` | 3 | 3 × 14 |
| `thumb_cmc_base` | 6 | 3 × 14 and the 3 × 45 CMC pin |
| `thumb_metacarpal` | 1 | 3 × 30 |
| palm idlers: one behind each finger (4) + thumb pull (1) | 5 | 3 × 10 |

The dowel bores have +0.15 mm radial clearance. After checking that a joint moves freely, lock each
pin with a very small drop of thin CA at **one end only**, keeping glue away from bearings and joints.

## 3. Fingers (×4)

1. Put 1 bearing in the finger base and 3 in the proximal, each on a 3 × 14 pin.
2. Tie an Ashley stopper knot in a coupling cord (cut 250 mm), route it from the hole at the end of the
   proximal as in the upstream guide (p. 14) and seat the knot.
3. Hook the distal / medial return spring between proximal and medial on two 1.5 × 14 pins; fit the
   MCP spring pin (third 1.5 × 14) at the base of the proximal.
4. Join proximal – medial with a 3 × 20 pin. Thread the coupling cord through the lower medial hole,
   under the bar of the distal, one full wrap around the bar.
5. Join medial – distal with a 3 × 20 pin. Start the M3 pinch screw, pull the cord taut while flexing
   the finger, tighten. The DIP and PIP angles must stay equal over the whole stroke.
6. Join `*_finger_base`, `*_mcp_knuckle` and proximal with the third 3 × 20 pin.

## 4. Thumb

1. Bearings into `thumb_cmc_base` and `thumb_metacarpal` on their pins (table in §2).
2. Proximal + distal: spring on 1.5 mm pins, joint pins 3 × 30.
3. Metacarpal ↔ proximal (3 × 30) and metacarpal ↔ CMC base (3 × 30) with the CMC / MCP spring.
4. Thumb coupling cord exactly as a finger coupling cord; secure with its M3 pinch screw.

## 5. Thumb sled (bench)

The two chassis are built up **separately** and only meet inside the dorsal shell. This order is what
keeps every screw reachable with a straight hex key (`TOOL_ACCESS.md`).

1. Power each servo from a tester and drive it to the start position before mounting:
   * IDs 1 and 3–6: 10° inside one end stop, on the side from which the cord will be wound in.
   * ID 2 (thumb pull): the same, but **11°** inside (it uses the most travel, §10).
   * ID 0: centre (135°).
2. IDs 1, 2, 0 into `chassis_thumb_sled`, 4 × M4 × 10 each. Route the leads of 1 and 2 behind the
   other servos (wiring is outside the scope of this revision).
3. Knot the cords into `spool_flex` and `spool_pull` (§7), press the spools on, start the M3 × 8.
4. Press `thumb_abd_lever` onto servo 0, lever pointing as in the model (thumb abduction at URDF 55°).
   Fit its M3 × 8. Pin the thumb-pull palm idler (683ZZ, 3 × 10) into the clevis of the sled.

## 6. Finger plate (bench)

1. IDs 3–6 into `chassis_finger_plate`, output shafts toward the palm. 4 × M4 × 10 each.
2. Knot the cords into the four finger spools, press them on, start the M3 × 8.

## 7. Cords and spools

Braided UHMWPE / Vectran, 0.8 mm. "Mark" = distance along the cord **from where it leaves the spool**
to the point where the far-end stopper knot must sit. The values are CAD path lengths (palm path +
phalanx path), so knot at the mark and then trim; do not cut to the mark.

| cord | servo | cut length (from spool knot) | mark from spool exit |
|---|---|---|---|
| index pull | 3 | 370 mm | 219 mm |
| middle pull | 4 | 390 mm | 238 mm |
| ring pull | 5 | 365 mm | 215 mm |
| pinky pull | 6 | 370 mm | 220 mm |
| thumb CMC flex | 1 | 270 mm | 116 mm |
| thumb pull | 2 | 420 mm | 265 mm |
| coupling (4 fingers + thumb) | – | 250 mm each | – |

Pass the cord through the anchor hole of the spool, tie the stopper knot, seat it in the knot pocket,
and wrap toward the tangent shown in `renders/V2_tendon_routing_front.png`. Do not tighten the M3 × 8 fully yet.

## 8. Into the dorsal shell, then string

1. **Palm idlers first:** from the outer palm face of `palm_front_shell`, drop a 683ZZ and a 3 × 10
   pin into each of the four U-slots, press the pin to the bottom and fix both ends with a small drop
   of CA (essential on the pinky: the cord pulls that pin toward the open side).
2. Connect `thumb_abd_link` between lever and `thumb_cmc_base` (3 × 10 at the lever, 3 × 14 at the thumb).
3. Lay both chassis into `palm_rear_shell` (dorsal). Insert the 3 × 45 CMC pin from the lower end.
4. From the back of the hand: 4 × M4 × 12 into the finger plate; into the sled 2 × M4 × 8 and
   1 × M4 × 10 (`screw_M4x10_sled_3` in the STEP).
5. Seat the four finger bases; 12 × M3 countersunk. Modelled length is 15 mm: M3 × 14 or × 16,
   test-fit one first.
6. Hook the four MCP springs, fix with M3 pan-head screws. Do not clamp the spring loop flat.
7. String, in this order (later cords block access to earlier ones):
   * **Thumb CMC flex:** spool 1 → CMC idler → palm-side hole of `thumb_metacarpal`. Knot at the mark.
   * **Thumb pull:** spool 2 → sled idler → CMC idler (through the slot in `thumb_cmc_base`) → around
     the CMC base bearing → top hole of the thumb proximal → distal. Knot at the mark.
   * **Index, middle, ring, pinky pull:** spool → (palm idler, once the palm is closed) → hole of the
     finger base → between the two bearings of the proximal → along the medial → distal tip. Lay the
     free end toward the finger first and lead it under the idler as you close the palm.

## 9. Close the palm

1. Fit `palm_front_shell`, guiding each finger cord over its idler (palm side of the cord).
2. 6 × M4 × 20 from the back.
3. Pull each finger cord to check it runs on its bearing, then tie the stopper knot at the mark.
4. Press or glue the palm pad and finger pads. The four idler slots stay visible on the palm face
   just above the palm pad; the CA glue from §8.1 is what holds those pins.

## 10. Pre-tensioning and zeroing

For each of IDs 1–6, with the hand unpowered and the joint fully open (for the thumb cords, IDs 1 and 2,
also hold the thumb at abduction URDF 10°: both cords change length with abduction):

1. Lift the spool off the spline, rotate it until the cord has no slack (the return spring just starts
   to resist), and seat it on the nearest tooth (25T = 14.4° per tooth).
2. Tighten the M3 × 8 with thread locker.
3. The remaining slack (up to one tooth ≈ 3.8 mm of cord) is taken out in software: move the servo
   toward "closed" until the fingertip just starts to move and store that angle as zero.
4. Do **not** pre-load: a taut-at-rest cord makes the servo hold against the spring continuously and
   overheat.
5. Software limits: finger MCP / PIP / DIP ≤ 88° for index and pinky and ≤ 87° for middle and ring
   with one finger moving (in a full fist keep middle and ring at MCP ≤ 85°, DIP ≤ 75° when the tip
   would reach the palm pad); thumb abduction **URDF 10°–100°** (−45°…+45° from the model pose). Do
   not command abduction below URDF 10°: the thumb metacarpal reaches the flex servo there. Thumb CMC
   flex ≤ 37° at abduction 10°, and the thumb MCP / IP limit falls to 42° when abduction and flex are
   both high (table in `GESTURES_V2.md` §3). With the zeros of §10
   the full thumb range uses about −10° … +244° of `thumb_pull`, inside the servo travel. The margin is
   small: if your servo reaches less than 270°, limit the thumb MCP / IP at high abduction in software.

## 11. Final checks

* Each finger opens fully under its spring with the servo released.
* No cord leaves a bearing anywhere in the stroke.
* Spools turn without rubbing (design gap ≥ 1.5 mm).
* Retension after about 200 open / close cycles (new braided cord beds in).
* The palm idlers turn the finger cords in the dorsal–palmar plane only. The sideways bend of up to
  about 16° is taken by the wall of the bearing pocket; check there for wear.

## Service

`TOOL_ACCESS.md` lists, for every screw, what has to come off first. No screw needs a finger taken off.

* **Finger spools (IDs 3–6):** remove the palm pad and the palmar shell; re-tensioning is quick.
* **Thumb spools (IDs 1, 2):** their screws are covered once both chassis are in the shell. Re-seating
  `spool_flex` means lifting out the finger plate; `spool_pull` means opening the dorsal shell. Get the
  thumb cords tensioned on the bench and take up later slack in the servo zero.
