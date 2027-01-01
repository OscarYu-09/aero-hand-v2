# AERO-HAND V2 CAD pipeline (CadQuery)

Run from this folder. `V2_CACHE` is a scratch directory for intermediate BREP files.

| order | command | what it does |
|---|---|---|
| 1 | `V2_SKIP_FDM=1 python build.py` | scales the upstream STEP ×1.5, places the 7 servos, builds chassis, shells, linkage and cord routing; writes `$V2_CACHE/pre_fdm` |
| 2 | `python strut_search.py` | finds struts that join loose chassis pieces (`struts.json`) |
| 3 | `python fdm.py` | print compensation: pin bores, heat-set insert pockets, struts; writes `$V2_CACHE/v2parts` |
| 4 | `python relief.py post` | abduction-link clearance, cord channels, idler insertion slots, pad pockets |
| 5 | `python audit.py rest rest.json` | solid overlap audit (also `open`, `half`, `fist`, `abd45`) |
| 6 | `python relief.py rest.json` | relieves screw overlaps the audit reports, then repeat step 5 |
| 7 | `python clearance.py clearance.json` | ≥ 1.5 mm clearance of spools, linkage, cords, servos |
| 8 | `python tool_access.py ../TOOL_ACCESS.md` | straight hex-key path to every screw |
| 9 | `python export.py` | assembly STEP, STLs, `BOM_V2.csv` |
| 10 | `python print_plates.py` | P1S and A1 mini plates, `PRINT_PLATE_GUIDE.md` (needs `prusa-slicer`) |
| 11 | `python render_views.py ../renders` | inspection renders |
| 12 | `python animate.py ../renders/V2_kinematics.gif` | open ↔ fist animation |
| 13 | `python rom.py` | range of motion, one digit at a time (`rom.json`, exact solid test) |
| 14 | `python gestures.py` | solves the 12 gesture configurations (`gestures.json`, about 1–2 h on 4 cores; `handmodel.py` is the contact model) |
| 15 | `python gesture_check.py` | AHAP posture rules, servo angles, solid overlaps |
| 16 | `python gesture_render.py poses` then `... rom` | gesture renders, range-of-motion image and GIF |
| 17 | `python gesture_render.py gifs` | one GIF per gesture; motion paths and their overlap check (`../gesture_motion.json`) |
| 18 | `python make_report.py` | `../GESTURES_V2.md` (text notes in `gesture_notes.json`) |
| 19 | `python onshape_gestures.py build DIR`, `push DIR`, `check DIR` | the 12 gestures as Onshape configurations (`pose_hand.fs`) |

`coupon.py` writes the fit-test coupon. Full run is roughly an hour, mostly steps 1, 3 and 5.

Source geometry: `hardware/` of this repository (Aero Hand Open, CC BY-NC-SA 4.0), see `../ATTRIBUTION.md`.
