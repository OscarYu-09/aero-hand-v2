"""AERO-HAND V2 global parameters. Units mm, deg. Frame = upstream STEP frame * SCALE.
X: lateral (+ toward thumb), Y: + dorsal / - palmar, Z: + toward finger tips."""
import numpy as np

SCALE = 1.5                     # uniform scale of upstream right hand

# ---- DS3215 nominal envelope (verify against purchased batch) --------------------
SV_L, SV_W, SV_H = 40.0, 20.0, 40.5   # case: length x width x height
TAB_L, TAB_T = 54.5, 2.8              # mounting tab overall length, thickness
TAB_Z = 27.5                          # tab underside above case bottom
HOLE_DX, HOLE_DW = 49.5, 10.0         # tab hole pitch (length, width), dia 4.5
SHAFT_OFF = 10.0                      # output shaft axis from one case end
BOSS_D, BOSS_H = 14.0, 1.5            # raised boss around output
SPL_D, SPL_H = 5.95, 4.5              # 25T spline tip diameter / length
CLR = 0.4                             # print clearance around servo case

# ---- spools (effective tendon radius, flange radius) -----------------------------
SPOOL = {                             # travel needed = upstream travel * SCALE
    "index": (15.0, 16.0), "middle": (15.0, 16.0), "ring": (15.0, 16.0), "pinky": (15.0, 16.0),
    "flex": (12.0, 13.5), "pull": (12.5, 14.0),
}
SPOOL_H = 8.0                         # spool thickness
GROOVE_ABOVE_CASE = 6.5               # tendon groove centre above case top face

WALL = 3.0                            # palm shell wall
