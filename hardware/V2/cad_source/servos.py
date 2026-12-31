"""Servo poses shared by the builder and the layout optimizer."""
import numpy as np
import cadquery as cq
from params import *
from common import layout, V

FINGERS = ("index", "middle", "ring", "pinky")
SERVOS = FINGERS + ("flex", "pull", "abd")
ABD_AXIS_UP = np.array([-0.342, 0.0, 0.9397]); ABD_AXIS_UP /= np.linalg.norm(ABD_AXIS_UP)


def rotation(name):
    """columns = world images of the servo local X, Y (case long axis), Z (output shaft)"""
    if name in FINGERS:                       # output -> palmar (-Y), case long axis -> +Z
        return np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])
    if name in ("flex", "pull"):              # output up, long axis along -X
        return np.array([[0, -1.0, 0], [1.0, 0, 0], [0, 0, 1.0]])
    ez = -ABD_AXIS_UP                          # abduction: output down, parallel to the CMC axis
    ex = np.cross([0, 1.0, 0], ez); ex /= np.linalg.norm(ex)
    ey = np.cross(ez, ex)
    Rz = np.array([[0, 1.0, 0], [-1.0, 0, 0], [0, 0, 1.0]])      # yaw -90
    return np.column_stack([ex, ey, ez]) @ Rz


def pose(name):
    """(R, origin) ; origin = case top face at the shaft axis"""
    return rotation(name), np.array(layout()[name], float)


def to_world(name, p_local):
    R, o = pose(name)
    return o + R @ np.asarray(p_local, float)


def to_local(name, p_world):
    R, o = pose(name)
    return R.T @ (np.asarray(p_world, float) - o)


def place(shape, name):
    R, o = pose(name)
    pl = cq.Plane(origin=V(*o), xDir=V(*R[:, 0]), normal=V(*R[:, 2]))
    return shape.transformShape(pl.rG)
