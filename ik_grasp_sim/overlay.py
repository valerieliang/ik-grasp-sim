"""Decorative geometry showing what the planner saw: the point cloud, candidate
grasps and the chosen grasp. Shared by the live viewer and the GIF recorder.

An overlay is a list of specs:
  ("geom", type, size, pos, mat, rgba)
  ("connector", from, to, width, rgba)
"""

from dataclasses import dataclass, field

import mujoco
import numpy as np

from .grasp import APPROACH_DIST
from .robot import FINGER_MAX, PAD_HALF

CLUSTER_COLOURS = [
    (0.10, 0.60, 1.00), (1.00, 0.45, 0.10), (0.60, 0.25, 0.95), (0.95, 0.20, 0.45),
    (0.10, 0.85, 0.75), (0.95, 0.85, 0.10), (0.55, 0.85, 0.20), (0.85, 0.55, 0.85),
]
POINTS_PER_CLUSTER = 250
TABLE_POINTS = 300
TOP_GRASPS = 15
_EYE = np.eye(3).ravel()


@dataclass
class Overlay:
    cloud: list = field(default_factory=list)
    grasps: list = field(default_factory=list)


def build_overlay(perc, grasps, chosen, dot_radius=0.0025) -> Overlay:
    rng = np.random.default_rng(0)
    dot = np.array([dot_radius, 0, 0])
    sphere = mujoco.mjtGeom.mjGEOM_SPHERE
    cloud = []
    for k, cl in enumerate(perc.clusters):
        rgba = np.array([*CLUSTER_COLOURS[k % len(CLUSTER_COLOURS)], 1.0], np.float32)
        idx = rng.choice(len(cl.points), min(POINTS_PER_CLUSTER, len(cl.points)), replace=False)
        cloud += [("geom", sphere, dot, p, _EYE, rgba) for p in cl.points[idx]]
    # A sprinkle of table points for context.
    full = perc.full.points
    h = full @ perc.plane[:3] + perc.plane[3]
    table = full[np.abs(h) < 0.006]
    if len(table):
        idx = rng.choice(len(table), min(TABLE_POINTS, len(table)), replace=False)
        grey = np.array([0.5, 0.5, 0.5, 0.6], np.float32)
        cloud += [("geom", sphere, dot * 0.8, p, _EYE, grey) for p in table[idx]]

    out = []
    yellow = np.array([1.0, 0.85, 0.1, 0.7], np.float32)
    for g in grasps[:TOP_GRASPS]:
        out.append(("connector", g.center - 0.06 * g.rot[:, 2], g.center, 0.0015, yellow))
    if chosen is not None:
        green = np.array([0.1, 0.9, 0.3, 0.55], np.float32)
        for side in (1, -1):
            pos = chosen.center + chosen.rot[:, 1] * side * (FINGER_MAX + PAD_HALF[1])
            out.append(("geom", mujoco.mjtGeom.mjGEOM_BOX, PAD_HALF.copy(), pos, chosen.rot.ravel(), green))
        pre = chosen.center - APPROACH_DIST * chosen.rot[:, 2]
        out.append(("connector", pre, chosen.center, 0.003, green))
    return Overlay(cloud, out)


def draw(scn: mujoco.MjvScene, specs, start: int | None = None) -> int:
    """Append specs to scn after its first `start` geoms; returns the new ngeom."""
    n = scn.ngeom if start is None else start
    for s in specs:
        if n >= scn.maxgeom:
            break
        g = scn.geoms[n]
        if s[0] == "connector":
            _, a, b, width, rgba = s
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), _EYE, rgba)
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, width, a, b)
        else:
            mujoco.mjv_initGeom(g, *s[1:])
        n += 1
    scn.ngeom = n
    return n
