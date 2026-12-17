"""Antipodal grasp sampling on a partial point cloud.

A grasp is a TCP pose: origin midway between the pads, z = approach direction
(palm towards fingertips), y = closing axis, x = y cross z. This matches the
hand frame in robot.py.

For a sampled surface point p1 with outward normal n1, look along -n1 for a
point p2 whose normal opposes it; both contact normals must lie inside a
friction cone around the line p1-p2. Then try approach directions around the
closing axis, reject any that put the open hand (or its 10 cm straight-line
approach) through a cloud point or the table, and score what is left.
"""

from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from .perception import Cluster, PerceptionResult
from .robot import FINGER_MAX, PAD_HALF

MU = 0.5  # friction coefficient assumed by the planner (sim uses more)
CONE_COS = np.cos(np.arctan(MU))
MAX_WIDTH = 2 * FINGER_MAX - 0.010
MIN_WIDTH = 0.008
APPROACH_DIST = 0.10
MARGIN = 0.003
CLOSING_MIN_POINTS = 8
# Farthest a hand or approach-sweep point can be from the grasp centre.
COLLISION_RADIUS = 0.25

# Hand volumes in the TCP frame: (min corner, max corner).
STEM_Z = (-0.045, PAD_HALF[2])
PALM = (np.array([-0.030, -0.100, -0.1034]), np.array([0.030, 0.100, -0.0454]))


@dataclass
class Grasp:
    center: np.ndarray
    rot: np.ndarray  # columns x, y (closing), z (approach)
    width: float
    score: float
    cluster: int
    n_closing: int


def _finger_boxes(opening: float, sweep: float):
    """Finger volumes (left and right) in the TCP frame, swept back by `sweep`."""
    half = opening / 2
    x = np.array([-PAD_HALF[0], PAD_HALF[0]])
    z = np.array([STEM_Z[0] - sweep, STEM_Z[1]])
    left = (np.array([x[0], half, z[0]]), np.array([x[1], half + 0.017, z[1]]))
    right = (np.array([x[0], -half - 0.017, z[0]]), np.array([x[1], -half, z[1]]))
    return [left, right]


def _in_box(local, box, margin):
    lo, hi = box
    return np.all((local > lo - margin) & (local < hi + margin), axis=1)


def hand_collides(local_pts: np.ndarray, sweep: float = APPROACH_DIST) -> bool:
    boxes = _finger_boxes(2 * FINGER_MAX, sweep) + [
        (PALM[0] - np.array([0, 0, sweep]), PALM[1])
    ]
    return any(_in_box(local_pts, b, MARGIN).any() for b in boxes)


def hand_min_height(center, rot, plane) -> float:
    """Smallest height above the table plane of the open finger volumes."""
    lows = []
    for lo, hi in _finger_boxes(2 * FINGER_MAX, 0.0):
        corners = np.array(
            [[a, b, c] for a in (lo[0], hi[0]) for b in (lo[1], hi[1]) for c in (lo[2], hi[2])]
        )
        lows.append(((corners @ rot.T + center) @ plane[:3] + plane[3]).min())
    return min(lows)


def _rot_about(axis, angle):
    axis = axis / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def _antipodal_pairs(cl: Cluster, tree: cKDTree, rng, n_samples):
    pts, nrm = cl.points, cl.normals
    seeds = rng.choice(len(pts), size=min(n_samples, len(pts)), replace=False)
    out = []
    for i in seeds:
        p1, n1 = pts[i], nrm[i]
        d = -n1
        cand = np.asarray(tree.query_ball_point(p1, MAX_WIDTH))
        if len(cand) == 0:
            continue
        v = pts[cand] - p1
        t = v @ d
        radial = np.linalg.norm(v - np.outer(t, d), axis=1)
        ok = (t > MIN_WIDTH) & (radial < 0.004)
        if not ok.any():
            continue
        cand = cand[ok]
        line = pts[cand] - p1
        width = np.linalg.norm(line, axis=1)
        line /= width[:, None]
        c1 = -(line @ n1)
        c2 = np.einsum("ij,ij->i", nrm[cand], line)
        good = (c1 > CONE_COS) & (c2 > CONE_COS)
        if not good.any():
            continue
        j = np.argmax(np.where(good, c1 + c2, -np.inf))
        out.append((p1, pts[cand[j]], line[j], 0.5 * (c1[j] + c2[j])))
    return out


def prefer_closing(grasps: list[Grasp], yaw_deg: float, tolerance_deg: float = 10.0,
                   limit: int = 12) -> list[Grasp]:
    """Move grasps closing along one horizontal direction to the front.

    At most `limit` grasps within the tolerance come first, in score order;
    everything else follows in score order. The limit leaves the planner tries
    for other directions when the collision check rejects the preferred ones.
    The hand is symmetric, so a direction and its opposite are the same here.
    """
    want = np.array([np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))])
    min_cos = np.cos(np.radians(tolerance_deg))

    def matches(g):
        y = g.rot[:2, 1]
        return abs(y @ want) >= min_cos * np.linalg.norm(y)

    first = [i for i, g in enumerate(grasps) if matches(g)][:limit]
    return [grasps[i] for i in first] + [g for i, g in enumerate(grasps) if i not in set(first)]


def prefer_highest(grasps: list[Grasp], perc: PerceptionResult, limit: int = 12) -> list[Grasp]:
    """Move grasps on the highest segment to the front.

    The segment is the cluster whose top point is farthest above the table plane.
    At most `limit` of its grasps come first, in the order given; everything else
    follows in the order given. The limit leaves tries for other segments when the
    planner rejects these.
    """
    if not perc.clusters:
        return list(grasps)
    plane = perc.plane
    top = [float((c.points @ plane[:3] + plane[3]).max()) for c in perc.clusters]
    best = int(np.argmax(top))
    first = [i for i, g in enumerate(grasps) if g.cluster == best][:limit]
    chosen = set(first)
    return [grasps[i] for i in first] + [g for i, g in enumerate(grasps) if i not in chosen]


def sample_grasps(
    perc: PerceptionResult,
    rng: np.random.Generator,
    n_samples: int = 200,
    tilts_deg=(0, 20, -20, 40, -40, 60, -60),
    depths=(0.0, 0.01),
) -> list[Grasp]:
    full = perc.full.points
    full_tree = cKDTree(full)
    plane = perc.plane
    grasps = []
    for ci, cl in enumerate(perc.clusters):
        tree = cKDTree(cl.points)
        centroid = cl.centroid
        for p1, p2, y, align in _antipodal_pairs(cl, tree, rng, n_samples):
            width = np.linalg.norm(p2 - p1)
            mid = 0.5 * (p1 + p2)
            down = np.array([0.0, 0.0, -1.0])
            a0 = down - (down @ y) * y
            if np.linalg.norm(a0) < 0.3:  # closing axis near vertical
                continue
            a0 /= np.linalg.norm(a0)
            # Only cloud points this close can touch the hand or its approach.
            near = full[full_tree.query_ball_point(mid, COLLISION_RADIUS)]
            for tilt in tilts_deg:
                z = _rot_about(y, np.deg2rad(tilt)) @ a0
                if z[2] > -0.3:  # approach must come from above
                    continue
                x = np.cross(y, z)
                rot = np.column_stack([x, y, z])
                for depth in depths:
                    center = mid + depth * z
                    # Cheap tests first: table clearance, then the closing region.
                    if hand_min_height(center, rot, plane) < 0.004:
                        continue
                    cl_local = (cl.points - center) @ rot
                    closing = (
                        (np.abs(cl_local[:, 0]) < PAD_HALF[0])
                        & (np.abs(cl_local[:, 1]) < FINGER_MAX)
                        & (np.abs(cl_local[:, 2]) < PAD_HALF[2])
                    )
                    n_close = int(closing.sum())
                    if n_close < CLOSING_MIN_POINTS:
                        continue
                    if hand_collides((near - center) @ rot):
                        continue
                    off = np.linalg.norm((center - centroid)[:2])
                    score = (
                        0.35 * min(n_close / 40.0, 1.0)
                        + 0.25 * align
                        + 0.30 * (-z[2])
                        - 2.0 * off
                    )
                    grasps.append(Grasp(center, rot, width, score, ci, n_close))
    grasps.sort(key=lambda g: -g.score)
    return grasps
