"""Collision-checked free-space motion for the arm (milestone 3).

The planner sees only what the robot sees: the fused point cloud and the table
plane, never the simulator's object geometry. Each arm link is replaced by a
set of spheres, and a configuration is free when every sphere is farther from
every cloud point than its radius plus a margin. Because the cloud is a partial
view, the margin has to cover surfaces nobody saw.

  ArmCollisionChecker  sphere model of the arm, forward kinematics from MuJoCo
  rrt / rrt_connect    sampling-based planners written from scratch
  shortcut             random shortcut smoothing
  plan_ompl            optional OMPL RRTConnect on the same collision checker
                       (OMPL's Python bindings are not on PyPI for every
                       platform; this is skipped when they are missing)
"""

import time
from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.spatial import cKDTree

from .robot import JOINT_LOWER, JOINT_UPPER
from .scene import Scene

EDGE_RES = 0.06  # radians between collision checks along an edge (max-norm)
FREE_MARGIN = 0.015  # clearance for free-space motion, covers unseen surfaces
APPROACH_MARGIN = 0.004  # tighter clearance for the final approach and lift
TABLE_MARGIN = 0.010


def _sphere_model(model: mujoco.MjModel, geom_ids) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Spheres covering each geom: (owner geom row, local centre, radius)."""
    owner, centres, radii = [], [], []
    for row, g in enumerate(geom_ids):
        size = model.geom_size[g]
        kind = model.geom_type[g]
        if kind in (mujoco.mjtGeom.mjGEOM_CAPSULE, mujoco.mjtGeom.mjGEOM_CYLINDER):
            r, hl = size[0], size[1]
            n = max(1, int(np.ceil(hl / r)))  # spheres every ~r, so neighbours overlap
            zs = np.linspace(-hl, hl, 2 * n + 1) if hl > 1e-6 else [0.0]
            for z in zs:
                owner.append(row), centres.append([0, 0, z]), radii.append(r)
        elif kind == mujoco.mjtGeom.mjGEOM_BOX:
            cap = 0.006 if size.max() < 0.02 else 0.02
            cells = np.maximum(1, np.ceil(size / cap)).astype(int)
            half = size / cells
            r = float(np.linalg.norm(half))
            axes = [(np.arange(c) + 0.5) * 2 * h - s for c, h, s in zip(cells, half, size)]
            for x in axes[0]:
                for y in axes[1]:
                    for z in axes[2]:
                        owner.append(row), centres.append([x, y, z]), radii.append(r)
        else:  # sphere or anything else: bounding sphere
            owner.append(row), centres.append([0, 0, 0]), radii.append(float(size.max()))
    return np.array(owner), np.array(centres, float), np.array(radii, float)


@dataclass
class PlanStats:
    ok: bool = False
    time: float = 0.0
    iterations: int = 0
    checks: int = 0  # configurations tested
    nodes: int = 0
    length: float = float("nan")  # joint-space path length (L2, radians)
    raw_length: float = float("nan")  # before shortcutting
    method: str = ""


class ArmCollisionChecker:
    """Arm versus point cloud (and optionally the table plane)."""

    def __init__(self, scene: Scene, obstacles: np.ndarray, margin=FREE_MARGIN, table_margin: float | None = TABLE_MARGIN):
        self.model = scene.model
        self.data = mujoco.MjData(scene.model)
        self.data.qpos[:] = scene.data.qpos
        self.qadr = scene.arm_qpos_adr
        self.geoms = np.array(sorted(g for g in scene.robot_geom_ids if scene.model.geom_contype[g] != 0))
        self.owner, self.local, self.radius = _sphere_model(scene.model, self.geoms)
        self.tree = cKDTree(obstacles) if len(obstacles) else None
        self.margin = margin
        self.table_margin = table_margin
        self.n_checks = 0

    def with_obstacles(self, obstacles: np.ndarray, margin: float, table_margin: float | None) -> "ArmCollisionChecker":
        other = object.__new__(ArmCollisionChecker)
        other.__dict__.update(self.__dict__)
        other.tree = cKDTree(obstacles) if len(obstacles) else None
        other.margin, other.table_margin, other.n_checks = margin, table_margin, 0
        return other

    def sphere_centres(self, q) -> np.ndarray:
        self.data.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.model, self.data)
        pos = self.data.geom_xpos[self.geoms]
        mat = self.data.geom_xmat[self.geoms].reshape(-1, 3, 3)
        return pos[self.owner] + np.einsum("nij,nj->ni", mat[self.owner], self.local)

    def free(self, q) -> bool:
        self.n_checks += 1
        if np.any(q < JOINT_LOWER) or np.any(q > JOINT_UPPER):
            return False
        c = self.sphere_centres(q)
        if self.table_margin is not None and np.any(c[:, 2] - self.radius < self.table_margin):
            return False
        if self.tree is not None:
            d, _ = self.tree.query(c, distance_upper_bound=float(self.radius.max() + self.margin))
            if np.any(d < self.radius + self.margin):
                return False
        return True

    def edge_free(self, a, b, res=EDGE_RES) -> bool:
        n = max(1, int(np.ceil(np.abs(b - a).max() / res)))
        for s in np.linspace(0, 1, n + 1)[1:]:
            if not self.free(a + s * (b - a)):
                return False
        return True

    def path_free(self, path, res=EDGE_RES) -> bool:
        return all(self.edge_free(path[i], path[i + 1], res) for i in range(len(path) - 1)) and self.free(path[0])


def path_length(path) -> float:
    return float(sum(np.linalg.norm(path[i + 1] - path[i]) for i in range(len(path) - 1)))


def _steer(a, b, step):
    d = np.linalg.norm(b - a)
    return b if d <= step else a + (b - a) * (step / d)


class _Tree:
    def __init__(self, root):
        self.q = [root]
        self.parent = [-1]

    def nearest(self, x):
        return int(np.argmin(np.linalg.norm(np.asarray(self.q) - x, axis=1)))

    def add(self, q, parent):
        self.q.append(q)
        self.parent.append(parent)
        return len(self.q) - 1

    def branch(self, i):
        out = []
        while i >= 0:
            out.append(self.q[i])
            i = self.parent[i]
        return out[::-1]


def _sample(rng):
    return rng.uniform(JOINT_LOWER + 0.02, JOINT_UPPER - 0.02)


def rrt_connect(start, goal, checker: ArmCollisionChecker, rng, max_time=4.0, step=0.35, connect=True, goal_bias=0.1):
    """RRT-Connect (Kuffner and LaValle 2000); with connect=False, a plain
    single-tree RRT toward a goal-biased sample. Returns (path or None, stats)."""
    t0 = time.perf_counter()
    stats = PlanStats(method="rrt_connect" if connect else "rrt")
    c0 = checker.n_checks
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    if not checker.free(start) or not checker.free(goal):
        stats.time = time.perf_counter() - t0
        stats.checks = checker.n_checks - c0
        return None, stats
    if checker.edge_free(start, goal):
        path = [start, goal]
        stats.ok, stats.nodes = True, 2
        stats.length = stats.raw_length = path_length(path)
        stats.time, stats.checks = time.perf_counter() - t0, checker.n_checks - c0
        return path, stats

    ta, tb = _Tree(start), _Tree(goal)
    swapped = False
    path = None
    while time.perf_counter() - t0 < max_time:
        stats.iterations += 1
        target = goal if (not connect and rng.random() < goal_bias) else _sample(rng)
        i = ta.nearest(target)
        new = _steer(ta.q[i], target, step)
        if not checker.edge_free(ta.q[i], new):
            if connect:
                ta, tb, swapped = tb, ta, not swapped
            continue
        ia = ta.add(new, i)
        if connect:
            # Greedily extend the other tree toward the new node.
            j = tb.nearest(new)
            reached = False
            while True:
                nxt = _steer(tb.q[j], new, step)
                if not checker.edge_free(tb.q[j], nxt):
                    break
                j = tb.add(nxt, j)
                if np.allclose(nxt, new):
                    reached = True
                    break
            if reached:
                a_branch, b_branch = ta.branch(ia), tb.branch(j)
                path = a_branch + b_branch[::-1][1:]
                if swapped:
                    path = path[::-1]
                break
            ta, tb, swapped = tb, ta, not swapped
        elif np.linalg.norm(new - goal) < 1e-9 or (np.linalg.norm(new - goal) <= step and checker.edge_free(new, goal)):
            path = ta.branch(ia) + ([goal] if np.linalg.norm(new - goal) > 1e-9 else [])
            break
    stats.time = time.perf_counter() - t0
    stats.checks = checker.n_checks - c0
    stats.nodes = len(ta.q) + len(tb.q)
    if path is None:
        return None, stats
    stats.ok = True
    stats.raw_length = path_length(path)
    return path, stats


def shortcut(path, checker: ArmCollisionChecker, rng, iters=120):
    """Random shortcut smoothing: replace stretches with straight, collision-free edges."""
    path = [np.asarray(p) for p in path]
    for _ in range(iters):
        if len(path) < 3:
            break
        i, j = sorted(rng.choice(len(path), 2, replace=False))
        if j - i < 2:
            continue
        if checker.edge_free(path[i], path[j]):
            path = path[: i + 1] + path[j:]
    return path


def plan_motion(start, goal, checker, rng, method="rrt_connect", max_time=4.0, smooth=True):
    """Collision-free joint path from start to goal, or (None, stats)."""
    if method == "ompl":
        path, stats = plan_ompl(start, goal, checker, max_time)
    else:
        path, stats = rrt_connect(start, goal, checker, rng, max_time=max_time, connect=(method == "rrt_connect"))
    if path is not None and smooth:
        path = shortcut(path, checker, rng)
        stats.length = path_length(path)
    return path, stats


def ompl_available() -> bool:
    try:
        import ompl.base  # noqa: F401
        import ompl.geometric  # noqa: F401
    except ImportError:
        return False
    return True


def plan_ompl(start, goal, checker: ArmCollisionChecker, max_time=4.0):
    """OMPL's RRTConnect on the same collision checker, as a reference planner.

    Written for the OMPL 2.x Python bindings (tested with 2.0.3 on Linux).
    OMPL draws its own random numbers, so paths are not seeded by the trial and
    can differ between runs.
    """
    from ompl import base as ob
    from ompl import geometric as og
    from ompl import util as ou

    t0 = time.perf_counter()
    c0 = checker.n_checks
    stats = PlanStats(method="ompl")
    start, goal = np.asarray(start, float), np.asarray(goal, float)

    def done(path):
        stats.time, stats.checks = time.perf_counter() - t0, checker.n_checks - c0
        return path, stats

    # OMPL only warns about an invalid endpoint, then plans until the time limit.
    if not (checker.free(start) and checker.free(goal)):
        return done(None)

    ou.setLogLevel(ou.LogLevel.LOG_ERROR)
    space = ob.RealVectorStateSpace(7)
    bounds = ob.RealVectorBounds(7)
    for i in range(7):
        bounds.setLow(i, float(JOINT_LOWER[i]))
        bounds.setHigh(i, float(JOINT_UPPER[i]))
    space.setBounds(bounds)

    def joints(state):
        return np.array([state[i] for i in range(7)])

    si = ob.SpaceInformation(space)
    si.setStateValidityChecker(lambda state: checker.free(joints(state)))
    # A fraction of the space's extent, chosen to match our planners' edge step.
    si.setStateValidityCheckingResolution(EDGE_RES / float(np.linalg.norm(JOINT_UPPER - JOINT_LOWER)))
    si.setup()

    ends = []
    for q in (start, goal):
        state = space.allocState()
        for i in range(7):
            state[i] = float(q[i])
        ends.append(state)
    pdef = ob.ProblemDefinition(si)
    pdef.setStartAndGoalStates(*ends)  # copies them
    planner = og.RRTConnect(si)
    planner.setRange(0.35)  # the same step as rrt_connect above
    planner.setProblemDefinition(pdef)
    planner.setup()
    planner.solve(float(max_time))
    if not pdef.hasExactSolution():
        return done(None)
    solution = pdef.getSolutionPath()
    solution.interpolate()  # dense waypoints, so shortcut() has something to cut between
    path = [joints(solution.getState(k)) for k in range(solution.getStateCount())]
    stats.ok, stats.nodes = True, len(path)
    stats.raw_length = stats.length = path_length(path)
    return done(path)


def obstacle_points(perc, plane_clearance=0.008) -> tuple[np.ndarray, np.ndarray]:
    """Cloud points above the table plane, and the cluster each belongs to (-1: none).

    Cluster points are the same voxel centres as the cloud's, so membership is
    an exact match on position.
    """
    pts = perc.full.points
    a, b, c, d = perc.plane
    above = pts @ np.array([a, b, c]) + d > plane_clearance
    pts = pts[above]
    owner = np.full(len(pts), -1)
    if len(pts):
        tree = cKDTree(pts)
        for k, cl in enumerate(perc.clusters):
            dist, idx = tree.query(cl.points, distance_upper_bound=1e-6)
            owner[idx[np.isfinite(dist)]] = k
    return pts, owner


def without_cluster(points, cluster_points, radius=0.006) -> np.ndarray:
    """`points` minus everything within `radius` of the cluster being grasped."""
    if len(points) == 0 or len(cluster_points) == 0:
        return points
    d, _ = cKDTree(cluster_points).query(points, distance_upper_bound=radius)
    return points[~np.isfinite(d)]
