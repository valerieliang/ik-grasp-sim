"""One open-loop pick trial: sense, segment, sample grasps, solve IK, execute,
and label the outcome.

The arm runs on joint position servos (milestones 1 to 3) or on torque control
with Cartesian impedance from the approach onwards, and the approach can stop on
contact force (milestone 4, see control.py).

The planner side only sees the point cloud and the table plane. With
planner="straight" (milestone 1) the arm links are checked against the table
only, and arm-versus-object collisions show up as "collision" outcomes. The
other planners (milestone 3, see planning.py) also check the arm against the
point cloud: the approach and lift for the chosen grasp, and a sampling-based
free-space path from home to the pregrasp.

Outcome labels (one per trial):
  success           an object lifted >= 8 cm and held 1 s with both pads touching
  perception_miss   no object cluster found
  no_grasp          no collision-free antipodal grasp on any cluster
  no_ik             no candidate grasp with IK solutions for pregrasp, approach and lift
  planning_failure  IK solutions existed but every one was rejected by the collision
                    check or had no free-space path to it (planners other than "straight")
  collision         robot touched the table or a non-target object, or pushed
                    the target > 1.5 cm, before closing, and the pick failed
  slip              the object was never secured or was lost while lifting
  drop              the object was held after lifting but lost during the 1 s hold
  wrong_object      (target-query picks only) a different object than the requested one
                    was lifted and held
"""

import time
from dataclasses import asdict, dataclass
from typing import Callable

import mujoco
import numpy as np

from .camera import Cameras, DepthNoise, backproject
from .control import contact_force, make_arm
from .grasp import APPROACH_DIST, Grasp, prefer_closing, prefer_highest, sample_grasps
from .ik import IKSolver
from .perception import Cloud, perceive, score_segmentation
from . import planning
from .robot import FINGER_MAX, HOME_Q
from .scene import CAMERAS, Scene, make_scene

LIFT_HEIGHT = 0.12
SUCCESS_HEIGHT = 0.08
MAX_GRASPS_TRIED = 25
PLAN_BUDGET = 40.0  # seconds of collision checking and planning per pick attempt
BLOCKER_RADIUS = 0.15  # m, blockers this close to the requested location are moved first
N_ALT_SOLUTIONS = 8  # extra pregrasp postures tried per grasp when collisions are checked
FORCE_STOP_STEPS = 3  # physics steps over the threshold before the approach stops


@dataclass
class TrialConfig:
    n_objects: int = 1
    n_cameras: int = 3
    depth_noise: bool = True
    pose_noise: float = 0.0  # metres, applied to the executed grasp centre
    object_names: tuple | None = None
    object_set: str = "primitive"  # see scene.catalogue
    layout: str = "spread"  # "spread" or "pile" (see scene.make_scene)
    segmenter: str = "euclidean"  # "euclidean" or "convex" (see perception.perceive)
    # "straight": joint-space straight line from home, no object checking (milestone 1);
    # "straight_checked": the same motion, but grasps whose motion hits the cloud are rejected;
    # "rrt" / "rrt_connect" / "ompl": checked approach plus a sampled free-space path.
    planner: str = "straight"
    plan_time_limit: float = 2.0  # seconds per free-space planning call
    controller: str = "servo"  # "servo" or "impedance" (see control.py)
    force_stop: float = 0.0  # newtons; stop the approach above this contact force (0 = never)
    # Preferred closing direction of the hand, degrees from world x (None = no preference).
    # For consistent demonstrations (stretch A); see grasp.prefer_closing.
    closing_yaw: float | None = None
    # Try grasps on the highest segment first (demos in clutter, stretch A); see
    # grasp.prefer_highest. Applied after closing_yaw.
    prefer_highest: bool = False
    # "Pick this object" (see target_query below). False keeps "pick any object".
    target_query: bool = False
    query_noise: float = 0.01  # m, sigma of the horizontal error of the requested location
    # Grasps must be centred within this horizontal distance of the requested location
    # (None = any grasp on the selected cluster).
    query_radius: float | None = 0.04


@dataclass
class TrialResult:
    seed: int
    n_objects: int
    n_cameras: int
    depth_noise: bool
    pose_noise: float
    outcome: str
    layout: str = "spread"
    segmenter: str = "euclidean"
    object_set: str = "primitive"
    scene_objects: str = ""  # names of the objects in the scene, "+"-joined
    target: str = ""
    picked: str = ""
    goal: str = ""  # the object asked for (target-query picks)
    goal_points: int = 0  # cloud points of the goal above the table
    query_hit: bool = False  # the cluster nearest the requested location belongs mostly to the goal
    goal_segmented: bool = False  # some cluster has the goal as best match with IoU >= 0.5
    query_noise: float = 0.0  # config echo for target-query picks
    query_radius: float = float("nan")  # nan = no radius limit
    n_goal_grasps: int = 0  # candidate grasps left after choosing the cluster and the radius
    n_clusters: int = 0
    n_objects_segmented: int = 0
    # Segmentation scored against ground truth (see perception.SegmentationScore).
    seg_visible: int = 0
    seg_correct: int = 0
    seg_merged: int = 0
    seg_split: int = 0
    seg_mean_iou: float = float("nan")
    planner: str = "straight"
    n_grasps: int = 0
    grasp_score: float = float("nan")
    grasp_tilt_deg: float = float("nan")
    grasp_width: float = float("nan")
    ik_tries: int = 0
    n_ik_ok: int = 0  # candidate grasps that had IK solutions
    n_rejected: int = 0  # of those, grasps with no collision-free posture
    n_rej_approach: int = 0  # postures rejected: the straight approach or lift would hit the cloud
    n_rej_motion: int = 0  # postures rejected: the home -> pregrasp motion was blocked or not found
    plan_ok: bool = False
    plan_nodes: int = 0
    plan_checks: int = 0
    path_len: float = float("nan")  # rad, home to pregrasp
    lift_height: float = float("nan")
    t_perception: float = 0.0
    t_grasp: float = 0.0
    t_ik: float = 0.0  # the whole grasp search, including t_plan
    t_plan: float = 0.0  # collision checking and free-space planning inside t_ik
    t_execute: float = 0.0
    controller: str = "servo"
    force_stop: float = 0.0
    peak_force: float = float("nan")  # N, largest contact force on the robot during the approach
    stopped_early: bool = False  # the force stop ended the approach
    t_free: float = 0.0  # wall-clock seconds inside the free-space planner, within t_plan
    motion_s: float = 0.0  # simulated seconds from leaving home to the end of the hold


@dataclass
class TrialHooks:
    """Optional callbacks so a viewer can follow a trial (see scripts/watch.py).

    on_plan(scene, perception, grasps, chosen) runs once planning is over, with
    chosen = None when no grasp could be planned. on_phase(name) runs as each
    motion phase starts, and on_step() after every physics step.
    """

    on_plan: Callable | None = None
    on_phase: Callable | None = None
    on_step: Callable | None = None


def min_jerk(t):
    t = np.clip(t, 0.0, 1.0)
    return 10 * t**3 - 15 * t**4 + 6 * t**5


def _cluster_object(scene: Scene, labels: np.ndarray) -> int | None:
    """Index of the object most of a cluster's points belong to (ground truth)."""
    lab = labels[labels >= 0]
    if len(lab) == 0:
        return None
    g = np.bincount(lab).argmax()
    return scene.obj_geom_ids.index(g) if g in scene.obj_geom_ids else None


def _robot_touches_table(scene: Scene, data: mujoco.MjData, q) -> bool:
    data.qpos[scene.arm_qpos_adr] = q
    mujoco.mj_kinematics(scene.model, data)
    mujoco.mj_collision(scene.model, data)
    table = scene.model.geom("table").id
    for c in data.contact[: data.ncon]:
        pair = {c.geom1, c.geom2}
        if table in pair and pair & scene.robot_geom_ids and c.dist < 0.002:
            return True
    return False


def plan_pick(scene: Scene, grasp: Grasp, ik: IKSolver, rng, n_approach=6, accept=None, n_alt=0,
              closing_yaw=None):
    """Joint waypoints for pregrasp, straight-line approach and straight lift.

    By default the arm posture is whatever IK finds from home. When `accept`
    is given it is called with (path, lift) for each candidate and must return
    True for the plan to be used; after the home-seeded solutions are
    exhausted, up to n_alt more pregrasp solutions are drawn from random seeds,
    so a posture that clears the clutter can be found. With closing_yaw the
    hand is turned to point its closing axis that way, not the way nearer home.
    """
    check = mujoco.MjData(scene.model)
    check.qpos[:] = scene.data.qpos
    rot = grasp.rot
    pre = grasp.center - APPROACH_DIST * rot[:, 2]
    # The hand is symmetric about its approach axis: try both yaws, keep the
    # one closer to home (smaller wrist rotation).
    flipped = rot @ np.diag([-1.0, -1.0, 1.0])
    options = []
    for r in (rot, flipped):
        res = ik.solve(pre, r, q_seed=HOME_Q, rng=rng, restarts=2)
        if res.success:
            options.append((np.abs(res.q - HOME_Q).sum(), r, res.q))
    options.sort(key=lambda o: o[0])
    if closing_yaw is not None:
        want = np.array([np.cos(np.radians(closing_yaw)), np.sin(np.radians(closing_yaw))])
        options.sort(key=lambda o: -(o[1][:2, 1] @ want))
    candidates = [(r, q) for _, r, q in options]

    def alternatives():
        seen = [q for _, q in candidates]
        for _ in range(n_alt):
            r = (rot, flipped)[rng.integers(2)]
            if closing_yaw is not None:
                r = options[0][1] if options else r
            res = ik.solve(pre, r, q_seed=HOME_Q + rng.normal(scale=0.9, size=7), rng=rng, restarts=0)
            if res.success and all(np.abs(res.q - q).max() > 0.15 for q in seen):
                seen.append(res.q)
                yield r, res.q

    def candidates_then_alternatives():
        yield from list(candidates)
        if accept is not None:
            yield from alternatives()

    for r, q_pre in candidates_then_alternatives():
        path = [q_pre]
        ok = True
        for s in np.linspace(0, 1, n_approach + 1)[1:]:
            p = pre + s * (grasp.center - pre)
            res = ik.solve(p, r, q_seed=path[-1], rng=rng, restarts=0)
            if not res.success or np.abs(res.q - path[-1]).max() > 0.5:
                ok = False
                break
            path.append(res.q)
        if not ok:
            continue
        lift = [path[-1]]
        for s in np.linspace(0, 1, 5)[1:]:
            p = grasp.center + np.array([0, 0, LIFT_HEIGHT * s])
            res = ik.solve(p, r, q_seed=lift[-1], rng=rng, restarts=0)
            if not res.success:
                ok = False
                break
            lift.append(res.q)
        if not ok:
            continue
        if any(_robot_touches_table(scene, check, q) for q in path + lift[1:]):
            continue
        if accept is not None and not accept(path, lift):
            continue
        return path, lift
    return None


class Executor:
    def __init__(self, scene: Scene, on_step=None, controller="servo"):
        self.sc = scene
        self.arm = make_arm(controller, scene)
        self.on_step = on_step
        self.m, self.d = scene.model, scene.data
        self.dt = self.m.opt.timestep
        self.table = self.m.geom("table").id

    def contacts(self):
        out = []
        for c in self.d.contact[: self.d.ncon]:
            out.append((c.geom1, c.geom2))
        return out

    def pads_touching(self, obj: int) -> bool:
        """Both pads are touching object number `obj` (any of its geoms)."""
        lp, rp = self.sc.finger_pad_ids
        geoms = self.sc.obj_geom_sets[obj]
        left = right = False
        for g1, g2 in self.contacts():
            for pad, other in ((g1, g2), (g2, g1)):
                if other in geoms:
                    left |= pad == lp
                    right |= pad == rp
        return left and right

    def bad_contact(self, target: int | None) -> bool:
        """The robot touches something other than object number `target`."""
        robot = self.sc.robot_geom_ids
        ok = self.sc.obj_geom_sets[target] if target is not None else set()
        for g1, g2 in self.contacts():
            if (g1 in robot) == (g2 in robot):
                continue
            other = g2 if g1 in robot else g1
            if other not in ok:
                return True
        return False

    def move(self, waypoints, duration, gripper, watch=None, by_length=False, stop_force=0.0):
        """Track joint waypoints with min-jerk timing; watch(t) runs each step.

        By default every segment takes the same time. With by_length=True the
        time is shared in proportion to segment length, so a planned path with
        uneven edges is traversed at one smooth speed profile.

        With stop_force > 0 the motion ends once the contact force has stayed
        above it for FORCE_STOP_STEPS steps, and the arm is commanded to stay
        where it is. Returns True when that happened.
        """
        waypoints = np.asarray(waypoints)
        n_seg = len(waypoints) - 1
        steps = int(duration / self.dt)
        if by_length:
            cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(waypoints, axis=0), axis=1))])
            cum = cum / max(cum[-1], 1e-9) * n_seg
        over = 0
        for k in range(steps):
            s = min_jerk((k + 1) / steps) * n_seg
            if by_length:
                i = min(int(np.searchsorted(cum, s, side="right")) - 1, n_seg - 1)
                frac = (s - cum[i]) / max(cum[i + 1] - cum[i], 1e-9)
                q = waypoints[i] + frac * (waypoints[i + 1] - waypoints[i])
            else:
                i = min(int(s), n_seg - 1)
                q = waypoints[i] + (s - i) * (waypoints[i + 1] - waypoints[i])
            self.arm.command(q)
            self.d.ctrl[7] = gripper
            mujoco.mj_step(self.m, self.d)
            if self.on_step:
                self.on_step()
            if watch:
                watch()
            if stop_force > 0:
                over = over + 1 if contact_force(self.sc) > stop_force else 0
                if over >= FORCE_STOP_STEPS:
                    self.arm.command(self.d.qpos[self.sc.arm_qpos_adr].copy())
                    return True
        return False

    def hold(self, duration, gripper):
        q = self.arm.q_des.copy()
        self.move([q, q], duration, gripper)


def _carry_to_bin(sc: Scene, ex: Executor, q_bin, held: int, phase):
    """Carry the held object over the virtual bin, release it and return home."""
    q = sc.data.qpos[sc.arm_qpos_adr].copy()
    phase("carry to bin")
    ex.move([q, HOME_Q, q_bin], 2.5, 0.0)
    phase("release")
    ex.hold(0.25, FINGER_MAX)
    _park(sc, held)
    phase("return home")
    ex.move([q_bin, HOME_Q], 1.8, FINGER_MAX)


def _bin_q(ik: IKSolver, rng) -> np.ndarray:
    sol = ik.solve(BIN_POS, BIN_ROT, q_seed=HOME_Q, rng=rng, restarts=4)
    if not sol.success:
        raise RuntimeError("no IK solution for the bin pose")
    return sol.q


def _new_result(seed: int, cfg: TrialConfig, sc: Scene) -> TrialResult:
    res = TrialResult(seed, cfg.n_objects, cfg.n_cameras, cfg.depth_noise, cfg.pose_noise, "",
                      layout=cfg.layout, segmenter=cfg.segmenter, object_set=cfg.object_set,
                      planner=cfg.planner, controller=cfg.controller, force_stop=cfg.force_stop)
    res.scene_objects = "+".join(o.name for o in sc.objects)
    res.query_noise = cfg.query_noise
    res.query_radius = float("nan") if cfg.query_radius is None else cfg.query_radius
    return res


def _plan_motion(cfg: TrialConfig, checker, pts, others_cache, perc, grasp: Grasp, path, lift, rng, res: TrialResult):
    """Collision-check a pick plan and find a free-space path home -> pregrasp.

    Returns the joint path (a list starting at home) or None when the straight
    approach or lift hits something the cameras saw, or no path was found.
    """
    # The hand is meant to touch the grasped cluster, so it is not an obstacle
    # for the final approach and lift; every other object is.
    if grasp.cluster not in others_cache:
        others = planning.without_cluster(pts, perc.clusters[grasp.cluster].points)
        others_cache[grasp.cluster] = checker.with_obstacles(others, planning.APPROACH_MARGIN, table_margin=None)
    tight = others_cache[grasp.cluster]
    n0 = tight.n_checks
    ok = tight.path_free(path) and tight.path_free(lift)
    res.plan_checks += tight.n_checks - n0
    if not ok:
        res.n_rej_approach += 1
        return None
    if cfg.planner == "straight_checked":
        motion = [HOME_Q, path[0]]
        n0 = checker.n_checks
        ok = checker.path_free(motion)
        res.plan_checks += checker.n_checks - n0
        if not ok:
            res.n_rej_motion += 1
            return None
        res.plan_ok = True
        return motion
    motion, stats = planning.plan_motion(HOME_Q, path[0], checker, rng, method=cfg.planner,
                                         max_time=cfg.plan_time_limit)
    res.t_free += stats.time
    res.plan_checks += stats.checks
    res.plan_nodes += stats.nodes
    if motion is None:
        res.n_rej_motion += 1
        return None
    res.plan_ok = True
    res.path_len = stats.length
    return motion


def run_trial(seed: int, cfg: TrialConfig, hooks: TrialHooks | None = None) -> TrialResult:
    """One scene, one pick attempt."""
    hooks = hooks or TrialHooks()
    rng = np.random.default_rng(seed + 1_000_003)
    sc = make_scene(cfg.n_objects, seed, object_names=cfg.object_names, layout=cfg.layout,
                    object_set=cfg.object_set)
    res = _new_result(seed, cfg, sc)
    goal, query = None, None
    if cfg.target_query:
        # Chosen from the seed alone, so every condition is asked for the same object
        # at the same (noisy) location.
        qrng = np.random.default_rng(seed + 555)
        goal = int(qrng.integers(len(sc.objects)))
        query = sc.obj_pos(goal)[:2] + qrng.normal(0.0, cfg.query_noise, 2)
    pick_attempt(sc, cfg, rng, hooks, res, goal=goal, query=query)
    return res


def _goal_stats(sc: Scene, perc, goal: int) -> tuple[int, bool]:
    """Points of object `goal` above the table, and whether a cluster matches it (IoU >= 0.5)."""
    g = sc.obj_geom_ids[goal]
    full = perc.full
    above = full.points @ perc.plane[:3] + perc.plane[3] > 0.008
    n_obj = int((full.label[above] == g).sum())
    best = 0.0
    for c in perc.clusters:
        inter = int((c.label == g).sum())
        if inter:
            best = max(best, inter / (n_obj + len(c.label) - inter))
    return n_obj, best >= 0.5


def _nearest_cluster(perc, query) -> int:
    """Index of the cluster with a point closest to `query` (x, y), ignoring height."""
    d = [np.min(np.linalg.norm(c.points[:, :2] - query, axis=1)) for c in perc.clusters]
    return int(np.argmin(d))


def pick_attempt(sc: Scene, cfg: TrialConfig, rng, hooks: TrialHooks, res: TrialResult,
                 goal: int | None = None, query=None, near=None) -> int | None:
    """Sense, plan and execute one pick in an existing scene, filling `res`.

    With `goal` (an object index) and `query` (a horizontal location, standing in
    for a detector or a click), only grasps on the cluster nearest the query are
    considered, and only the goal counts as a success; lifting another object is
    "wrong_object". Without a goal, `near` (x, y) tries grasps within
    BLOCKER_RADIUS of that location first (see run_retrieve).

    The arm must be at home with the gripper open. Returns the index of the
    object held after the lift and hold (the outcome is "success"), else None.
    """

    def planned(perc, grasps, chosen):
        if hooks.on_plan:
            hooks.on_plan(sc, perc, grasps, chosen)

    def phase(name):
        if hooks.on_phase:
            hooks.on_phase(name)

    t0 = time.perf_counter()
    cams = Cameras(sc)
    try:
        noise = DepthNoise(enabled=cfg.depth_noise)
        parts = [backproject(cams.capture(c.name, noise, rng), stride=2) for c in CAMERAS[: cfg.n_cameras]]
    finally:
        cams.close()
    raw = Cloud(*[np.concatenate([p[i] for p in parts]) for i in range(3)])
    perc = perceive(raw, rng, segmenter=cfg.segmenter)
    res.t_perception = time.perf_counter() - t0
    seg = score_segmentation(perc, sc.obj_geom_ids)
    res.seg_visible, res.seg_correct, res.seg_merged = seg.visible, seg.correct, seg.merged
    res.seg_split, res.seg_mean_iou = seg.split, seg.mean_iou
    res.n_clusters = len(perc.clusters)
    owners = [_cluster_object(sc, c.label) for c in perc.clusters]
    res.n_objects_segmented = len({o for o in owners if o is not None})
    if goal is not None:
        res.goal = sc.objects[goal].name
        res.goal_points, res.goal_segmented = _goal_stats(sc, perc, goal)
    if not perc.clusters:
        res.outcome = "perception_miss"
        planned(perc, [], None)
        return None

    t0 = time.perf_counter()
    grasps = sample_grasps(perc, rng)
    if goal is not None:
        sel = _nearest_cluster(perc, query)
        res.query_hit = owners[sel] == goal
        grasps = [g for g in grasps if g.cluster == sel]
        if cfg.query_radius is not None:
            grasps = [g for g in grasps if np.linalg.norm(g.center[:2] - query) <= cfg.query_radius]
        res.n_goal_grasps = len(grasps)
    elif near is not None:
        # Stable sort: score order is kept inside and outside the radius.
        grasps = sorted(grasps, key=lambda g: np.linalg.norm(g.center[:2] - near) > BLOCKER_RADIUS)
    if cfg.closing_yaw is not None:
        grasps = prefer_closing(grasps, cfg.closing_yaw)
    if cfg.prefer_highest:
        grasps = prefer_highest(grasps, perc)
    res.t_grasp = time.perf_counter() - t0
    res.n_grasps = len(grasps)
    if not grasps:
        res.outcome = "no_grasp"
        planned(perc, grasps, None)
        return None

    t0 = time.perf_counter()
    ik = IKSolver(sc.model)
    plan, chosen, motion = None, None, None
    checker = None
    pts, others_cache = None, {}
    if cfg.planner != "straight":
        pts, _ = planning.obstacle_points(perc)
        checker = planning.ArmCollisionChecker(sc, pts)
    for g in grasps[:MAX_GRASPS_TRIED]:
        if res.t_plan > PLAN_BUDGET:
            break
        res.ik_tries += 1
        if cfg.pose_noise > 0:
            ang = rng.uniform(0, 2 * np.pi)
            g = Grasp(g.center + cfg.pose_noise * np.array([np.cos(ang), np.sin(ang), 0]), g.rot, g.width, g.score, g.cluster, g.n_closing)
        found = []

        def accept(path, lift, g=g):
            tp = time.perf_counter()
            m = _plan_motion(cfg, checker, pts, others_cache, perc, g, path, lift, rng, res)
            res.t_plan += time.perf_counter() - tp
            found.append(m)
            return m is not None

        rej0 = res.n_rej_approach + res.n_rej_motion
        plan = plan_pick(sc, g, ik, rng, accept=accept if checker is not None else None,
                         n_alt=N_ALT_SOLUTIONS if checker is not None else 0, closing_yaw=cfg.closing_yaw)
        if plan:
            res.n_ik_ok += 1
            motion = found[-1] if found else None
        else:
            if res.n_rej_approach + res.n_rej_motion > rej0:  # IK worked; the collision check said no
                res.n_ik_ok += 1
                res.n_rejected += 1
            continue
        chosen = g
        break
    res.t_ik = time.perf_counter() - t0
    if plan is None:
        res.outcome = "planning_failure" if res.n_ik_ok else "no_ik"
        planned(perc, grasps, None)
        return None

    planned(perc, grasps, chosen)
    res.grasp_score = chosen.score
    res.grasp_width = chosen.width
    res.grasp_tilt_deg = float(np.degrees(np.arccos(np.clip(-chosen.rot[2, 2], -1, 1))))
    tgt = goal if goal is not None else owners[chosen.cluster]
    res.target = sc.objects[owners[chosen.cluster]].name if owners[chosen.cluster] is not None else ""
    tgt_start = sc.obj_pos(tgt) if tgt is not None else None

    t0 = time.perf_counter()
    sim_t0 = sc.data.time
    ex = Executor(sc, hooks.on_step, cfg.controller)
    collided = [False]

    def watch_approach():
        if ex.bad_contact(tgt):
            collided[0] = True
        if tgt is not None and np.linalg.norm(sc.obj_pos(tgt) - tgt_start) > 0.015:
            collided[0] = True

    path, lift = plan
    z0 = [sc.obj_pos(i)[2] for i in range(len(sc.objects))]
    phase("move to pregrasp")
    if motion is None:
        ex.move([HOME_Q, path[0]], 2.0, FINGER_MAX, watch_approach)
    else:
        peak_speed = 1.6  # rad/s, a min-jerk profile peaks at 1.875x the mean
        ex.move(motion, max(2.0, 1.875 * planning.path_length(motion) / peak_speed), FINGER_MAX,
                watch_approach, by_length=True)
    peak = [0.0]

    def watch_descent():
        watch_approach()
        peak[0] = max(peak[0], contact_force(sc))

    ex.arm.set_compliant(True)
    phase("approach")
    res.stopped_early = ex.move(path, 1.2, FINGER_MAX, watch_descent, stop_force=cfg.force_stop)
    if res.stopped_early:
        lift = [ex.arm.q_des] + lift[1:]
    res.peak_force = peak[0]
    phase("close gripper")
    ex.hold(0.8, 0.0)
    phase("lift")
    ex.move(lift, 1.2, 0.0)

    def held():
        for i in range(len(sc.objects)):
            if sc.obj_pos(i)[2] - z0[i] >= SUCCESS_HEIGHT and ex.pads_touching(i):
                return i
        return None

    held_after_lift = held()
    phase("hold")
    ex.hold(1.0, 0.0)
    held_after_hold = held()
    res.t_execute = time.perf_counter() - t0
    res.motion_s = float(sc.data.time - sim_t0)
    if tgt is not None:
        res.lift_height = float(sc.obj_pos(tgt)[2] - z0[tgt])

    if held_after_hold is not None:
        res.picked = sc.objects[held_after_hold].name
        res.outcome = "wrong_object" if goal is not None and held_after_hold != goal else "success"
    elif collided[0]:
        res.outcome = "collision"
    elif held_after_lift is not None:
        res.outcome = "drop"
    else:
        res.outcome = "slip"
    return held_after_hold if res.outcome in ("success", "wrong_object") else None


# ---- Clearing the table: repeat pick, carry to a bin, look again ----------

BIN_POS = np.array([0.35, 0.50, 0.40])  # hand position above a virtual bin beside the workspace
BIN_ROT = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])  # fingers pointing down
MAX_CONSECUTIVE_FAILURES = 3
OFF_TABLE_Z = -0.2  # an object below this has fallen off the table


@dataclass
class ClearResult:
    """What happened over a whole clearing run."""

    seed: int
    n_objects: int
    attempts: list  # one TrialResult per pick attempt
    binned: int = 0  # objects picked and carried to the bin
    lost: int = 0  # objects knocked off the table
    left: int = 0  # objects still on the table at the end
    stop_reason: str = ""  # "cleared", or why the run gave up

    @property
    def outcome(self) -> str:
        return "cleared" if self.left == 0 else f"{self.binned}/{self.n_objects} cleared"

    picked = ""
    target = ""

    @property
    def scene_objects(self) -> str:
        return self.attempts[0].scene_objects if self.attempts else ""


def _on_table(sc: Scene) -> list[int]:
    return [i for i in range(len(sc.objects)) if i not in sc.removed and sc.obj_pos(i)[2] > OFF_TABLE_Z]


def _park(sc: Scene, i: int):
    """Move object i far from the workspace and out of the cameras' view (the bin is virtual)."""
    j = sc.model.joint(f"obj{i}_free")
    qa, da = j.qposadr[0], j.dofadr[0]
    sc.data.qpos[qa : qa + 7] = [3.0 + 0.3 * i, 3.0, -0.75 + sc.objects[i].bound_radius + 0.01, 1, 0, 0, 0]
    sc.data.qvel[da : da + 6] = 0
    mujoco.mj_forward(sc.model, sc.data)
    sc.removed.add(i)


def run_clearing(seed: int, cfg: TrialConfig, hooks: TrialHooks | None = None) -> ClearResult:
    """Pick objects one after another until the table is clear or picking stops working.

    After each successful pick the hand carries the object over a virtual bin,
    opens, and the object is parked out of sight. The arm returns home and the
    scene is sensed again from scratch, so nothing is remembered between picks.
    Stops when nothing is left, when planning finds nothing to execute
    (perception_miss / no_grasp / no_ik / planning_failure: the next look would see the same
    scene), or after MAX_CONSECUTIVE_FAILURES failed executions in a row.
    """
    hooks = hooks or TrialHooks()
    rng = np.random.default_rng(seed + 1_000_003)
    sc = make_scene(cfg.n_objects, seed, object_names=cfg.object_names, layout=cfg.layout,
                    object_set=cfg.object_set)
    ex = Executor(sc, hooks.on_step, cfg.controller)
    q_bin = _bin_q(IKSolver(sc.model), rng)

    def phase(name):
        if hooks.on_phase:
            hooks.on_phase(name)

    def arm_q():
        return sc.data.qpos[sc.arm_qpos_adr].copy()

    out = ClearResult(seed, len(sc.objects), [])
    fails = 0
    out.stop_reason = "cleared"
    for _ in range(2 * len(sc.objects) + 2):
        if not _on_table(sc):
            break
        res = _new_result(seed, cfg, sc)
        held = pick_attempt(sc, cfg, rng, hooks, res)
        out.attempts.append(res)
        if res.outcome in ("perception_miss", "no_grasp", "no_ik", "planning_failure"):
            out.stop_reason = res.outcome
            break
        ex.arm.set_compliant(False)  # stiff again for the free-space motions
        if held is not None:
            fails = 0
            _carry_to_bin(sc, ex, q_bin, held, phase)
        else:
            fails += 1
            if fails >= MAX_CONSECUTIVE_FAILURES:
                out.stop_reason = f"{fails} failed picks in a row"
                break
            phase("return home")
            ex.move([arm_q(), HOME_Q], 2.0, FINGER_MAX)
        ex.hold(0.5, FINGER_MAX)
    else:
        out.stop_reason = "attempt limit"
    out.binned = len(sc.removed)
    out.left = len(_on_table(sc))
    out.lost = out.n_objects - out.binned - out.left
    if out.left and out.stop_reason == "cleared":
        out.stop_reason = "attempt limit"
    return out


# ---- Retrieving one object: move blockers until it can be grasped ---------

NOT_MOVED = ("perception_miss", "no_grasp", "no_ik", "planning_failure")  # the arm stayed at home


@dataclass
class RetrieveResult:
    seed: int
    n_objects: int
    segmenter: str
    goal: str
    retrieved: bool = False
    removed: int = 0  # other objects moved to the bin before the goal was retrieved
    attempts: int = 0  # picks that moved the arm
    first_try: bool = False  # retrieved by the first goal pick, with nothing moved
    by_blocker_pick: bool = False  # the goal came up while picking a blocker
    lost: int = 0  # objects knocked off the table
    stop_reason: str = ""


def run_retrieve(seed: int, cfg: TrialConfig, max_removals: int | None = None,
                 hooks: TrialHooks | None = None) -> RetrieveResult:
    """Retrieve one requested object, moving other objects out of the way first if needed.

    Each round looks at the scene and tries to pick the goal (as run_trial with
    cfg.target_query). If no grasp can be planned for it, the robot picks
    something else, preferring grasps near the goal, carries it to the virtual
    bin and looks again. The requested location follows the goal between looks,
    with the same error, as a detector would re-find it. A blocker pick that
    happens to lift the goal counts as retrieving it.
    """
    hooks = hooks or TrialHooks()
    rng = np.random.default_rng(seed + 1_000_003)
    sc = make_scene(cfg.n_objects, seed, object_names=cfg.object_names, layout=cfg.layout,
                    object_set=cfg.object_set)
    qrng = np.random.default_rng(seed + 555)  # same goal and error as run_trial
    goal = int(qrng.integers(len(sc.objects)))
    offset = qrng.normal(0.0, cfg.query_noise, 2)
    ex = Executor(sc, hooks.on_step, cfg.controller)
    q_bin = _bin_q(IKSolver(sc.model), np.random.default_rng(seed))
    out = RetrieveResult(seed, len(sc.objects), cfg.segmenter, sc.objects[goal].name)
    limit = len(sc.objects) - 1 if max_removals is None else max_removals

    def phase(name):
        if hooks.on_phase:
            hooks.on_phase(name)

    def go_home():
        phase("return home")
        ex.move([sc.data.qpos[sc.arm_qpos_adr].copy(), HOME_Q], 2.0, FINGER_MAX)

    fails = 0
    for _ in range(2 * len(sc.objects) + 2):
        if goal not in _on_table(sc):
            out.stop_reason = "goal off the table"
            break
        query = sc.obj_pos(goal)[:2] + offset
        res = _new_result(seed, cfg, sc)
        held = pick_attempt(sc, cfg, rng, hooks, res, goal=goal, query=query)
        blocker = res.outcome in NOT_MOVED
        if blocker:
            if out.removed >= limit:
                out.stop_reason = res.outcome
                break
            res = _new_result(seed, cfg, sc)
            held = pick_attempt(sc, cfg, rng, hooks, res, near=query)
            if res.outcome in NOT_MOVED:
                out.stop_reason = "nothing to move"
                break
        out.attempts += 1
        ex.arm.set_compliant(False)
        if held == goal:
            out.retrieved = True
            out.by_blocker_pick = blocker
            out.first_try = out.attempts == 1 and not blocker
            out.stop_reason = "retrieved"
            break
        if held is not None:
            fails = 0
            _carry_to_bin(sc, ex, q_bin, held, phase)
            out.removed += 1
        else:
            fails += 1
            if fails >= MAX_CONSECUTIVE_FAILURES:
                out.stop_reason = f"{fails} failed picks in a row"
                break
            go_home()
        ex.hold(0.5, FINGER_MAX)
    else:
        out.stop_reason = "attempt limit"
    out.lost = len(sc.objects) - len(sc.removed) - len(_on_table(sc))
    return out


def result_row(r: TrialResult) -> dict:
    return asdict(r)
