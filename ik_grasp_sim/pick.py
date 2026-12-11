"""One open-loop pick trial: sense, segment, sample grasps, solve IK, execute
with joint position servos, and label the outcome.

The planner side only sees the point cloud and the table plane. The arm links
are checked against the table only; arm-versus-object collisions are not
planned around in milestone 1 (that is milestone 3) and show up as
"collision" outcomes.

Outcome labels (one per trial):
  success           an object lifted >= 8 cm and held 1 s with both pads touching
  perception_miss   no object cluster found
  no_grasp          no collision-free antipodal grasp on any cluster
  no_ik             no candidate grasp with IK solutions for pregrasp, approach and lift
  collision         robot touched the table or a non-target object, or pushed
                    the target > 1.5 cm, before closing, and the pick failed
  slip              the object was never secured or was lost while lifting
  drop              the object was held after lifting but lost during the 1 s hold
"""

import time
from dataclasses import asdict, dataclass
from typing import Callable

import mujoco
import numpy as np

from .camera import Cameras, DepthNoise, backproject
from .grasp import APPROACH_DIST, Grasp, sample_grasps
from .ik import IKSolver
from .perception import Cloud, perceive
from .robot import FINGER_MAX, HOME_Q
from .scene import CAMERAS, Scene, make_scene

LIFT_HEIGHT = 0.12
SUCCESS_HEIGHT = 0.08
MAX_GRASPS_TRIED = 25


@dataclass
class TrialConfig:
    n_objects: int = 1
    n_cameras: int = 3
    depth_noise: bool = True
    pose_noise: float = 0.0  # metres, applied to the executed grasp centre
    object_names: tuple | None = None


@dataclass
class TrialResult:
    seed: int
    n_objects: int
    n_cameras: int
    depth_noise: bool
    pose_noise: float
    outcome: str
    scene_objects: str = ""  # names of the objects in the scene, "+"-joined
    target: str = ""
    picked: str = ""
    n_clusters: int = 0
    n_objects_segmented: int = 0
    n_grasps: int = 0
    grasp_score: float = float("nan")
    grasp_tilt_deg: float = float("nan")
    grasp_width: float = float("nan")
    ik_tries: int = 0
    lift_height: float = float("nan")
    t_perception: float = 0.0
    t_grasp: float = 0.0
    t_ik: float = 0.0
    t_execute: float = 0.0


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


def plan_pick(scene: Scene, grasp: Grasp, ik: IKSolver, rng, n_approach=6):
    """Joint waypoints for pregrasp, straight-line approach and straight lift."""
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
    if not options:
        return None
    options.sort(key=lambda o: o[0])
    for _, r, q_pre in options:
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
        return path, lift
    return None


class Executor:
    def __init__(self, scene: Scene, on_step=None):
        self.sc = scene
        self.on_step = on_step
        self.m, self.d = scene.model, scene.data
        self.dt = self.m.opt.timestep
        self.table = self.m.geom("table").id

    def contacts(self):
        out = []
        for c in self.d.contact[: self.d.ncon]:
            out.append((c.geom1, c.geom2))
        return out

    def pads_touching(self, obj_geom) -> bool:
        lp, rp = self.sc.finger_pad_ids
        pairs = {frozenset(p) for p in self.contacts()}
        return frozenset((lp, obj_geom)) in pairs and frozenset((rp, obj_geom)) in pairs

    def bad_contact(self, target_geom) -> bool:
        robot = self.sc.robot_geom_ids
        for g1, g2 in self.contacts():
            if (g1 in robot) == (g2 in robot):
                continue
            other = g2 if g1 in robot else g1
            if other != target_geom:
                return True
        return False

    def move(self, waypoints, duration, gripper, watch=None):
        """Track joint waypoints with min-jerk timing; watch(t) runs each step."""
        waypoints = np.asarray(waypoints)
        n_seg = len(waypoints) - 1
        steps = int(duration / self.dt)
        for k in range(steps):
            s = min_jerk((k + 1) / steps) * n_seg
            i = min(int(s), n_seg - 1)
            q = waypoints[i] + (s - i) * (waypoints[i + 1] - waypoints[i])
            self.d.ctrl[:7] = q
            self.d.ctrl[7] = gripper
            mujoco.mj_step(self.m, self.d)
            if self.on_step:
                self.on_step()
            if watch:
                watch()

    def hold(self, duration, gripper):
        q = self.d.ctrl[:7].copy()
        self.move([q, q], duration, gripper)


def run_trial(seed: int, cfg: TrialConfig, hooks: TrialHooks | None = None) -> TrialResult:
    hooks = hooks or TrialHooks()

    def planned(perc, grasps, chosen):
        if hooks.on_plan:
            hooks.on_plan(sc, perc, grasps, chosen)

    def phase(name):
        if hooks.on_phase:
            hooks.on_phase(name)

    rng = np.random.default_rng(seed + 1_000_003)
    sc = make_scene(cfg.n_objects, seed, object_names=cfg.object_names)
    res = TrialResult(seed, cfg.n_objects, cfg.n_cameras, cfg.depth_noise, cfg.pose_noise, "")
    res.scene_objects = "+".join(o.name for o in sc.objects)

    t0 = time.perf_counter()
    cams = Cameras(sc)
    try:
        noise = DepthNoise(enabled=cfg.depth_noise)
        parts = [backproject(cams.capture(c.name, noise, rng), stride=2) for c in CAMERAS[: cfg.n_cameras]]
    finally:
        cams.close()
    raw = Cloud(*[np.concatenate([p[i] for p in parts]) for i in range(3)])
    perc = perceive(raw, rng)
    res.t_perception = time.perf_counter() - t0
    res.n_clusters = len(perc.clusters)
    owners = [_cluster_object(sc, c.label) for c in perc.clusters]
    res.n_objects_segmented = len({o for o in owners if o is not None})
    if not perc.clusters:
        res.outcome = "perception_miss"
        planned(perc, [], None)
        return res

    t0 = time.perf_counter()
    grasps = sample_grasps(perc, rng)
    res.t_grasp = time.perf_counter() - t0
    res.n_grasps = len(grasps)
    if not grasps:
        res.outcome = "no_grasp"
        planned(perc, grasps, None)
        return res

    t0 = time.perf_counter()
    ik = IKSolver(sc.model)
    plan, chosen = None, None
    for g in grasps[:MAX_GRASPS_TRIED]:
        res.ik_tries += 1
        if cfg.pose_noise > 0:
            ang = rng.uniform(0, 2 * np.pi)
            g = Grasp(g.center + cfg.pose_noise * np.array([np.cos(ang), np.sin(ang), 0]), g.rot, g.width, g.score, g.cluster, g.n_closing)
        plan = plan_pick(sc, g, ik, rng)
        if plan:
            chosen = g
            break
    res.t_ik = time.perf_counter() - t0
    if plan is None:
        res.outcome = "no_ik"
        planned(perc, grasps, None)
        return res

    planned(perc, grasps, chosen)
    res.grasp_score = chosen.score
    res.grasp_width = chosen.width
    res.grasp_tilt_deg = float(np.degrees(np.arccos(np.clip(-chosen.rot[2, 2], -1, 1))))
    tgt = owners[chosen.cluster]
    res.target = sc.objects[tgt].name if tgt is not None else ""
    tgt_geom = sc.obj_geom_ids[tgt] if tgt is not None else -1
    tgt_start = sc.obj_pos(tgt) if tgt is not None else None

    t0 = time.perf_counter()
    ex = Executor(sc, hooks.on_step)
    collided = [False]

    def watch_approach():
        if ex.bad_contact(tgt_geom):
            collided[0] = True
        if tgt is not None and np.linalg.norm(sc.obj_pos(tgt) - tgt_start) > 0.015:
            collided[0] = True

    path, lift = plan
    z0 = [sc.obj_pos(i)[2] for i in range(len(sc.objects))]
    phase("move to pregrasp")
    ex.move([HOME_Q, path[0]], 2.0, FINGER_MAX, watch_approach)
    phase("approach")
    ex.move(path, 1.2, FINGER_MAX, watch_approach)
    phase("close gripper")
    ex.hold(0.8, 0.0)
    phase("lift")
    ex.move(lift, 1.2, 0.0)

    def held():
        for i, g in enumerate(sc.obj_geom_ids):
            if sc.obj_pos(i)[2] - z0[i] >= SUCCESS_HEIGHT and ex.pads_touching(g):
                return i
        return None

    held_after_lift = held()
    phase("hold")
    ex.hold(1.0, 0.0)
    held_after_hold = held()
    res.t_execute = time.perf_counter() - t0
    if tgt is not None:
        res.lift_height = float(sc.obj_pos(tgt)[2] - z0[tgt])

    if held_after_hold is not None:
        res.outcome = "success"
        res.picked = sc.objects[held_after_hold].name
    elif collided[0]:
        res.outcome = "collision"
    elif held_after_lift is not None:
        res.outcome = "drop"
    else:
        res.outcome = "slip"
    return res


def result_row(r: TrialResult) -> dict:
    return asdict(r)
