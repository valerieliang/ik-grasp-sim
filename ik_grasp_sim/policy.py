"""Run a learned policy in the simulator (stretch A, see docs/archive/STRETCH_A_CHECK.md).

The policy is any function from an observation (see demos.Observer) to an
action: 7 joint angles and the gripper command, to be reached 50 ms later.
Nothing here imports LeRobot; scripts/eval_policy.py supplies the function.

The arm is driven by the position servo directly. Executor.move would add
min-jerk timing to every 50 ms segment and make the motion stop and start.
"""

from dataclasses import dataclass

import numpy as np

from .control import ServoArm
from .demos import FPS, STEPS_PER_ACTION, Observer, play_action
from .pick import SUCCESS_HEIGHT, Executor, TrialConfig
from .robot import FINGER_MAX
from .scene import make_scene

MAX_SECONDS = 12.0  # simulated time a policy gets
HOLD_SECONDS = 1.0  # as long as the classical stack holds after lifting


@dataclass
class Rollout:
    seed: int
    success: bool  # lifted and held with both pads for HOLD_SECONDS, at any time
    held_at_end: bool  # still lifted with both pads touching when time ran out
    max_lift: float  # m, highest an object got above where it started
    touched: bool  # both pads touched an object at some point
    success_time: float  # s of simulated time when success was reached (nan if never)


def failure_reason(r: Rollout) -> str:
    """Why a rollout failed: "never_touched" (no object between both pads),
    "not_lifted" (touched, but nothing rose SUCCESS_HEIGHT) or "not_held"
    (lifted, but not held for HOLD_SECONDS). Empty for a success."""
    if r.success:
        return ""
    if not r.touched:
        return "never_touched"
    return "not_lifted" if r.max_lift < SUCCESS_HEIGHT else "not_held"


def rollout(seed: int, cfg: TrialConfig, policy, on_step=None) -> Rollout:
    """One scene, MAX_SECONDS of the policy. Success follows the grid's rule."""
    sc = make_scene(cfg.n_objects, seed, object_names=cfg.object_names, layout=cfg.layout,
                    object_set=cfg.object_set)
    arm, ex = ServoArm(sc), Executor(sc)
    objects = range(len(sc.objects))
    z0 = [sc.obj_pos(i)[2] for i in objects]
    hold_steps = int(HOLD_SECONDS / sc.model.opt.timestep)
    st = {"steps": 0, "run": 0, "max_lift": 0.0, "touched": False, "held": False, "won_at": float("nan")}

    def watch():
        st["steps"] += 1
        held = False
        for i in objects:
            lift = sc.obj_pos(i)[2] - z0[i]
            st["max_lift"] = max(st["max_lift"], lift)
            if ex.pads_touching(i):
                st["touched"] = True
                held |= lift >= SUCCESS_HEIGHT
        st["held"] = held
        st["run"] = st["run"] + 1 if held else 0
        if st["run"] == hold_steps:
            st["won_at"] = st["steps"] * sc.model.opt.timestep
        if on_step:
            on_step()

    observe = Observer(sc)
    try:
        prev = sc.data.ctrl[:8].copy()
        for _ in range(int(MAX_SECONDS * FPS)):
            action = np.array(policy(observe()), float)
            action[7] = np.clip(action[7], 0.0, FINGER_MAX)
            play_action(sc, arm, prev, action, watch)
            prev = action
    finally:
        observe.close()
    assert st["steps"] == int(MAX_SECONDS * FPS) * STEPS_PER_ACTION
    return Rollout(seed, not np.isnan(st["won_at"]), st["held"], float(st["max_lift"]), st["touched"], st["won_at"])
