"""Demonstrations for imitation learning (stretch A, see docs/archive/STRETCH_A_CHECK.md).

A demo is one successful trial of the classical stack, sampled at 20 Hz:

  state[t]   7 joint angles (rad) and the finger width (m) at time t
  rgb_*[t]   the three fixed cameras at time t, 320x240
  action[t]  the command the actuators hold at time t + 50 ms: 7 joint angles
             and the gripper command (opening per finger, m)

so playing the actions back means moving the command linearly from action[t-1]
to action[t] over one period. Demos need the position servo, where data.ctrl
is exactly that command.

Nothing here imports LeRobot; scripts/make_lerobot_dataset.py does the
conversion.
"""

import mujoco
import numpy as np

from .control import ServoArm
from .evaluation import REFERENCE
from .pick import SUCCESS_HEIGHT, Executor, TrialConfig, TrialHooks, TrialResult, run_trial
from .robot import FINGER_MAX
from .scene import CAMERAS, Scene, make_scene

STEPS_PER_ACTION = 25  # physics steps of 2 ms: 20 Hz
FPS = 20
OBS_W, OBS_H = 320, 240
# Demos close along world -y, so similar scenes get similar wrist angles. The
# classical side of the comparison uses the same preference.
DEMO_CLOSING_YAW = -90.0


def demo_config(object_name: str | None = None, object_set: str = "ycb", n_objects: int = 1,
                closing_yaw: float | None = DEMO_CLOSING_YAW, prefer_highest: bool = False) -> TrialConfig:
    """The scenes and the classical settings shared by demos and their comparison.

    Either `object_name` alone in the scene, or `n_objects` drawn from `object_set`.
    """
    if object_name is not None and n_objects != 1:
        raise ValueError("a named object is alone in its scene")
    return TrialConfig(n_objects=n_objects, object_names=None if object_name is None else (object_name,),
                       object_set=object_set, layout="pile", segmenter="convex", closing_yaw=closing_yaw,
                       prefer_highest=prefer_highest, **REFERENCE)


class Observer:
    """Renders what the policy sees. RGB only: the policy gets no depth."""

    def __init__(self, scene: Scene):
        self.sc = scene
        self.renderer = mujoco.Renderer(scene.model, OBS_H, OBS_W)
        self.fingers = [scene.model.joint(n).qposadr[0] for n in ("finger_left", "finger_right")]

    def close(self):
        self.renderer.close()

    def __call__(self) -> dict:
        d = self.sc.data
        width = sum(d.qpos[a] for a in self.fingers)
        obs = {"state": np.append(d.qpos[self.sc.arm_qpos_adr], width).astype(np.float32)}
        for cam in CAMERAS:
            self.renderer.update_scene(d, camera=cam.name)
            obs[f"rgb_{cam.name}"] = self.renderer.render().copy()
        return obs


def record_demo(seed: int, cfg: TrialConfig) -> tuple[TrialResult, dict | None]:
    """Run one classical trial and sample it. The demo is None unless it succeeded."""
    if cfg.controller != "servo":
        raise ValueError("demos need the position servo: data.ctrl must be the commanded joints")
    frames, actions = [], []
    st = {"steps": 0}

    def on_plan(scene, perception, grasps, chosen):
        if chosen is not None:  # the arm is still at home
            st["sc"] = scene
            st["observe"] = Observer(scene)
            st["pending"] = st["observe"]()

    def on_step():
        sc = st["sc"]
        if st["pending"] is not None:  # the episode went on, so this frame has an action
            frames.append(st["pending"])
            st["pending"] = None
        st["steps"] += 1
        if "grasp_rot" not in st and sc.data.ctrl[7] < FINGER_MAX / 2:  # the gripper starts closing
            st["grasp_rot"] = sc.data.site_xmat[sc.tcp_site].reshape(3, 3).copy()
            st["grasp_pos"] = sc.data.site_xpos[sc.tcp_site].copy()
        if st["steps"] % STEPS_PER_ACTION == 0:
            actions.append(sc.data.ctrl[:8].copy())
            st["pending"] = st["observe"]()

    try:
        res = run_trial(seed, cfg, TrialHooks(on_plan=on_plan, on_step=on_step))
    finally:
        if "observe" in st:
            st["observe"].close()
    if res.outcome != "success":
        return res, None
    if st["steps"] % STEPS_PER_ACTION:  # the last, partial period
        actions.append(st["sc"].data.ctrl[:8].copy())

    demo = {k: np.stack([f[k] for f in frames]) for k in frames[0]}
    demo["action"] = np.array(actions, np.float32)
    demo["seed"] = np.array(seed)
    demo["objects"] = np.array("+".join(o.name for o in st["sc"].objects))
    demo["grasp_rot"] = st["grasp_rot"]
    demo["grasp_pos"] = st["grasp_pos"]
    return res, demo


def play_action(sc: Scene, arm: ServoArm, prev: np.ndarray, action: np.ndarray, on_step=None):
    """Move the command linearly from prev to action over one 20 Hz period."""
    for k in range(STEPS_PER_ACTION):
        cmd = prev + (k + 1) / STEPS_PER_ACTION * (action - prev)
        arm.command(cmd[:7])
        sc.data.ctrl[7] = cmd[7]
        mujoco.mj_step(sc.model, sc.data)
        if on_step:
            on_step()


def replay(seed: int, cfg: TrialConfig, actions: np.ndarray) -> bool:
    """Play 20 Hz actions in a fresh scene and apply the grid's success rule at the end."""
    sc = make_scene(cfg.n_objects, seed, object_names=cfg.object_names, layout=cfg.layout,
                    object_set=cfg.object_set)
    arm = ServoArm(sc)
    z0 = [sc.obj_pos(i)[2] for i in range(len(sc.objects))]
    prev = sc.data.ctrl[:8].copy()
    for action in np.asarray(actions, float):
        play_action(sc, arm, prev, action)
        prev = action
    ex = Executor(sc)
    return any(sc.obj_pos(i)[2] - z0[i] >= SUCCESS_HEIGHT and ex.pads_touching(i)
               for i in range(len(sc.objects)))
