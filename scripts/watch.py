"""Watch pick trials live in the MuJoCo viewer.

The window opens once the robot has looked at the scene and planned. It shows
what the planner saw: the fused point cloud as dots (one colour per detected
object), the top candidate grasps as thin yellow lines, and the chosen grasp
as two green finger pads with an approach line. Then the pick plays in real
time. The outcome appears in the top-left corner and in the terminal.

    python scripts/watch.py                       # seed 0, 4 objects, 3 cameras
    python scripts/watch.py --seeds 0 1 2 3       # several trials in a row
    python scripts/watch.py --cameras 1           # see why one view fails
    python scripts/watch.py --clear --objects 6   # keep picking until the table is clear
    python scripts/watch.py --speed 0.5           # slow motion
    python scripts/watch.py --record clip.gif     # also save a GIF of the trial

Keys in the viewer: 1 toggles the point cloud, 2 toggles the grasp overlays,
3 skips to the next trial. Close the window to stop. (Letter keys are taken by
MuJoCo's own shortcuts; 1-3 only toggle geom groups this scene leaves empty.)
All of MuJoCo's usual mouse controls work: drag to orbit, right-drag to pan,
scroll to zoom, double-click a body then Ctrl+drag to push it.
"""

import argparse
import os
import sys
import time

import mujoco
import mujoco.viewer

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))

from ik_grasp_sim.overlay import Overlay, build_overlay, draw  # noqa: E402
from ik_grasp_sim.pick import TrialConfig, TrialHooks, run_clearing, run_trial  # noqa: E402
from ik_grasp_sim.recording import chain_hooks  # noqa: E402
from ik_grasp_sim.scene import WORKSPACE_CENTER  # noqa: E402
from record import add_view_args, caption_for, recorder_from_args  # noqa: E402

KEY_CLOUD, KEY_GRASPS, KEY_NEXT = ord("1"), ord("2"), ord("3")


class Stop(Exception):
    """The window was closed."""


class Skip(Exception):
    """N was pressed: go to the next trial."""


class Watcher:
    def __init__(self, speed: float, pause: float):
        self.speed = speed
        self.pause = pause
        self.viewer = None
        self.show_cloud = True
        self.show_grasps = True
        self.skip = False
        self.overlay = Overlay()
        self.status = ""
        self.header = ""
        self._shown_text = None
        self.steps = 0
        self.t_wall = 0.0
        self.t_sim = 0.0

    # Viewer callbacks -------------------------------------------------
    def key(self, keycode):
        if keycode == KEY_CLOUD:
            self.show_cloud = not self.show_cloud
        elif keycode == KEY_GRASPS:
            self.show_grasps = not self.show_grasps
        elif keycode == KEY_NEXT:
            self.skip = True

    def _redraw(self):
        specs = (self.overlay.cloud if self.show_cloud else []) + (
            self.overlay.grasps if self.show_grasps else []
        )
        draw(self.viewer.user_scn, specs, start=0)

    def _update_text(self):
        # set_texts waits on the render thread, so it must not run under the
        # viewer lock (that deadlocks), and only needs to run on a change.
        text = (self.header, self.status)
        if text == self._shown_text:
            return
        self._shown_text = text
        self.viewer.set_texts(
            [(None, mujoco.mjtGridPos.mjGRID_TOPLEFT, self.header, self.status),
             (mujoco.mjtFontScale.mjFONTSCALE_100, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
              "1 cloud   2 grasps   3 next trial", "")]
        )

    def sync(self):
        if not self.viewer.is_running():
            raise Stop
        if self.skip:
            raise Skip
        with self.viewer.lock():
            self._redraw()
        self._update_text()
        self.viewer.sync()

    def wait(self, seconds, physics=False):
        """Keep the window responsive for a while, optionally with physics
        running (controls stay where the trial left them, so a held object
        stays held)."""
        end = time.perf_counter() + seconds
        while time.perf_counter() < end:
            if physics:
                m, d = self.viewer.m, self.viewer.d
                mujoco.mj_step(m, d)
                self.t_sim += m.opt.timestep
                if self.t_sim < (time.perf_counter() - self.t_wall) * self.speed:
                    continue
            self.sync()
            time.sleep(1 / 60)

    # Trial hooks -------------------------------------------------------
    def on_plan(self, sc, perc, grasps, chosen):
        self.overlay = build_overlay(perc, grasps, chosen)
        if self.viewer is None:
            self.viewer = mujoco.viewer.launch_passive(
                sc.model, sc.data, key_callback=self.key, show_left_ui=False, show_right_ui=False
            )
            with self.viewer.lock():
                self.viewer.cam.lookat[:] = WORKSPACE_CENTER + [0.0, 0.0, 0.15]
                self.viewer.cam.distance = 1.6
                self.viewer.cam.azimuth = 150
                self.viewer.cam.elevation = -28
        n_obj = len(sc.objects) - len(sc.removed)
        self.status = (
            f"{len(perc.clusters)} segment(s) for {n_obj} object(s), {len(grasps)} grasp candidates"
            + ("" if chosen is not None else "  ->  nothing to execute")
        )
        self.t_wall, self.t_sim, self.steps = time.perf_counter(), 0.0, 0
        self.wait((self.pause if not sc.removed else min(self.pause, 1.0)) if chosen is not None else 0.0)
        self.t_wall = time.perf_counter()

    def on_phase(self, name):
        self.status = name

    def on_step(self):
        self.steps += 1
        self.t_sim += self.viewer.m.opt.timestep
        if self.steps % 8:
            return
        ahead = self.t_sim / self.speed - (time.perf_counter() - self.t_wall)
        if ahead > 0:
            time.sleep(ahead)
        self.sync()

    def close(self):
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, nargs="+", default=[0])
    ap.add_argument("--objects", type=int, default=4)
    ap.add_argument("--cameras", type=int, default=3, choices=[1, 2, 3])
    ap.add_argument("--no-noise", action="store_true", help="turn off the D435-like depth noise")
    ap.add_argument("--pose-noise", type=float, default=0.0, help="grasp position error in metres")
    ap.add_argument("--controller", default="servo", choices=["servo", "impedance"],
                    help="impedance: torque control, compliant from the approach onwards")
    ap.add_argument("--force-stop", type=float, default=0.0,
                    help="stop the approach above this contact force in newtons (0 = never)")
    ap.add_argument("--object-set", default="primitive",
                    choices=["primitive", "ycb", "ycb_seen", "ycb_heldout"],
                    help="where random objects come from (ycb needs: python -I scripts/prepare_ycb.py)")
    ap.add_argument("--layout", default="spread", choices=["spread", "pile"],
                    help="spread: objects apart and upright; pile: dropped into a touching heap")
    ap.add_argument("--segmenter", default=None, choices=["euclidean", "convex"],
                    help="default: euclidean for spread, convex for pile")
    ap.add_argument("--clear", action="store_true",
                    help="keep picking, carrying each object to a bin, until the table is clear or no grasp is found")
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed (1 = real time)")
    ap.add_argument("--pause", type=float, default=2.5, help="seconds to show the plan before moving")
    ap.add_argument("--linger", type=float, default=None,
                    help="seconds to keep a finished trial on screen (default: 3, or until closed for the last trial)")
    ap.add_argument("--record", metavar="GIF", default=None,
                    help="also save each trial as a GIF (with several seeds, _seed<N> is added to the name)")
    add_view_args(ap)
    args = ap.parse_args()

    cfg = TrialConfig(n_objects=args.objects, n_cameras=args.cameras,
                      depth_noise=not args.no_noise, pose_noise=args.pose_noise,
                      layout=args.layout,
                      controller=args.controller, force_stop=args.force_stop,
                      object_set=args.object_set,
                      segmenter=args.segmenter or ("convex" if args.layout == "pile" else "euclidean"))
    try:
        for n, seed in enumerate(args.seeds):
            last = n == len(args.seeds) - 1
            w = Watcher(args.speed, args.pause)
            w.header = caption_for(seed, cfg)
            print(f"seed {seed}: sensing and planning...", flush=True)
            hooks = TrialHooks(w.on_plan, w.on_phase, w.on_step)
            rec = None
            if args.record:
                rec = recorder_from_args(args, caption_for(seed, cfg))
                hooks = chain_hooks(rec.hooks(), hooks)
            try:
                r = (run_clearing if args.clear else run_trial)(seed, cfg, hooks)
                if rec is not None:
                    rec.finish(r)
                    root, ext = os.path.splitext(args.record)
                    path = args.record if len(args.seeds) == 1 else f"{root}_seed{seed}{ext or '.gif'}"
                    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
                    rec.save(path, close=False)
                    print(f"seed {seed}: saved {path}", flush=True)
                if args.clear:
                    target = f" ({r.stop_reason})" if r.stop_reason != "cleared" else ""
                    scene = r.scene_objects
                    print(f"seed {seed}: {r.outcome}{target}; {[a.outcome for a in r.attempts]}  scene: {scene}", flush=True)
                else:
                    target = f" ({r.picked or r.target})" if (r.picked or r.target) else ""
                    scene = r.scene_objects
                    print(f"seed {seed}: {r.outcome}{target}  scene: {scene}", flush=True)
                w.status = f"RESULT: {r.outcome}{target}"
                linger = args.linger if args.linger is not None else (float("inf") if last else 3.0)
                w.t_wall, w.t_sim = time.perf_counter(), 0.0
                if w.viewer is not None:
                    w.wait(linger, physics=True)
            except Skip:
                print(f"seed {seed}: skipped", flush=True)
            finally:
                w.close()
                if rec is not None:
                    rec.close()
    except Stop:
        print("window closed", flush=True)


if __name__ == "__main__":
    main()
