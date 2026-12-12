"""Record a pick trial to an animated GIF, offscreen (no window needed).

The clip has three parts:
  1. Plan: the camera orbits the scene while the point cloud, candidate grasps
     and chosen grasp are drawn. When nothing could be planned, it orbits a
     full turn so you can see which sides of the objects the cameras missed.
  2. Pick: the arm moves in real time; the chosen-grasp marker stays until
     the gripper closes.
  3. Result: a short hold on the final state with the outcome in the caption.

Use it through TrialHooks:

    rec = Recorder(caption="seed 3, 1 camera")
    result = run_trial(3, cfg, rec.hooks())
    rec.finish(result)
    rec.save("clip.gif")
"""

from dataclasses import dataclass

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .overlay import build_overlay, draw
from .pick import TrialHooks
from .scene import WORKSPACE_CENTER

OK_GREEN = (90, 220, 120)
FAIL_RED = (255, 110, 100)


@dataclass
class View:
    azimuth: float = 150.0
    elevation: float = -30.0
    distance: float = 1.0
    lookat: tuple = (WORKSPACE_CENTER[0] - 0.03, WORKSPACE_CENTER[1], 0.14)

    def camera(self, azimuth_offset=0.0) -> mujoco.MjvCamera:
        """Camera swung azimuth_offset degrees around the table. The further
        it swings from the default view, the higher it climbs, so a full
        orbit passes over the arm instead of through it."""
        cam = mujoco.MjvCamera()
        cam.lookat[:] = self.lookat
        cam.distance = self.distance
        cam.azimuth = self.azimuth + azimuth_offset
        climb = 0.5 * (1 - np.cos(np.deg2rad(azimuth_offset)))
        cam.elevation = self.elevation + (-75.0 - self.elevation) * climb
        return cam


def chain_hooks(*hooks: TrialHooks) -> TrialHooks:
    """One TrialHooks that calls each of the given ones in order."""

    def fan(name):
        fns = [getattr(h, name) for h in hooks if getattr(h, name)]
        return (lambda *a: [f(*a) for f in fns]) if fns else None

    return TrialHooks(fan("on_plan"), fan("on_phase"), fan("on_step"))


class Recorder:
    def __init__(
        self,
        width: int = 480,
        height: int = 360,
        fps: int = 15,
        view: View | None = None,
        caption: str = "",
        plan_seconds: float = 2.5,
        plan_orbit_deg: float = 60.0,
        fail_orbit_seconds: float = 6.0,
        result_seconds: float = 1.5,
        show_cloud: bool = True,
    ):
        self.w, self.h, self.fps = width, height, fps
        self.view = view or View()
        self.caption = caption
        self.plan_seconds = plan_seconds
        self.plan_orbit_deg = plan_orbit_deg
        self.fail_orbit_seconds = fail_orbit_seconds
        self.result_seconds = result_seconds
        self.show_cloud = show_cloud
        self.frames: list[Image.Image] = []
        self.status = ""
        self.status_colour = (255, 255, 255)
        self.renderer = None
        self.model = self.data = None
        self.overlay = None
        self.show_grasp = True
        self._steps = 0
        self._every = 1
        self._font = ImageFont.load_default(size=max(12, height // 24))

    def hooks(self) -> TrialHooks:
        return TrialHooks(self.on_plan, self.on_phase, self.on_step)

    # Hooks -----------------------------------------------------------------
    def on_plan(self, sc, perc, grasps, chosen):
        self.model, self.data = sc.model, sc.data
        if self.renderer is None:  # a clearing run plans many times in one scene
            self.renderer = mujoco.Renderer(sc.model, self.h, self.w)
        again = bool(self.frames)
        self.show_grasp = True
        self._every = max(1, round(1.0 / (self.fps * sc.model.opt.timestep)))
        self.overlay = build_overlay(perc, grasps, chosen, dot_radius=0.0035)
        self.status = f"{len(perc.clusters)} segment(s), {len(grasps)} grasp candidates"
        if chosen is None:
            seconds, orbit = self.fail_orbit_seconds, 360.0
        elif again:  # later looks in a clearing run: brief, no orbit
            seconds, orbit = min(self.plan_seconds, 1.0), 0.0
        else:
            seconds, orbit = self.plan_seconds, self.plan_orbit_deg
        n = max(1, int(seconds * self.fps))
        for i in range(n):
            # Orbit so that the clip ends at the default view, where the pick plays.
            offset = -orbit * (1 - (i + 1) / n)
            self._frame(offset, cloud=self.show_cloud, grasps=True)

    def on_phase(self, name):
        self.status = name
        if name == "close gripper":
            self.show_grasp = False

    def on_step(self):
        self._steps += 1
        if self._steps % self._every == 0:
            self._frame(0.0, cloud=False, grasps=self.show_grasp)

    def finish(self, result):
        """Record the hold on the final state with the outcome."""
        if self.renderer is None:
            return
        picked = result.picked or result.target
        self.status = f"RESULT: {result.outcome}" + (f" ({picked})" if picked else "")
        self.status_colour = OK_GREEN if result.outcome in ("success", "cleared") else FAIL_RED
        for _ in range(int(self.result_seconds * self.fps)):
            for _ in range(self._every):
                mujoco.mj_step(self.model, self.data)
            self._frame(0.0, cloud=result.outcome not in ("success", "cleared"), grasps=False)

    # Rendering -------------------------------------------------------------
    def _frame(self, azimuth_offset, cloud, grasps):
        r = self.renderer
        r.update_scene(self.data, camera=self.view.camera(azimuth_offset))
        specs = (self.overlay.cloud if cloud else []) + (self.overlay.grasps if grasps else [])
        draw(r.scene, specs)
        img = Image.fromarray(r.render())
        self._caption(img)
        self.frames.append(img)

    def _caption(self, img):
        d = ImageDraw.Draw(img, "RGBA")
        line = self._font.size + 4
        d.rectangle([0, 0, self.w, 2 * line + 6], fill=(0, 0, 0, 150))
        d.text((8, 4), self.caption, font=self._font, fill=(230, 230, 230))
        d.text((8, 4 + line), self.status, font=self._font, fill=self.status_colour)

    # Output ----------------------------------------------------------------
    def save(self, path: str, close: bool = True):
        """Write the GIF. close=False keeps the GL renderer alive; the live
        viewer needs that, since freeing an offscreen context while the
        viewer's window is open crashes MuJoCo on Windows."""
        if not self.frames:
            raise RuntimeError("nothing recorded")
        # One palette for the whole clip avoids colour flicker between frames.
        sample = self.frames[:: max(1, len(self.frames) // 12)]
        strip = Image.new("RGB", (self.w, self.h * len(sample)))
        for i, f in enumerate(sample):
            strip.paste(f, (0, i * self.h))
        palette = strip.quantize(colors=255, method=Image.Quantize.MEDIANCUT)
        frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in self.frames]
        frames[0].save(
            path, save_all=True, append_images=frames[1:], duration=round(1000 / self.fps),
            loop=0, optimize=True, disposal=1,
        )
        if close:
            self.close()

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
