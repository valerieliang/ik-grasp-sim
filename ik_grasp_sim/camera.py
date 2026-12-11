"""RGB-D rendering, a D435-like depth noise model and back-projection."""

from dataclasses import dataclass

import mujoco
import numpy as np
from scipy import ndimage

from .scene import IMG_H, IMG_W, Scene


@dataclass
class DepthNoise:
    """Approximates Intel RealSense D435 stereo depth error.

    sigma(z) = z^2 * subpixel / (f_px * baseline): axial error grows with the
    square of range. Pixels near depth edges drop out (stereo matching fails on
    occlusion boundaries), a small fraction drop at random, and depth is
    quantised to 1 mm.
    """

    enabled: bool = True
    baseline: float = 0.050
    subpixel: float = 0.08
    edge_threshold: float = 0.02  # depth jump (m) that counts as an edge
    edge_dropout: float = 0.6  # probability an edge-adjacent pixel is lost
    random_dropout: float = 0.005
    quantum: float = 0.001

    def apply(self, depth: np.ndarray, f_px: float, rng: np.random.Generator) -> np.ndarray:
        if not self.enabled:
            return depth
        z = depth.copy()
        sigma = z**2 * self.subpixel / (f_px * self.baseline)
        z = z + rng.normal(size=z.shape) * sigma
        gy, gx = np.gradient(depth)
        edge = np.hypot(gx, gy) > self.edge_threshold
        edge = ndimage.binary_dilation(edge, iterations=1)
        drop = (edge & (rng.random(z.shape) < self.edge_dropout)) | (
            rng.random(z.shape) < self.random_dropout
        )
        z = np.round(z / self.quantum) * self.quantum
        z[drop] = 0.0
        return z


@dataclass
class RGBDFrame:
    rgb: np.ndarray
    depth: np.ndarray  # metres along the optical axis, 0 = invalid
    seg: np.ndarray  # geom id per pixel (-1 = background); ground truth only
    cam_pos: np.ndarray
    cam_mat: np.ndarray  # columns: camera x, y, z axes in world
    f_px: float


def focal_px(model: mujoco.MjModel, cam_id: int) -> float:
    return 0.5 * IMG_H / np.tan(np.deg2rad(model.cam_fovy[cam_id]) / 2)


class Cameras:
    def __init__(self, scene: Scene):
        self.scene = scene
        self.renderer = mujoco.Renderer(scene.model, IMG_H, IMG_W)

    def close(self):
        self.renderer.close()

    def capture(self, cam_name: str, noise: DepthNoise, rng: np.random.Generator) -> RGBDFrame:
        m, d, r = self.scene.model, self.scene.data, self.renderer
        cid = m.camera(cam_name).id
        r.update_scene(d, camera=cam_name)
        rgb = r.render().copy()
        r.enable_depth_rendering()
        r.update_scene(d, camera=cam_name)
        depth = r.render().copy()
        r.disable_depth_rendering()
        r.enable_segmentation_rendering()
        r.update_scene(d, camera=cam_name)
        seg_raw = r.render().copy()
        r.disable_segmentation_rendering()
        seg = np.where(seg_raw[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM), seg_raw[..., 0], -1)
        f = focal_px(m, cid)
        depth[depth > 5.0] = 0.0
        depth = noise.apply(depth, f, rng)
        return RGBDFrame(rgb, depth, seg, d.cam_xpos[cid].copy(), d.cam_xmat[cid].reshape(3, 3).copy(), f)


def backproject(frame: RGBDFrame, stride: int = 1):
    """World-frame points, the camera origin per point, and seg labels."""
    h, w = frame.depth.shape
    v, u = np.mgrid[0:h:stride, 0:w:stride]
    z = frame.depth[::stride, ::stride]
    valid = z > 0
    u, v, z = u[valid], v[valid], z[valid]
    # MuJoCo cameras look down -z with +y up in the image.
    x_c = (u + 0.5 - w / 2) / frame.f_px * z
    y_c = -(v + 0.5 - h / 2) / frame.f_px * z
    p_cam = np.stack([x_c, y_c, -z], axis=1)
    pts = p_cam @ frame.cam_mat.T + frame.cam_pos
    seg = frame.seg[::stride, ::stride][valid]
    return pts, np.broadcast_to(frame.cam_pos, pts.shape).copy(), seg
