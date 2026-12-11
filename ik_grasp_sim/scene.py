"""Tabletop scene: Panda on a table, primitive objects, up to three RGB-D cameras.

Milestone 1 uses primitive objects sized like household items (cans, boxes,
bottles, a ball). YCB meshes come in milestone 2.
"""

from dataclasses import dataclass, field

import mujoco
import numpy as np

from .robot import HOME_Q, panda_mjcf

WORLD_GEOM = 'contype="1" conaffinity="3"'

# Workspace region where objects are spawned (table top is z = 0).
SPAWN_X = (0.42, 0.68)
SPAWN_Y = (-0.20, 0.20)
WORKSPACE_CENTER = np.array([0.55, 0.0, 0.0])

IMG_W, IMG_H = 640, 480
FOVY_DEG = 58.0  # vertical FOV of a D435 depth stream at 640x480


@dataclass(frozen=True)
class ObjectSpec:
    name: str
    kind: str  # box | cylinder | sphere
    size: tuple  # MuJoCo half sizes
    mass: float

    @property
    def half_height(self) -> float:
        if self.kind == "box":
            return self.size[2]
        if self.kind == "cylinder":
            return self.size[1]
        return self.size[0]

    @property
    def footprint_radius(self) -> float:
        if self.kind == "box":
            return float(np.hypot(self.size[0], self.size[1]))
        return self.size[0]


CATALOGUE = [
    ObjectSpec("cube", "box", (0.025, 0.025, 0.025), 0.10),
    ObjectSpec("tall_box", "box", (0.020, 0.030, 0.050), 0.15),
    ObjectSpec("flat_box", "box", (0.060, 0.025, 0.018), 0.10),
    ObjectSpec("can", "cylinder", (0.033, 0.060), 0.30),
    ObjectSpec("bottle", "cylinder", (0.025, 0.080), 0.20),
    ObjectSpec("tuna_can", "cylinder", (0.035, 0.025), 0.15),
    ObjectSpec("ball", "sphere", (0.035,), 0.15),
]
CATALOGUE_BY_NAME = {o.name: o for o in CATALOGUE}


@dataclass(frozen=True)
class CameraSpec:
    name: str
    pos: tuple


# Camera 1 looks from across the table; cameras 2 and 3 from the sides.
CAMERAS = [
    CameraSpec("cam_front", (1.20, 0.00, 0.55)),
    CameraSpec("cam_left", (0.60, 0.70, 0.50)),
    CameraSpec("cam_right", (0.60, -0.70, 0.50)),
]


def look_at_xyaxes(pos, target) -> np.ndarray:
    """MuJoCo camera xyaxes for a camera at pos looking at target (z up)."""
    f = np.asarray(target, float) - np.asarray(pos, float)
    f /= np.linalg.norm(f)
    x = np.cross(f, [0.0, 0.0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(x, f)
    return np.concatenate([x, y])


def _object_xml(i: int, spec: ObjectSpec, rgba) -> str:
    size = " ".join(f"{s:.4f}" for s in spec.size)
    rgba_s = " ".join(f"{c:.3f}" for c in rgba)
    extra = 'condim="6" friction="1 0.005 0.0005"' if spec.kind == "sphere" else 'condim="4"'
    return (
        f'    <body name="obj{i}" pos="0 0 {-1 - i}">\n'
        f'      <freejoint name="obj{i}_free"/>\n'
        f'      <geom name="obj{i}" type="{spec.kind}" size="{size}" mass="{spec.mass}" '
        f'rgba="{rgba_s}" {extra} {WORLD_GEOM}/>\n'
        f"    </body>"
    )


def build_xml(objects: list[ObjectSpec], colors) -> str:
    body, act, tendon, equality = panda_mjcf()
    cams = "\n".join(
        f'    <camera name="{c.name}" pos="{c.pos[0]} {c.pos[1]} {c.pos[2]}" fovy="{FOVY_DEG}" '
        f'xyaxes="{" ".join(f"{v:.5f}" for v in look_at_xyaxes(c.pos, WORKSPACE_CENTER))}"/>'
        for c in CAMERAS
    )
    objs = "\n".join(_object_xml(i, o, colors[i]) for i, o in enumerate(objects))
    return f"""<mujoco model="panda_tabletop">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <visual>
    <global offwidth="{IMG_W}" offheight="{IMG_H}"/>
    <map znear="0.01" zfar="10"/>
  </visual>
  <default>
    <joint axis="0 0 1" damping="5" armature="0.1"/>
    <geom solref="0.004 1"/>
  </default>
  <worldbody>
    <light pos="0.5 0 2" dir="0 0 -1" directional="true"/>
    <geom name="floor" type="plane" size="3 3 0.1" pos="0 0 -0.75" rgba="0.3 0.3 0.3 1" {WORLD_GEOM}/>
    <geom name="table" type="box" size="0.6 0.6 0.02" pos="0.5 0 -0.02" rgba="0.75 0.65 0.5 1" friction="0.8 0.005 0.0001" {WORLD_GEOM}/>
{cams}
{body}
{objs}
  </worldbody>
  <tendon>{tendon}
  </tendon>
  <equality>
    {equality}
  </equality>
  <actuator>
{act}
  </actuator>
</mujoco>"""


@dataclass
class Scene:
    model: mujoco.MjModel
    data: mujoco.MjData
    objects: list[ObjectSpec]
    obj_geom_ids: list[int] = field(default_factory=list)
    obj_body_ids: list[int] = field(default_factory=list)
    arm_qpos_adr: np.ndarray = None
    arm_dof_adr: np.ndarray = None
    robot_geom_ids: set = field(default_factory=set)
    finger_pad_ids: tuple = ()
    tcp_site: int = -1

    def obj_pos(self, i: int) -> np.ndarray:
        return self.data.xpos[self.obj_body_ids[i]].copy()


def _sample_layout(objects, rng, max_tries=2000):
    """Non-overlapping xy positions and yaws for the objects."""
    placed = []
    for spec in objects:
        for _ in range(max_tries):
            xy = np.array([rng.uniform(*SPAWN_X), rng.uniform(*SPAWN_Y)])
            ok = all(
                np.linalg.norm(xy - p) > spec.footprint_radius + r + 0.012 for p, r in placed
            )
            if ok:
                placed.append((xy, spec.footprint_radius))
                break
        else:
            raise RuntimeError("could not place objects without overlap")
    yaws = rng.uniform(-np.pi, np.pi, size=len(objects))
    return [p for p, _ in placed], yaws


def make_scene(n_objects: int, seed: int, object_names=None, settle_s: float = 0.6) -> Scene:
    """Build a scene with n random objects (or the named ones), settled on the table."""
    rng = np.random.default_rng(seed)
    if object_names is None:
        idx = rng.choice(len(CATALOGUE), size=n_objects, replace=n_objects > len(CATALOGUE))
        objects = [CATALOGUE[i] for i in idx]
    else:
        objects = [CATALOGUE_BY_NAME[n] for n in object_names]
    colors = [np.append(rng.uniform(0.15, 0.95, size=3), 1.0) for _ in objects]
    model = mujoco.MjModel.from_xml_string(build_xml(objects, colors))
    data = mujoco.MjData(model)

    arm_j = [model.joint(f"joint{i}").id for i in range(1, 8)]
    sc = Scene(model, data, objects)
    sc.arm_qpos_adr = np.array([model.jnt_qposadr[j] for j in arm_j])
    sc.arm_dof_adr = np.array([model.jnt_dofadr[j] for j in arm_j])
    sc.obj_geom_ids = [model.geom(f"obj{i}").id for i in range(len(objects))]
    sc.obj_body_ids = [model.body(f"obj{i}").id for i in range(len(objects))]
    robot_bodies = set()
    for b in range(model.nbody):
        root = b
        while root != 0 and model.body_parentid[root] != 0:
            root = model.body_parentid[root]
        if root == model.body("link0").id:
            robot_bodies.add(b)
    sc.robot_geom_ids = {g for g in range(model.ngeom) if model.geom_bodyid[g] in robot_bodies}
    sc.finger_pad_ids = (model.geom("left_pad").id, model.geom("right_pad").id)
    sc.tcp_site = model.site("tcp").id

    xy, yaws = _sample_layout(objects, rng)
    for i, (spec, p, yaw) in enumerate(zip(objects, xy, yaws)):
        adr = model.jnt_qposadr[model.joint(f"obj{i}_free").id]
        data.qpos[adr : adr + 3] = [p[0], p[1], spec.half_height + 0.003]
        data.qpos[adr + 3 : adr + 7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    data.qpos[sc.arm_qpos_adr] = HOME_Q
    data.ctrl[:7] = HOME_Q
    data.ctrl[7] = 0.04
    for name in ("finger_left", "finger_right"):
        data.qpos[model.jnt_qposadr[model.joint(name).id]] = 0.04
    mujoco.mj_forward(model, data)
    for _ in range(int(settle_s / model.opt.timestep)):
        mujoco.mj_step(model, data)
    return sc
