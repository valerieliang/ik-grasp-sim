"""Tabletop scene: Panda on a table, objects, up to three RGB-D cameras.

Objects come from two catalogues: seven primitives sized like household items
(cans, boxes, bottles, a ball), and 15 YCB scans prepared by
scripts/prepare_ycb.py. A mesh object is drawn from its scanned mesh (so the
depth cameras see the real shape) and collides as a set of convex pieces.
"""

import functools
import json
import os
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


YCB_ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data", "ycb")
_IDENTITY_QUAT = np.array([1.0, 0.0, 0.0, 0.0])


@dataclass(frozen=True)
class MeshInfo:
    """A prepared mesh object (see scripts/prepare_ycb.py). The body frame is
    the centre of mass."""

    directory: str
    n_parts: int
    inertia: tuple  # 3x3 about the centre of mass, row-major
    poses: tuple  # stable resting poses: ((w, x, y, z), z_offset, footprint, probability)
    bound_radius: float
    min_width: float


@dataclass(frozen=True)
class ObjectSpec:
    name: str
    kind: str  # box | cylinder | sphere | mesh
    size: tuple  # MuJoCo half sizes (half extents for a mesh)
    mass: float
    mesh: MeshInfo | None = None

    @property
    def half_height(self) -> float:
        if self.kind == "box":
            return self.size[2]
        if self.kind == "cylinder":
            return self.size[1]
        return self.size[0]

    @property
    def footprint_radius(self) -> float:
        """Horizontal radius used to keep spread objects apart (the widest resting pose)."""
        if self.mesh is not None:
            return max(p[2] for p in self.mesh.poses)
        if self.kind == "box":
            return float(np.hypot(self.size[0], self.size[1]))
        return self.size[0]

    @property
    def bound_radius(self) -> float:
        """Radius of a sphere around the body origin that contains the object."""
        return self.mesh.bound_radius if self.mesh is not None else max(self.size)

    def rest_pose(self, rng) -> tuple[np.ndarray, float]:
        """(orientation w x y z, height of the origin above the table) when the
        object rests on the table. Primitives are upright and use no randomness."""
        if self.mesh is None:
            return _IDENTITY_QUAT, self.half_height
        poses = self.mesh.poses
        k = rng.choice(len(poses), p=[p[3] for p in poses])
        return np.array(poses[k][0]), poses[k][1]


CATALOGUE = [
    ObjectSpec("cube", "box", (0.025, 0.025, 0.025), 0.10),
    ObjectSpec("tall_box", "box", (0.020, 0.030, 0.050), 0.15),
    ObjectSpec("flat_box", "box", (0.060, 0.025, 0.018), 0.10),
    ObjectSpec("can", "cylinder", (0.033, 0.060), 0.30),
    ObjectSpec("bottle", "cylinder", (0.025, 0.080), 0.20),
    ObjectSpec("tuna_can", "cylinder", (0.035, 0.025), 0.15),
    ObjectSpec("ball", "sphere", (0.035,), 0.15),
]
# Wide enough that the 8 cm hand cannot grasp it: scenery for layout="pillars".
PILLAR = ObjectSpec("pillar", "box", (0.07, 0.07, 0.14), 3.0)
PILLAR_XY = ((0.52, -0.13), (0.52, 0.13))
PILLAR_SPAWN_X = (0.66, 0.72)  # graspable objects sit behind the pillars
CATALOGUE_BY_NAME = {o.name: o for o in CATALOGUE + [PILLAR]}


@functools.lru_cache(maxsize=1)
def load_ycb(root: str = YCB_ROOT) -> tuple[dict, dict]:
    """The prepared YCB objects as {name: ObjectSpec}, and the index (seen / held-out split)."""
    index_path = os.path.join(root, "index.json")
    if not os.path.exists(index_path):
        raise FileNotFoundError(f"{index_path} not found: run  python -I scripts/prepare_ycb.py")
    with open(index_path) as f:
        index = json.load(f)
    specs = {}
    for name in index["objects"]:
        directory = os.path.abspath(os.path.join(root, "models", name)).replace("\\", "/")
        with open(os.path.join(directory, "info.json")) as f:
            info = json.load(f)
        mesh = MeshInfo(
            directory=directory,
            n_parts=info["n_parts"],
            inertia=tuple(x for row in info["inertia"] for x in row),
            poses=tuple((tuple(p["quat"]), p["z_offset"], p["footprint"], p["prob"]) for p in info["stable_poses"]),
            bound_radius=info["bound_radius"],
            min_width=info["min_width"],
        )
        specs[name] = ObjectSpec(name, "mesh", tuple(e / 2 for e in info["extents"]), info["mass"], mesh)
    return specs, index


CATALOGUE_NAMES = ("primitive", "ycb", "ycb_seen", "ycb_heldout", "ycb_demo")
# Too thin for the classical stack to pick (0 of 20), so it cannot demonstrate it.
NOT_DEMONSTRABLE = ("040_large_marker",)


def catalogue(name: str) -> list[ObjectSpec]:
    """Objects to draw scenes from: "primitive", "ycb", "ycb_seen", "ycb_heldout", or
    "ycb_demo" (the seen ones the classical stack can demonstrate)."""
    if name == "primitive":
        return CATALOGUE
    if name not in CATALOGUE_NAMES:
        raise ValueError(f"unknown object set {name!r}; choose from {CATALOGUE_NAMES}")
    specs, index = load_ycb()
    names = {"ycb": index["objects"], "ycb_seen": index["seen"], "ycb_heldout": index["held_out"],
             "ycb_demo": [n for n in index["seen"] if n not in NOT_DEMONSTRABLE]}[name]
    return [specs[n] for n in names]


def find_object(name: str) -> ObjectSpec:
    if name in CATALOGUE_BY_NAME:
        return CATALOGUE_BY_NAME[name]
    return load_ycb()[0][name]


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


def _mesh_assets(objects: list[ObjectSpec]) -> str:
    """<asset> block: each distinct mesh object contributes its visual mesh and convex parts."""
    lines, seen = [], set()
    for spec in objects:
        if spec.mesh is None or spec.name in seen:
            continue
        seen.add(spec.name)
        d = spec.mesh.directory
        lines.append(f'    <mesh name="{spec.name}_vis" file="{d}/visual.stl"/>')
        lines += [f'    <mesh name="{spec.name}_p{k}" file="{d}/part_{k}.stl"/>' for k in range(spec.mesh.n_parts)]
    return "  <asset>\n" + "\n".join(lines) + "\n  </asset>\n" if lines else ""


def _mesh_object_xml(i: int, spec: ObjectSpec, rgba_s: str) -> str:
    m = spec.mesh
    I = m.inertia
    # The scan is drawn (group 1, no collision) so cameras see the true shape;
    # convex pieces (group 3, hidden) do the colliding. Explicit inertia on the
    # body overrides whatever the geoms would give.
    parts = "\n".join(
        f'      <geom name="obj{i}_p{k}" type="mesh" mesh="{spec.name}_p{k}" group="3" '
        f'condim="6" friction="1 0.005 0.003" {WORLD_GEOM}/>'
        for k in range(m.n_parts)
    )
    return (
        f'    <body name="obj{i}" pos="0 0 {-1 - i}">\n'
        f'      <freejoint name="obj{i}_free"/>\n'
        f'      <inertial pos="0 0 0" mass="{spec.mass}" '
        f'fullinertia="{I[0]:.6e} {I[4]:.6e} {I[8]:.6e} {I[1]:.6e} {I[2]:.6e} {I[5]:.6e}"/>\n'
        f'      <geom name="obj{i}" type="mesh" mesh="{spec.name}_vis" rgba="{rgba_s}" '
        f'contype="0" conaffinity="0" group="1"/>\n'
        f"{parts}\n"
        f"    </body>"
    )


def _object_xml(i: int, spec: ObjectSpec, rgba) -> str:
    size = " ".join(f"{s:.4f}" for s in spec.size)
    rgba_s = " ".join(f"{c:.3f}" for c in rgba)
    if spec.mesh is not None:
        return _mesh_object_xml(i, spec, rgba_s)
    # Round objects get rolling resistance (3 mm, like a cloth-covered table);
    # without it a can on its side rolls off the table.
    extra = 'condim="6" friction="1 0.005 0.003"' if spec.kind != "box" else 'condim="4"'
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
{_mesh_assets(objects)}  <worldbody>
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
    obj_geom_ids: list[int] = field(default_factory=list)  # the drawn geom of each object (cloud labels)
    obj_geom_sets: list[set] = field(default_factory=list)  # every geom of each object (contacts)
    obj_body_ids: list[int] = field(default_factory=list)
    removed: set = field(default_factory=set)  # objects carried to the bin (see pick.run_clearing)
    arm_qpos_adr: np.ndarray = None
    arm_dof_adr: np.ndarray = None
    robot_geom_ids: set = field(default_factory=set)
    finger_pad_ids: tuple = ()
    tcp_site: int = -1

    def obj_pos(self, i: int) -> np.ndarray:
        return self.data.xpos[self.obj_body_ids[i]].copy()


def _sample_layout(objects, rng, max_tries=2000, restarts=50, x_range=SPAWN_X):
    """Non-overlapping xy positions and yaws for the objects.

    Objects are placed one at a time, which can leave no room for the last
    ones; then the whole layout starts again. A layout that succeeds first
    time uses the same random numbers as before restarts existed.
    """
    for _ in range(restarts):
        placed = []
        for spec in objects:
            for _ in range(max_tries):
                xy = np.array([rng.uniform(*x_range), rng.uniform(*SPAWN_Y)])
                ok = all(
                    np.linalg.norm(xy - p) > spec.footprint_radius + r + 0.012 for p, r in placed
                )
                if ok:
                    placed.append((xy, spec.footprint_radius))
                    break
            else:
                break  # this object did not fit: start the layout again
        if len(placed) == len(objects):
            yaws = rng.uniform(-np.pi, np.pi, size=len(objects))
            return [p for p, _ in placed], yaws
    raise RuntimeError("could not place objects without overlap")


def _random_quat(rng):
    """Uniform random rotation (Shoemake)."""
    u1, u2, u3 = rng.random(3)
    return np.array([
        np.sqrt(u1) * np.cos(2 * np.pi * u3),
        np.sqrt(1 - u1) * np.sin(2 * np.pi * u2),
        np.sqrt(1 - u1) * np.cos(2 * np.pi * u2),
        np.sqrt(u1) * np.sin(2 * np.pi * u3),
    ])


PILE_RADIUS = 0.06  # objects are dropped within this radius of the pile centre


SETTLED_SPEED = 0.005  # m/s: objects slower than this count as at rest
PILE_DROP_S = 0.5  # settle time after each object is dropped
PILE_LIN_DAMPING = 1.5  # N s/m on object translation while the pile forms
PILE_ROT_DAMPING = 0.003  # N m s/rad on object rotation while the pile forms


def _drop_pile(sc: "Scene", rng):
    """Drop objects one at a time onto a growing pile.

    Each object is released just above the current top of the pile with a
    random orientation. Velocity damping on the objects stands in for dropping
    into a bin: without it, cylinders and balls roll off the table. The damping
    is removed before the scene is returned.
    """
    m, d = sc.model, sc.data
    centre = np.array([rng.uniform(SPAWN_X[0] + 0.05, SPAWN_X[1] - 0.05),
                       rng.uniform(SPAWN_Y[0] + 0.05, SPAWN_Y[1] - 0.05)])
    adrs = [m.jnt_qposadr[m.joint(f"obj{i}_free").id] for i in range(len(sc.objects))]
    dofs = [m.jnt_dofadr[m.joint(f"obj{i}_free").id] for i in range(len(sc.objects))]
    saved = m.dof_damping.copy()
    for da in dofs:
        m.dof_damping[da : da + 3] = PILE_LIN_DAMPING
        m.dof_damping[da + 3 : da + 6] = PILE_ROT_DAMPING
    # Park every object on the floor far from the table until its turn.
    for i, spec in enumerate(sc.objects):
        r = spec.bound_radius
        d.qpos[adrs[i] : adrs[i] + 3] = [3.0 + 0.3 * i, 3.0, -0.75 + r + 0.01]
        d.qpos[adrs[i] + 3 : adrs[i] + 7] = [1, 0, 0, 0]
    d.qvel[:] = 0
    placed = []
    for i, spec in enumerate(sc.objects):
        r = spec.bound_radius
        top = max((sc.obj_pos(j)[2] + sc.objects[j].bound_radius for j in placed), default=0.0)
        ang, rad = rng.uniform(0, 2 * np.pi), PILE_RADIUS * np.sqrt(rng.random())
        d.qpos[adrs[i] : adrs[i] + 3] = [centre[0] + rad * np.cos(ang), centre[1] + rad * np.sin(ang), top + r + 0.01]
        d.qpos[adrs[i] + 3 : adrs[i] + 7] = _random_quat(rng)
        d.qvel[dofs[i] : dofs[i] + 6] = 0
        mujoco.mj_forward(m, d)
        for _ in range(int(PILE_DROP_S / m.opt.timestep)):
            mujoco.mj_step(m, d)
        placed.append(i)
    m.dof_damping[:] = saved


def make_scene(
    n_objects: int,
    seed: int,
    object_names=None,
    settle_s: float | None = None,
    layout: str = "spread",
    object_set: str = "primitive",
) -> Scene:
    """Build a scene with n random objects (or the named ones), settled on the table.

    layout="spread": upright objects at random non-overlapping positions.
    layout="pile": objects dropped one above another, in random orientations,
    within PILE_RADIUS of a random centre, so they land touching, leaning on
    and partly hiding each other.

    layout="pillars": like "spread", but behind two pillars (tall, wide blocks the
    hand cannot grasp) that stand between the robot and the objects, so the
    straight way to an object can run through them. The pillars come first in
    `objects` and are extra to n_objects.

    object_set picks the catalogue random objects come from (see `catalogue`).
    """
    if layout not in ("spread", "pile", "pillars"):
        raise ValueError(f"unknown layout {layout!r}")
    if settle_s is None:
        settle_s = 0.5 if layout == "pile" else 0.6
    rng = np.random.default_rng(seed)
    if object_names is None:
        pool = catalogue(object_set)
        idx = rng.choice(len(pool), size=n_objects, replace=n_objects > len(pool))
        objects = [pool[i] for i in idx]
    else:
        objects = [find_object(n) for n in object_names]
    if layout == "pillars":
        objects = [PILLAR, PILLAR] + objects
    colors = [np.append(rng.uniform(0.15, 0.95, size=3), 1.0) for _ in objects]
    model = mujoco.MjModel.from_xml_string(build_xml(objects, colors))
    data = mujoco.MjData(model)

    arm_j = [model.joint(f"joint{i}").id for i in range(1, 8)]
    sc = Scene(model, data, objects)
    sc.arm_qpos_adr = np.array([model.jnt_qposadr[j] for j in arm_j])
    sc.arm_dof_adr = np.array([model.jnt_dofadr[j] for j in arm_j])
    sc.obj_geom_ids = [model.geom(f"obj{i}").id for i in range(len(objects))]
    sc.obj_body_ids = [model.body(f"obj{i}").id for i in range(len(objects))]
    sc.obj_geom_sets = [
        {g for g in range(model.ngeom) if model.geom_bodyid[g] == b} for b in sc.obj_body_ids
    ]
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

    data.qpos[sc.arm_qpos_adr] = HOME_Q
    data.ctrl[:7] = HOME_Q
    data.ctrl[7] = 0.04
    for name in ("finger_left", "finger_right"):
        data.qpos[model.jnt_qposadr[model.joint(name).id]] = 0.04
    if layout in ("spread", "pillars"):
        if layout == "pillars":
            xy, yaws = _sample_layout(objects[2:], rng, x_range=PILLAR_SPAWN_X)
            xy = [np.array(p) for p in PILLAR_XY] + list(xy)
            yaws = np.concatenate([[0.0, 0.0], yaws])
        else:
            xy, yaws = _sample_layout(objects, rng)
        for i, (spec, p, yaw) in enumerate(zip(objects, xy, yaws)):
            adr = model.jnt_qposadr[model.joint(f"obj{i}_free").id]
            q_rest, z_off = spec.rest_pose(rng)
            q_yaw = np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
            quat = np.zeros(4)
            mujoco.mju_mulQuat(quat, q_yaw, q_rest)
            data.qpos[adr : adr + 3] = [p[0], p[1], z_off + 0.003]
            data.qpos[adr + 3 : adr + 7] = quat
    else:
        _drop_pile(sc, rng)
    mujoco.mj_forward(model, data)
    for _ in range(int(settle_s / model.opt.timestep)):
        mujoco.mj_step(model, data)
    # Then wait (up to 3 s) until no object is still sliding or rolling, so the
    # cameras see the scene the robot will act on.
    obj_dofs = [model.jnt_dofadr[model.joint(f"obj{i}_free").id] for i in range(len(objects))]
    for _ in range(int(3.0 / model.opt.timestep)):
        if max(np.abs(data.qvel[a : a + 3]).max() for a in obj_dofs) < SETTLED_SPEED:
            break
        mujoco.mj_step(model, data)
    return sc
