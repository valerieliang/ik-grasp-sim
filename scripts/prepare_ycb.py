"""Download 15 YCB objects and convert them for MuJoCo.

    python -I scripts/prepare_ycb.py            # download, extract, convert
    python -I scripts/prepare_ycb.py download   # just the archives
    python -I scripts/prepare_ycb.py convert    # convert already-extracted meshes

(`-I` keeps Python from importing anything from the current directory; the
archives are third-party data.)

Everything lands in data/ycb/ (gitignored):

    raw/<name>.tgz            the downloaded archive
    extracted/<name>/         its contents, one empty directory per archive
    models/<name>/visual.stl      the scanned mesh, recentred on its centre of mass
    models/<name>/part_<k>.stl    convex pieces for collision (CoACD)
    models/<name>/info.json       mass, inertia, stable resting poses, extents
    index.json                    the object list and the seen / held-out split

Source: the Yale-CMU-Berkeley Object and Model Set, "google_16k" scans, from
https://ycb-benchmarks.s3.amazonaws.com. Collision pieces come from CoACD. Masses
are estimates (see MASS_DENSITY): the meshes carry none.
"""

import json
import os
import sys
import tarfile
import urllib.request

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data", "ycb")
URL = "https://ycb-benchmarks.s3.amazonaws.com/data/google/{name}_google_16k.tgz"

# 15 objects that fit the 8 cm hand (cans, boxes, a bottle, fruit, tools, a ball).
# Held-out objects are for the learned-policy comparison later; the split is
# fixed here so every experiment agrees on it.
SEEN = [
    "005_tomato_soup_can", "004_sugar_box", "008_pudding_box", "061_foam_brick",
    "006_mustard_bottle", "011_banana", "014_lemon", "016_pear", "018_plum",
    "040_large_marker",
]
HELD_OUT = [
    "010_potted_meat_can", "009_gelatin_box", "012_strawberry",
    "043_phillips_screwdriver", "056_tennis_ball",
]
OBJECTS = SEEN + HELD_OUT

# The scans are hollow shells for cans and boxes and solid for fruit; one
# density cannot be right for both. 400 kg/m^3 of hull volume with a clamp
# gives 0.05 to 0.5 kg, the right range for these objects.
MASS_DENSITY = 400.0
MASS_RANGE = (0.05, 0.5)
MAX_PARTS = 16
MAX_STABLE_POSES = 6


def path(*p):
    return os.path.normpath(os.path.join(ROOT, *p))


def download():
    os.makedirs(path("raw"), exist_ok=True)
    for name in OBJECTS:
        dest = path("raw", name + ".tgz")
        req = urllib.request.Request(URL.format(name=name), headers={"User-Agent": "python-urllib"})
        with urllib.request.urlopen(req, timeout=120) as r:
            size = int(r.headers["Content-Length"])
            if os.path.exists(dest) and os.path.getsize(dest) == size:
                print(f"have {name} ({size / 1e6:.1f} MB)", flush=True)
                continue
            print(f"downloading {name} ({size / 1e6:.1f} MB)", flush=True)
            with open(dest + ".part", "wb") as f:
                while chunk := r.read(1 << 20):
                    f.write(chunk)
        if os.path.getsize(dest + ".part") != size:
            raise RuntimeError(f"{name}: incomplete download")
        os.replace(dest + ".part", dest)


def extract():
    for name in OBJECTS:
        out = path("extracted", name)
        if os.path.isdir(out) and os.listdir(out):
            continue
        os.makedirs(out, exist_ok=True)
        with tarfile.open(path("raw", name + ".tgz")) as tf:
            tf.extractall(out, filter="data")  # refuses absolute paths, links out of the tree, etc.
        print(f"extracted {name}", flush=True)


def find_mesh(name):
    for dirpath, _, files in os.walk(path("extracted", name)):
        if "nontextured.ply" in files:
            return os.path.join(dirpath, "nontextured.ply")
    raise FileNotFoundError(f"no nontextured.ply under extracted/{name}")


def stable_poses(hull, max_poses):
    """Resting poses of a convex hull on a flat table, centre of mass at the origin.

    A hull face is a stable resting face when the centre of mass projects inside
    it. Coplanar triangles are grouped into one face. Probability is taken
    proportional to face area: a heuristic (the real basin of attraction depends
    on the drop), but it favours the broad faces objects do land on.
    Returns (rotation, probability) pairs; each rotation turns the face's outward
    normal to -z.
    """
    import trimesh

    v, f = hull.vertices, hull.faces
    n = hull.face_normals
    d = np.einsum("ij,ij->i", n, v[f[:, 0]])  # plane offset: n . x = d
    keys = np.round(np.column_stack([n, d]), 3)
    _, group = np.unique(keys, axis=0, return_inverse=True)
    group = group.ravel()
    out = []
    for g in np.unique(group):
        idx = np.flatnonzero(group == g)
        normal, offset = n[idx[0]], d[idx[0]]
        if offset <= 0:
            continue  # the origin is not inside this face's half-space: degenerate
        foot = offset * normal  # projection of the origin onto the face plane
        inside = False
        for t in idx:
            a, b, c = v[f[t]]
            m = np.column_stack([b - a, c - a])
            uv = np.linalg.lstsq(m, foot - a, rcond=None)[0]
            if uv[0] >= -1e-9 and uv[1] >= -1e-9 and uv.sum() <= 1 + 1e-9:
                inside = True
                break
        if not inside:
            continue
        rot = trimesh.geometry.align_vectors(normal, [0, 0, -1])[:3, :3]
        out.append((rot, float(hull.area_faces[idx].sum())))
    out.sort(key=lambda t: -t[1])
    total = sum(a for _, a in out)
    kept = [(r, a / total) for r, a in out if a / total >= 0.03]
    # A near-sphere (tennis ball) has no face above the cutoff: any resting face is as good as another.
    out = (kept or [(r, a / total) for r, a in out])[:max_poses]
    total = sum(a for _, a in out)
    return [(r, a / total) for r, a in out]


def convert_one(name):
    import coacd
    import trimesh

    coacd.set_log_level("error")
    mesh = trimesh.load(find_mesh(name), force="mesh")
    ext = mesh.bounding_box.extents
    if not (0.01 < ext.max() < 0.5):
        raise ValueError(f"{name}: extents {ext} do not look like metres")
    hull = mesh.convex_hull
    # Recentre on the centre of mass (of the hull when the scan is not watertight)
    # so the MuJoCo body frame sits at the COM.
    com = mesh.center_mass if mesh.is_watertight else hull.center_mass
    mesh.apply_translation(-com)
    hull = mesh.convex_hull
    volume = mesh.volume if mesh.is_watertight else hull.volume
    mass = float(np.clip(MASS_DENSITY * abs(volume), *MASS_RANGE))
    # Inertia tensor from the hull at the estimated mass (principal axes handled by MuJoCo's fullinertia).
    hull_i = hull.moment_inertia * (mass / hull.mass if hull.mass > 0 else 1.0)

    # Stable resting poses on a flat table, from the convex hull.
    poses = []
    for rot, prob in stable_poses(hull, MAX_STABLE_POSES):
        v = mesh.vertices @ rot.T
        T = np.eye(4)
        T[:3, :3] = rot
        quat = trimesh.transformations.quaternion_from_matrix(T)  # w x y z
        poses.append({
            "quat": [float(x) for x in quat],
            "z_offset": float(-v[:, 2].min()),
            "footprint": float(np.linalg.norm(v[:, :2], axis=1).max()),
            "height": float(v[:, 2].max() - v[:, 2].min()),
            "prob": prob,
        })
    if not poses:
        raise ValueError(f"{name}: no stable resting pose found")

    out = path("models", name)
    os.makedirs(out, exist_ok=True)
    for f in os.listdir(out):
        os.remove(os.path.join(out, f))
    mesh.export(os.path.join(out, "visual.stl"))
    parts = coacd.run_coacd(
        coacd.Mesh(mesh.vertices, mesh.faces), threshold=0.05, max_convex_hull=MAX_PARTS,
        mcts_iterations=80, seed=0,
    )
    for k, (v, f) in enumerate(parts):
        trimesh.Trimesh(v, f).export(os.path.join(out, f"part_{k}.stl"))
    info = {
        "name": name,
        "n_parts": len(parts),
        "mass": mass,
        "inertia": [[float(x) for x in row] for row in hull_i],
        "extents": [float(x) for x in mesh.bounding_box.extents],
        "min_width": float(mesh.bounding_box_oriented.primitive.extents.min()),
        "bound_radius": float(np.linalg.norm(mesh.vertices, axis=1).max()),
        "stable_poses": poses,
        "watertight": bool(mesh.is_watertight),
    }
    with open(os.path.join(out, "info.json"), "w") as f:
        json.dump(info, f, indent=1)
    print(f"{name}: {len(parts)} parts, mass {mass:.2f} kg, {len(poses)} stable poses, "
          f"extents {np.round(info['extents'], 3)}, min width {info['min_width']:.3f} m", flush=True)


def convert():
    for name in OBJECTS:
        if os.path.exists(path("models", name, "info.json")) and "--force" not in sys.argv:
            print(f"have {name}", flush=True)
            continue
        convert_one(name)
    with open(path("index.json"), "w") as f:
        json.dump({"objects": OBJECTS, "seen": SEEN, "held_out": HELD_OUT}, f, indent=1)


if __name__ == "__main__":
    step = sys.argv[1] if len(sys.argv) > 1 else "all"
    if step in ("all", "download"):
        download()
        extract()
    if step in ("all", "convert"):
        convert()
