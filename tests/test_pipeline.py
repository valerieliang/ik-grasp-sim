import numpy as np
import pytest

from ik_grasp_sim.camera import Cameras, DepthNoise, backproject
from ik_grasp_sim.experiment import wilson
from ik_grasp_sim.grasp import sample_grasps
from ik_grasp_sim.ik import IKSolver
from ik_grasp_sim.perception import Cloud, PerceptionResult, Cluster, euclidean_clusters, estimate_normals, perceive, ransac_plane
from ik_grasp_sim.pick import TrialConfig, run_trial
from ik_grasp_sim.robot import HOME_Q, JOINT_LOWER, JOINT_UPPER
from ik_grasp_sim.scene import CAMERAS, make_scene


@pytest.fixture(scope="module")
def cube_scene():
    return make_scene(1, seed=3, object_names=["cube"])


def test_home_fk_matches_franka(cube_scene):
    # Franka's home pose puts the flange at (0.307, 0, 0.590); TCP is 0.1034 below.
    ik = IKSolver(cube_scene.model)
    p, R = ik.fk(HOME_Q)
    np.testing.assert_allclose(p, [0.307, 0.0, 0.590 - 0.1034], atol=2e-3)
    np.testing.assert_allclose(R[:, 2], [0, 0, -1], atol=1e-3)


def test_ik_round_trip(cube_scene):
    ik = IKSolver(cube_scene.model)
    rng = np.random.default_rng(1)
    ok = 0
    for _ in range(50):
        q = rng.uniform(JOINT_LOWER, JOINT_UPPER)
        p, R = ik.fk(q)
        r = ik.solve(p, R, rng=rng)
        if r.success:
            p2, R2 = ik.fk(r.q)
            assert np.linalg.norm(p2 - p) < 1.5e-3
            assert np.all(r.q >= JOINT_LOWER - 1e-9) and np.all(r.q <= JOINT_UPPER + 1e-9)
            ok += 1
    assert ok >= 45


def test_backprojection_is_exact_without_noise(cube_scene):
    cams = Cameras(cube_scene)
    try:
        frame = cams.capture("cam_front", DepthNoise(enabled=False), np.random.default_rng(0))
    finally:
        cams.close()
    pts, _, seg = backproject(frame)
    cube = pts[seg == cube_scene.obj_geom_ids[0]]
    table = pts[seg == cube_scene.model.geom("table").id]
    assert abs(cube[:, 2].max() - 0.050) < 2e-3
    assert abs(np.median(table[:, 2])) < 1e-3


def test_noise_model_grows_with_range():
    rng = np.random.default_rng(0)
    noise = DepthNoise(edge_dropout=0, random_dropout=0, quantum=1e-6)
    near = noise.apply(np.full((200, 200), 0.5), 600.0, rng) - 0.5
    far = noise.apply(np.full((200, 200), 1.5), 600.0, rng) - 1.5
    assert far.std() / near.std() == pytest.approx(9.0, rel=0.15)


def test_ransac_plane_and_clusters():
    rng = np.random.default_rng(0)
    table = np.column_stack([rng.uniform(0, 1, 3000), rng.uniform(-0.5, 0.5, 3000), rng.normal(0, 0.001, 3000)])
    blob_a = rng.normal([0.3, 0.1, 0.05], 0.01, size=(300, 3))
    blob_b = rng.normal([0.6, -0.2, 0.05], 0.01, size=(300, 3))
    plane = ransac_plane(np.vstack([table, blob_a, blob_b]), rng)
    np.testing.assert_allclose(plane[:3], [0, 0, 1], atol=0.01)
    assert abs(plane[3]) < 0.002
    assert len(euclidean_clusters(np.vstack([blob_a, blob_b]), radius=0.015)) == 2


def _box_cloud(half, step=0.003, faces=("+x", "-x", "+y", "-y", "+z")):
    pts = []
    for f in faces:
        ax = "xyz".index(f[1])
        sign = 1 if f[0] == "+" else -1
        others = [i for i in range(3) if i != ax]
        g = np.meshgrid(*[np.arange(-half[i], half[i] + 1e-9, step) for i in others])
        p = np.zeros((g[0].size, 3))
        p[:, others[0]], p[:, others[1]] = g[0].ravel(), g[1].ravel()
        p[:, ax] = sign * half[ax]
        pts.append(p)
    pts = np.vstack(pts) + [0.5, 0.0, half[2]]
    return pts


def test_antipodal_sampler_needs_both_sides():
    rng = np.random.default_rng(0)
    half = np.array([0.025, 0.025, 0.025])
    table = np.column_stack([rng.uniform(0.3, 0.7, 4000), rng.uniform(-0.2, 0.2, 4000), np.zeros(4000)])
    table = table[np.any(np.abs(table[:, :2] - [0.5, 0.0]) > 0.03, axis=1)]
    plane = np.array([0, 0, 1.0, 0])

    def run(faces):
        box = _box_cloud(half, faces=faces)
        view = box + 1.0 * np.sign(box - [0.5, 0, 0.025])  # a viewpoint outside each face
        cl = Cluster(box, estimate_normals(box, view), np.zeros(len(box), int))
        full = Cloud(np.vstack([table, box]), None, None)
        return sample_grasps(PerceptionResult(full, plane, [cl]), rng)

    both = run(("+x", "-x", "+y", "-y", "+z"))
    assert both, "a fully observed cube should have grasps"
    g = both[0]
    # Closing axis lies along x or y, approach points down.
    assert max(abs(g.rot[0, 1]), abs(g.rot[1, 1])) > 0.95
    assert g.rot[2, 2] < -0.9
    assert abs(g.width - 0.05) < 0.01
    one_side = run(("+x", "+y", "+z"))
    assert not one_side, "no antipodal pair exists when back faces are unseen"


def test_wilson_interval():
    lo, hi = wilson(45, 50)
    assert lo == pytest.approx(0.786, abs=0.002)
    assert hi == pytest.approx(0.957, abs=0.002)
    assert wilson(0, 50)[0] == 0.0


def test_end_to_end_single_object_pick():
    r = run_trial(0, TrialConfig(n_objects=1, n_cameras=3, depth_noise=True))
    assert r.outcome == "success", r
    assert r.lift_height > 0.08


def test_single_view_perception_runs():
    sc = make_scene(2, seed=7)
    cams = Cameras(sc)
    try:
        rng = np.random.default_rng(0)
        pts, view, lab = backproject(cams.capture(CAMERAS[0].name, DepthNoise(), rng), stride=2)
    finally:
        cams.close()
    res = perceive(Cloud(pts, view, lab), rng)
    assert len(res.clusters) == 2


def test_recorder_writes_gif(tmp_path):
    from PIL import Image

    from ik_grasp_sim.recording import Recorder

    rec = Recorder(width=160, height=120, fps=8, caption="test", plan_seconds=0.5, result_seconds=0.5)
    r = run_trial(0, TrialConfig(n_objects=1, n_cameras=3), rec.hooks())
    rec.finish(r)
    path = tmp_path / "clip.gif"
    rec.save(str(path))
    with Image.open(path) as im:
        assert im.size == (160, 120)
        # plan (4) + about 6.2 s of motion at 8 fps + result (4)
        assert im.n_frames > 50
