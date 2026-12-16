import mujoco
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


def test_pile_layout_settles_touching_and_on_table():
    import mujoco

    sc = make_scene(8, seed=5, layout="pile")
    pos = np.array([sc.obj_pos(i) for i in range(8)])
    assert (pos[:, 2] > 0).all(), "every object should be on the table"
    og = set(sc.obj_geom_ids)
    touching = {frozenset((c.geom1, c.geom2)) for c in sc.data.contact[: sc.data.ncon]
                if c.geom1 in og and c.geom2 in og}
    assert len(touching) >= 2
    for _ in range(500):
        mujoco.mj_step(sc.model, sc.data)
    drift = np.linalg.norm(np.array([sc.obj_pos(i) for i in range(8)]) - pos, axis=1).max()
    assert drift < 0.01, "the pile should be at rest when the cameras capture it"


def _face(axis, sign, lo, hi, step=0.004):
    """Grid of points on an axis-aligned face, with its exact outward normal."""
    others = [i for i in range(3) if i != axis]
    g = np.meshgrid(*[np.arange(lo[i], hi[i] + 1e-9, step) for i in others])
    p = np.zeros((g[0].size, 3))
    p[:, others[0]], p[:, others[1]] = g[0].ravel(), g[1].ravel()
    p[:, axis] = hi[axis] if sign > 0 else lo[axis]
    n = np.zeros_like(p)
    n[:, axis] = sign
    return p, n


def test_convex_segments_split_touching_objects_but_not_box_edges():
    from ik_grasp_sim.perception import convex_segments

    # A 6 cm cube touching a 3 cm tall box on its +x side. The cube's +x face
    # rises above the box top: a concave crease. Box edges are convex. The box
    # is set back 1 cm in y: flush, coplanar side faces would read as one
    # smooth surface and merge (a known limit of segmenting by shape alone).
    a_lo, a_hi = np.array([0.0, 0.0, 0.0]), np.array([0.06, 0.06, 0.06])
    b_lo, b_hi = np.array([0.06, 0.01, 0.0]), np.array([0.12, 0.05, 0.03])
    faces = [_face(2, 1, a_lo, a_hi), _face(0, -1, a_lo, a_hi), _face(1, -1, a_lo, a_hi),
             _face(0, 1, np.array([0.0, 0.0, 0.03]), a_hi),  # visible part of the cube's +x face
             _face(2, 1, b_lo, b_hi), _face(0, 1, b_lo, b_hi), _face(1, -1, b_lo, b_hi)]
    pts = np.vstack([f[0] for f in faces])
    nrm = np.vstack([f[1] for f in faces])
    is_cube = np.concatenate([np.full(len(f[0]), k < 4) for k, f in enumerate(faces)])
    pts, idx = np.unique(np.round(pts, 6), axis=0, return_index=True)
    nrm, is_cube = nrm[idx], is_cube[idx]
    assert len(euclidean_clusters(pts)) == 1
    segs = convex_segments(pts, nrm, min_size=10)
    assert len(segs) == 2
    for s in segs:
        assert is_cube[s].all() or (~is_cube[s]).all(), "a segment mixes the two objects"


# ---- YCB mesh objects (need data/ycb: python -I scripts/prepare_ycb.py) ----

def _ycb_or_skip():
    import os

    import pytest

    from ik_grasp_sim.scene import YCB_ROOT

    if not os.path.exists(os.path.join(YCB_ROOT, "index.json")):
        pytest.skip("YCB meshes not prepared")


def test_ycb_scene_settles_upright_on_table_and_is_seen_by_cameras():
    _ycb_or_skip()
    import mujoco

    from ik_grasp_sim.camera import Cameras
    from ik_grasp_sim.scene import make_scene

    sc = make_scene(3, seed=5, object_set="ycb")
    assert all(o.mesh is not None for o in sc.objects)
    for i, spec in enumerate(sc.objects):
        p = sc.obj_pos(i)
        # at rest on the table: origin height is one of the stable-pose heights (within 5 mm)
        heights = [pose[1] for pose in spec.mesh.poses]
        assert min(abs(p[2] - h) for h in heights) < 0.005, (spec.name, p[2], heights)
        dof = sc.model.body_dofadr[sc.obj_body_ids[i]]
        assert np.abs(sc.data.qvel[dof : dof + 6]).max() < 0.05
    # the drawn mesh geom (not the hidden collision parts) is what the cameras label
    frame = Cameras(sc).capture("cam_front", DepthNoise(enabled=False), np.random.default_rng(0))
    seen = set(np.unique(frame.seg)) & set(sc.obj_geom_ids)
    assert seen, "no object visible to the camera"
    assert not (set(np.unique(frame.seg)) & {g for s in sc.obj_geom_sets for g in s - set(sc.obj_geom_ids)})
    assert mujoco.mj_name2id(sc.model, mujoco.mjtObj.mjOBJ_GEOM, "obj0_p0") >= 0


def test_ycb_single_object_pick_runs_end_to_end():
    _ycb_or_skip()
    from ik_grasp_sim.pick import TrialConfig, run_trial

    res = run_trial(2000, TrialConfig(n_objects=1, n_cameras=3, object_set="ycb", object_names=("005_tomato_soup_can",)))
    assert res.outcome == "success", res.outcome


def test_clearing_run_empties_the_table():
    from ik_grasp_sim.pick import run_clearing

    r = run_clearing(0, TrialConfig(n_objects=3, n_cameras=3))
    assert r.outcome == "cleared" and r.binned == 3 and r.left == 0 and r.lost == 0
    assert [a.outcome for a in r.attempts] == ["success"] * 3
    assert len({a.picked for a in r.attempts}) == 3  # three different objects


# Milestone 3: collision-checked motion planning


def test_collision_checker_sees_clutter_and_the_table():
    from ik_grasp_sim.planning import ArmCollisionChecker

    sc = make_scene(1, seed=3, object_names=["cube"])
    # A cloud of points in front of the home hand blocks it; an empty cloud does not.
    from ik_grasp_sim.ik import IKSolver

    tcp, _ = IKSolver(sc.model).fk(HOME_Q)
    block = tcp + np.random.default_rng(0).uniform(-0.02, 0.02, size=(200, 3))
    assert ArmCollisionChecker(sc, np.zeros((0, 3)), table_margin=0.01).free(HOME_Q)
    assert not ArmCollisionChecker(sc, block).free(HOME_Q)
    # Reaching straight down to the table is rejected by the table check.
    low = HOME_Q.copy()
    low[1] = 1.2
    assert not ArmCollisionChecker(sc, np.zeros((0, 3)), table_margin=0.01).free(low)


def test_rrt_connect_routes_around_a_blob_the_straight_line_hits():
    from ik_grasp_sim.ik import IKSolver
    from ik_grasp_sim.planning import ArmCollisionChecker, plan_motion

    sc = make_scene(1, seed=3, object_names=["cube"])
    start = HOME_Q.copy()
    goal = HOME_Q.copy()
    goal[0] = 2.2  # swing the arm sideways about the base
    mid_tcp, _ = IKSolver(sc.model).fk((start + goal) / 2)
    ball = mid_tcp + np.random.default_rng(0).normal(scale=0.015, size=(300, 3))
    checker = ArmCollisionChecker(sc, ball, margin=0.01, table_margin=None)
    assert checker.free(start) and checker.free(goal)
    assert not checker.edge_free(start, goal), "the straight line should be blocked"
    path, stats = plan_motion(start, goal, checker, np.random.default_rng(0), "rrt_connect", max_time=10)
    assert path is not None and stats.ok and len(path) > 2
    assert checker.path_free(path)
    assert np.allclose(path[0], start) and np.allclose(path[-1], goal)


def test_pillars_scene_and_checked_planners_run_end_to_end():
    sc = make_scene(2, seed=3, layout="pillars")
    assert [o.name for o in sc.objects[:2]] == ["pillar", "pillar"]
    for planner in ("straight_checked", "rrt_connect"):
        r = run_trial(1001, TrialConfig(n_objects=3, layout="pillars", planner=planner))
        assert r.outcome == "success", (planner, r.outcome)
        assert r.plan_ok and r.t_plan > 0
    r = run_trial(1001, TrialConfig(n_objects=3, layout="pillars"))
    assert r.planner == "straight" and not r.plan_ok


def test_planners_do_not_change_an_easy_pick():
    base = run_trial(0, TrialConfig(n_objects=1, n_cameras=3))
    r = run_trial(0, TrialConfig(n_objects=1, n_cameras=3, planner="rrt_connect"))
    assert base.outcome == r.outcome == "success"


def test_ompl_reference_planner_finds_a_collision_free_path():
    from ik_grasp_sim.ik import IKSolver
    from ik_grasp_sim.planning import ArmCollisionChecker, ompl_available, plan_motion

    if not ompl_available():
        pytest.skip("OMPL bindings not installed (no Windows wheel)")
    sc = make_scene(1, seed=3, object_names=["cube"])
    goal = HOME_Q.copy()
    goal[0] = 2.2
    mid_tcp, _ = IKSolver(sc.model).fk((HOME_Q + goal) / 2)
    ball = mid_tcp + np.random.default_rng(0).normal(scale=0.015, size=(300, 3))
    checker = ArmCollisionChecker(sc, ball, margin=0.01, table_margin=None)
    path, stats = plan_motion(HOME_Q, goal, checker, np.random.default_rng(0), "ompl", max_time=10)
    assert path is not None and stats.ok
    assert checker.path_free(path)
    assert np.allclose(path[0], HOME_Q) and np.allclose(path[-1], goal)


# Milestone 4: torque control, Cartesian impedance and force stop


def _reach(controller, compliant):
    """Move from home to a pose 29 cm away; return (worst joint error, final TCP error in m)."""
    from ik_grasp_sim.pick import Executor

    sc = make_scene(1, seed=3, object_names=["cube"])
    ik = IKSolver(sc.model)
    tcp, rot = ik.fk(HOME_Q)
    goal = ik.solve(tcp + np.array([0.15, 0.15, -0.2]), rot).q
    ex = Executor(sc, controller=controller)
    ex.arm.set_compliant(compliant)
    errors = []
    ex.move([HOME_Q, goal], 2.0, 0.04,
            lambda: errors.append(np.abs(sc.data.qpos[sc.arm_qpos_adr] - ex.arm.q_des).max()))
    ex.hold(1.0, 0.04)
    return max(errors), np.linalg.norm(ik.fk(sc.data.qpos[sc.arm_qpos_adr])[0] - ik.fk(goal)[0])


def test_torque_control_tracks_a_reference():
    worst, final = _reach("impedance", compliant=False)
    assert worst < 0.01 and final < 1e-3, (worst, final)
    worst, final = _reach("impedance", compliant=True)
    assert worst < 0.1 and final < 3e-3, (worst, final)


def test_impedance_gives_way_where_the_servo_holds():
    """Push sideways on the hand: the compliant arm yields like its spring, the servo does not."""
    from ik_grasp_sim.control import STIFFNESS, make_arm

    moved = {}
    for name in ("servo", "impedance"):
        sc = make_scene(1, seed=3, object_names=["cube"])
        arm = make_arm(name, sc)
        arm.set_compliant(True)
        hand = sc.model.body("hand").id
        start = sc.data.site_xpos[sc.tcp_site].copy()
        sideways = sc.data.site_xmat[sc.tcp_site].reshape(3, 3)[:, 1].copy()
        for _ in range(1500):
            sc.data.xfrc_applied[hand, :3] = 5.0 * sideways
            arm.command(HOME_Q)
            mujoco.mj_step(sc.model, sc.data)
        moved[name] = float((sc.data.site_xpos[sc.tcp_site] - start) @ sideways)
    assert moved["servo"] < 0.005, moved
    assert 0.3 * 5.0 / STIFFNESS[1] < moved["impedance"] < 2 * 5.0 / STIFFNESS[1], moved


def test_force_stop_ends_a_descent_into_the_table():
    from ik_grasp_sim.control import contact_force
    from ik_grasp_sim.pick import Executor

    for controller in ("servo", "impedance"):
        sc = make_scene(1, seed=3, object_names=["cube"])
        ik = IKSolver(sc.model)
        down = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])
        above = ik.solve(np.array([0.45, -0.3, 0.10]), down).q
        below = ik.solve(np.array([0.45, -0.3, -0.05]), down, q_seed=above).q
        ex = Executor(sc, controller=controller)
        ex.move([HOME_Q, above], 2.0, 0.04)
        assert contact_force(sc) == 0
        ex.arm.set_compliant(True)
        assert ex.move([above, below], 1.5, 0.04, stop_force=20.0), controller
        assert ik.fk(sc.data.qpos[sc.arm_qpos_adr])[0][2] > -0.02, controller
        ex.hold(0.5, 0.04)
        assert contact_force(sc) < 40.0, controller


@pytest.mark.parametrize("force_stop", [0.0, 20.0])
def test_impedance_pick_succeeds_and_starts_from_the_same_scene(force_stop):
    res = run_trial(0, TrialConfig(n_objects=1, n_cameras=3, controller="impedance", force_stop=force_stop))
    base = run_trial(0, TrialConfig(n_objects=1, n_cameras=3))
    assert res.outcome == base.outcome == "success"
    assert res.grasp_score == base.grasp_score and not res.stopped_early
    assert res.controller == "impedance" and res.force_stop == force_stop


def test_target_query_asks_for_one_object_and_only_counts_that_one():
    base = dict(n_objects=4, n_cameras=3, target_query=True)
    r = run_trial(0, TrialConfig(**base))
    assert r.goal in r.scene_objects.split("+")
    assert r.query_hit and r.goal_segmented and r.goal_points > 0
    if r.outcome == "success":
        assert r.picked == r.goal
    # The same seed asks for the same object whatever the segmenter.
    assert run_trial(0, TrialConfig(segmenter="oracle", **base)).goal == r.goal


def test_target_query_radius_zero_leaves_no_grasp():
    r = run_trial(0, TrialConfig(n_objects=4, target_query=True, query_radius=0.0))
    assert r.outcome == "no_grasp" and r.n_goal_grasps == 0


def test_retrieve_returns_the_requested_object():
    from ik_grasp_sim.pick import run_retrieve

    r = run_retrieve(0, TrialConfig(n_objects=4, target_query=True))
    assert r.retrieved and r.stop_reason == "retrieved"
    assert r.removed <= 3 and r.attempts >= r.removed + 1
    # With no removals allowed, nothing is ever moved.
    assert run_retrieve(0, TrialConfig(n_objects=4, target_query=True), max_removals=0).removed == 0
