import numpy as np

from ik_grasp_sim.demos import STEPS_PER_ACTION, record_demo, replay
from ik_grasp_sim.grasp import Grasp, prefer_closing
from ik_grasp_sim.pick import TrialConfig
from ik_grasp_sim.policy import Rollout, failure_reason, rollout


def test_demo_replays_at_20_hz():
    cfg = TrialConfig(object_names=("cube",), planner="rrt_connect")
    res, demo = record_demo(0, cfg)
    assert res.outcome == "success"
    n = len(demo["action"])
    assert len(demo["state"]) == len(demo["rgb_cam_front"]) == n
    assert demo["rgb_cam_front"].shape[1:] == (240, 320, 3)
    assert demo["state"].shape[1] == demo["action"].shape[1] == 8
    # One action per period of the simulated motion.
    assert abs(n * STEPS_PER_ACTION * 0.002 - res.motion_s) < STEPS_PER_ACTION * 0.002
    assert replay(0, cfg, demo["action"])


def test_prefer_closing_puts_matching_grasps_first():
    def grasp(deg, score):
        y = np.array([np.cos(np.radians(deg)), np.sin(np.radians(deg)), 0.0])
        z = np.array([0.0, 0.0, -1.0])
        return Grasp(np.zeros(3), np.column_stack([np.cross(y, z), y, z]), 0.04, score, 0, 10)

    grasps = [grasp(0, 0.9), grasp(95, 0.8), grasp(-130, 0.7), grasp(-85, 0.6)]
    assert [g.score for g in prefer_closing(grasps, -90.0)] == [0.8, 0.6, 0.9, 0.7]
    assert [g.score for g in prefer_closing(grasps, -90.0, limit=1)] == [0.8, 0.9, 0.7, 0.6]


def test_policy_loop_succeeds_when_fed_a_demo():
    cfg = TrialConfig(object_names=("cube",), planner="rrt_connect")
    _, demo = record_demo(0, cfg)
    seen = []

    def policy(obs):
        seen.append(obs)
        return demo["action"][min(len(seen), len(demo["action"])) - 1]

    r = rollout(0, cfg, policy)
    assert r.success and r.held_at_end and r.max_lift > 0.08
    # The policy sees what was recorded.
    np.testing.assert_allclose(seen[0]["state"], demo["state"][0], atol=1e-6)
    np.testing.assert_array_equal(seen[0]["rgb_cam_front"], demo["rgb_cam_front"][0])


def test_failure_reason():
    def reason(success=False, max_lift=0.0, touched=False):
        return failure_reason(Rollout(0, success, False, max_lift, touched, float("nan")))

    assert reason() == "never_touched"
    assert reason(touched=True, max_lift=0.02) == "not_lifted"
    assert reason(touched=True, max_lift=0.12) == "not_held"
    assert reason(success=True, touched=True, max_lift=0.12) == ""


def test_prefer_highest_puts_the_highest_segment_first():
    from ik_grasp_sim.grasp import prefer_highest
    from ik_grasp_sim.perception import Cluster, PerceptionResult

    def cluster(z):
        pts = np.array([[0.5, 0.0, 0.0], [0.5, 0.0, z]])
        return Cluster(pts, np.zeros((2, 3)), np.zeros(2, int))

    def grasp(score, cluster_id):
        return Grasp(np.zeros(3), np.eye(3), 0.04, score, cluster_id, 10)

    perc = PerceptionResult(None, np.array([0.0, 0.0, 1.0, 0.0]), [cluster(0.05), cluster(0.12), cluster(0.08)])
    grasps = [grasp(0.9, 0), grasp(0.8, 2), grasp(0.7, 1), grasp(0.6, 1), grasp(0.5, 0)]
    assert [g.score for g in prefer_highest(grasps, perc)] == [0.7, 0.6, 0.9, 0.8, 0.5]
    assert [g.score for g in prefer_highest(grasps, perc, limit=1)] == [0.7, 0.9, 0.8, 0.6, 0.5]
