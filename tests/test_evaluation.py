import itertools
from dataclasses import asdict

from PIL import Image

from ik_grasp_sim import evaluation as ev
from ik_grasp_sim.figures import failure_figure, failure_shares
from ik_grasp_sim.pick import TrialConfig, TrialResult

OBJECTS = ("a", "b")


def fake_rows(trials=4):
    """A row per job, without simulating: one camera always fails, pose error
    of 10 mm makes odd seeds slip, everything else succeeds."""
    rows = []
    for block, seed, c in ev.jobs(trials, OBJECTS, seed0=0):
        outcome = "success"
        if c.n_cameras == 1:
            outcome = "no_grasp"
        elif c.pose_noise == 0.01 and seed % 2:
            outcome = "slip"
        r = TrialResult(seed, c.n_objects, c.n_cameras, c.depth_noise, c.pose_noise, outcome,
                        planner=c.planner, controller=c.controller, plan_checks=10, path_len=1.0, motion_s=5.0,
                        scene_objects=c.object_names[0] if c.object_names else "x+y")
        rows.append({"block": block, **asdict(r)})
    return rows


def test_grid_covers_every_factor_with_paired_seeds():
    jobs = ev.jobs(50, OBJECTS)
    grid = [j for j in jobs if j[0] == "grid"]
    cells = {ev.job_key(j)[2:] for j in grid}
    assert len(cells) == 3 * 3 * 2 * 2 * 2 * 3
    assert len(grid) == len(cells) * 50
    assert len(jobs) == len(grid) + (len(OBJECTS) + 3) * 50
    assert len({ev.job_key(j) for j in jobs}) == len(jobs)
    assert {j[1] for j in grid} == set(range(ev.SEED0, ev.SEED0 + 50))
    assert all(j[2].layout == "pile" and j[2].object_set == "ycb" and j[2].force_stop == 0 for j in jobs)


def test_rows_survive_the_csv(tmp_path):
    rows = fake_rows(trials=1)
    path = str(tmp_path / "grid.csv")
    ev.write_rows(rows, path)
    back = ev.read_rows(path)
    assert [ev.row_key(r) for r in back] == [ev.row_key(r) for r in rows]
    assert back[0]["depth_noise"] is False and back[0]["n_objects"] == 1
    with open(path, "a") as f:
        f.write("grid,7000,1")  # a run killed mid-line
    assert len(ev.read_rows(path)) == len(rows)


def test_paired_effects_and_report(tmp_path):
    rows = fake_rows()
    grid = [r for r in rows if r["block"] == "grid"]
    # Half the scenes slip at 10 mm, so the paired change is -50 points.
    points, lo, hi = ev.paired_effect(ev.factor_rows(grid, "pose_noise"), "pose_noise", 0.0, 0.01)
    assert points == -50 and lo <= points <= hi
    # Clutter levels are different scenes; they pair by seed and show no change.
    assert ev.paired_effect(ev.multi_view(grid), "n_objects", 1, 8)[0] == 0
    cells = ev.cell_table(rows)
    assert len(cells) == 216 and all(c["n"] == 4 for c in cells)
    text = ev.report(rows, held_out={"b"})
    assert "b (held out)" in text and "nan" not in text
    assert "Incomplete" not in text


def test_failure_figure(tmp_path):
    rows = fake_rows()
    shares = dict(failure_shares(rows))
    one_camera = shares["cameras"][0]
    assert one_camera[2]["no_grasp"] == 1.0
    # The other factors leave the one-camera cells out.
    assert all(s["no_grasp"] == 0 for _, _, s in shares["controller"])
    assert len(list(itertools.chain.from_iterable(shares.values()))) == 3 + 3 + 2 + 3 + 2 + 2
    path = tmp_path / "failures.png"
    failure_figure(rows, str(path))
    assert Image.open(path).width == 1920


def test_run_jobs_resumes(tmp_path, capsys):
    cfg = TrialConfig(n_objects=1, n_cameras=1, object_names=("cube",), depth_noise=False)
    jobs = [("objects", s, cfg) for s in (0, 1)]
    path = str(tmp_path / "grid.csv")
    first = ev.run_jobs(jobs[:1], path, workers=1)
    rows = ev.run_jobs(jobs, path, workers=1, resume=True)
    assert "1 already done, 1 to run" in capsys.readouterr().out
    assert [r["seed"] for r in rows] == [0, 1]
    assert rows[0]["outcome"] == first[0]["outcome"] and not rows[1]["outcome"].startswith("error")
