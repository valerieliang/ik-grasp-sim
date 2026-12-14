"""Milestone 5: the full evaluation grid, its tables, the failure figure and two clips.

One command (Linux or WSL, because OMPL has no Windows wheel):

    python -I scripts/run_grid.py

Needs the YCB data (python -I scripts/prepare_ycb.py). Writes
results/grid.csv (one row per trial), results/grid_cells.csv, results/grid.md,
results/failure_taxonomy.png and docs/media/grid_{success,failure}.gif.

The grid is 216 cells of 50 paired trials plus 900 supporting trials (see
ik_grasp_sim/evaluation.py): 11,700 trials. Trials are appended to the CSV as
they finish, so an interrupted run continues with --resume. --summarise-only
rebuilds the tables, figure and clips from the CSV.
"""

import os
import sys

# Before numpy and MuJoCo load: one thread per worker, and offscreen rendering.
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import argparse  # noqa: E402
import csv  # noqa: E402
import time  # noqa: E402

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)

from ik_grasp_sim import evaluation as ev  # noqa: E402
from ik_grasp_sim.figures import failure_figure  # noqa: E402
from ik_grasp_sim.pick import TrialConfig, run_trial  # noqa: E402
from ik_grasp_sim.planning import ompl_available  # noqa: E402
from ik_grasp_sim.recording import Recorder  # noqa: E402
from ik_grasp_sim.scene import load_ycb  # noqa: E402

# Failures worth showing: the arm executed the pick and something went wrong.
EXECUTED_FAILURES = ("slip", "drop", "collision")
CLIPS = (("grid_success", ("success",)), ("grid_failure", EXECUTED_FAILURES))


def clip_candidates(rows, outcomes):
    """Grid trials to try for a clip: the reference condition with 8 objects
    first, then the other trials without added pose error and 2+ cameras."""
    pool = [r for r in rows if r["block"] == "grid" and r["outcome"] in outcomes and r["n_cameras"] > 1]

    def rank(r):
        reference = all(r[k] == v for k, v in ev.REFERENCE.items())
        return (not reference, r["pose_noise"], -r["n_objects"], outcomes.index(r["outcome"]), r["seed"])

    return sorted(pool, key=rank)


def record_clips(rows, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    for name, outcomes in CLIPS:
        for r in clip_candidates(rows, outcomes)[:8]:
            cfg = TrialConfig(n_objects=r["n_objects"], n_cameras=r["n_cameras"], depth_noise=r["depth_noise"],
                              pose_noise=r["pose_noise"], planner=r["planner"], controller=r["controller"],
                              object_set="ycb", layout="pile", segmenter="convex")
            pose = f", {r['pose_noise'] * 1000:.0f} mm pose error" if r["pose_noise"] else ""
            caption = (f"seed {r['seed']} | {r['n_objects']} YCB objects | {r['n_cameras']} cameras | "
                       f"{r['planner']}, {r['controller']}{pose}")
            rec = Recorder(width=420, height=315, fps=12, caption=caption)
            result = run_trial(r["seed"], cfg, rec.hooks())
            rec.finish(result)
            # Planning stops on a wall-clock limit, so check the trial repeated.
            if result.outcome != r["outcome"]:
                rec.close()
                continue
            path = os.path.join(out_dir, name + ".gif")
            rec.save(path)
            print(f"wrote {os.path.relpath(path, ROOT)}: seed {r['seed']}, {result.outcome} "
                  f"({result.picked or result.target}), scene {result.scene_objects}")
            break
        else:
            print(f"no {name} clip: no trial with outcome {outcomes} repeated")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trials", type=int, default=50, help="trials per cell (the proposal asks for at least 50)")
    ap.add_argument("--seed0", type=int, default=ev.SEED0)
    ap.add_argument("--workers", type=int, default=min(8, max(1, (os.cpu_count() or 2) - 2)),
                    help="each needs about 0.5 GB of memory")
    ap.add_argument("--out", default=os.path.join(ROOT, "results"), help="directory for the CSVs, table and figure")
    ap.add_argument("--clips", default=os.path.join(ROOT, "docs", "media"), help="directory for the two GIFs")
    ap.add_argument("--no-clips", action="store_true")
    ap.add_argument("--resume", action="store_true", help="keep the trials already in grid.csv")
    ap.add_argument("--summarise-only", action="store_true")
    ap.add_argument("--without-ompl", action="store_true",
                    help="run the RRT-Connect half only; the report is marked incomplete")
    args = ap.parse_args()

    try:
        index = load_ycb()[1]
    except FileNotFoundError as e:
        sys.exit(str(e))
    csv_path = os.path.join(args.out, "grid.csv")

    if args.summarise_only:
        rows = ev.read_rows(csv_path)
    else:
        planners = ev.PLANNERS
        if args.without_ompl:
            planners = tuple(p for p in planners if p != "ompl")
        elif not ompl_available():
            sys.exit("OMPL is not installed. It has no Windows wheel: run this in Linux or WSL after "
                     "`pip install -r requirements.txt ompl`, or pass --without-ompl.")
        jobs = ev.jobs(args.trials, index["objects"], planners, args.seed0)
        t = time.time()
        rows = ev.run_jobs(jobs, csv_path, args.workers, resume=args.resume)
        print(f"done in {time.time() - t:.0f} s")

    cells = ev.cell_table(rows)
    with open(os.path.join(args.out, "grid_cells.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(cells[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(cells)
    with open(os.path.join(args.out, "grid.md"), "w", encoding="utf-8") as f:
        f.write(ev.report(rows, held_out=index["held_out"]))
    failure_figure(rows, os.path.join(args.out, "failure_taxonomy.png"))
    print(f"wrote grid_cells.csv, grid.md and failure_taxonomy.png to {args.out}")
    if not args.no_clips:
        record_clips(rows, args.clips)


if __name__ == "__main__":
    main()
