"""Milestone 3 experiment: collision-checked motion planning.

Grid: layout x planner, with 3 cameras and D435-like depth noise.
  pillars  two wide, tall blocks stand between the robot and 3 objects
  pile     8 objects dropped into a heap (milestone 2's hardest layout)
Planners: straight (milestone 1), straight_checked, rrt, rrt_connect, and
ompl when its Python bindings are installed.
Seeds start at 3000, clear of the seeds used to tune earlier milestones.
Writes results/planning.csv and results/planning.md.

    python scripts/run_planning.py --trials 50
    python scripts/run_planning.py --summarise-only
"""

import argparse
import os
import sys
import time
from collections import defaultdict

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ik_grasp_sim.experiment import read_csv, run_grid, summarise, write_csv  # noqa: E402
from ik_grasp_sim.pick import TrialConfig  # noqa: E402
from ik_grasp_sim.planning import ompl_available  # noqa: E402


def planning_summary(rows) -> str:
    """Planner cost: time, search effort and path length, for trials that planned a path."""
    cells = defaultdict(list)
    for r in rows:
        if str(r["outcome"]).startswith("error"):
            continue
        cells[(r["layout"], r["n_objects"], r["planner"])].append(r)
    out = ["## Planning cost", "",
           "Medians over trials that reached the execution stage (planner other than `straight` "
           "only). `t_plan` is collision checking plus planning for the whole grasp search; "
           "checks counts configurations tested; path is the joint-space length of home to "
           "pregrasp in radians (after shortcut smoothing). Rejected grasps had IK solutions "
           "but no collision-free posture or path.", "",
           "| layout | objects | planner | n | t_plan (s) | checks | path (rad) | grasps rejected per trial |",
           "|---|---|---|---|---|---|---|---|"]
    for key in sorted(cells):
        if key[2] == "straight":
            continue
        rs = cells[key]
        done = [r for r in rs if r["plan_ok"] in (True, "True")]
        med = lambda col, rr=done: np.median([float(r[col]) for r in rr]) if rr else float("nan")
        out.append(
            f"| {key[0]} | {key[1]} | {key[2]} | {len(done)}/{len(rs)} | {med('t_plan'):.2f} | "
            f"{med('plan_checks'):.0f} | {med('path_len'):.2f} | "
            f"{np.mean([float(r['n_rejected']) for r in rs]):.2f} |"
        )
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=50, help="trials per cell")
    ap.add_argument("--seed0", type=int, default=3000)
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--out", default="results/planning")
    ap.add_argument("--summarise-only", action="store_true")
    args = ap.parse_args()

    csv_path, md_path = args.out + ".csv", args.out + ".md"
    if not args.summarise_only:
        planners = ["straight", "straight_checked", "rrt", "rrt_connect"]
        if ompl_available():
            planners.append("ompl")
        else:
            print("OMPL bindings not installed: skipping the ompl planner")
        scenes = [("pillars", 3, "euclidean"), ("pile", 8, "convex")]
        configs = [
            TrialConfig(n_objects=n, n_cameras=3, depth_noise=True, layout=lay, segmenter=seg, planner=pl)
            for lay, n, seg in scenes for pl in planners
        ]
        seeds = range(args.seed0, args.seed0 + args.trials)
        print(f"{len(configs)} cells x {args.trials} trials = {len(configs) * args.trials} trials")
        t = time.time()
        rows = run_grid(configs, seeds, workers=args.workers)
        print(f"done in {time.time() - t:.0f} s")
        write_csv(rows, csv_path)
    rows = read_csv(csv_path)
    header = (
        "# Milestone 3: collision-checked motion planning\n\n"
        f"{len(rows)} trials from `{csv_path}`. Seeds are paired across cells.\n\n"
    )
    table = summarise(rows) + "\n\n" + planning_summary(rows)
    with open(md_path, "w", encoding="utf-8") as f:
        f.write(header + table + "\n")
    print(table)


if __name__ == "__main__":
    main()
