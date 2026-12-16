"""Retrieve a requested object from a pile, moving blockers out of the way first.

Same scenes, requested objects and settings as run_target.py (YCB piles, seeds
7000 to 7049, 3 cameras, D435-like noise, RRT-Connect, 1 cm location error,
grasps within 4 cm). Writes results/retrieve.csv and results/retrieve.md.

    python scripts/run_retrieve.py --trials 50
    python scripts/run_retrieve.py --summarise-only
"""

import argparse
import csv
import itertools
import os
import sys
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ik_grasp_sim.experiment import _pct, write_csv  # noqa: E402
from ik_grasp_sim.pick import TrialConfig, run_retrieve  # noqa: E402

BUDGETS = (0, 1, 2)


def _job(args):
    seed, cfg = args
    try:
        return asdict(run_retrieve(seed, cfg))
    except Exception as e:  # keep the run going; record the crash
        return {"seed": seed, "n_objects": cfg.n_objects, "segmenter": cfg.segmenter, "goal": "", "retrieved": False,
                "removed": 0, "attempts": 0, "first_try": False, "by_blocker_pick": False, "lost": 0,
                "stop_reason": f"error:{type(e).__name__}"}


def summarise(rows):
    out = ["## Retrieval by number of blockers the robot may move", "",
           "Success is lifting the requested object, with 95% Wilson intervals. A run that moved k other "
           "objects counts from the column that allows k; one that got the object while picking a blocker counts from k + 1.", "",
           "| objects | segmenter | n | " + " | ".join(f"move at most {k}" for k in BUDGETS)
           + " | no limit | mean moved when retrieved | runs losing an object off the table |",
           "|" + "---|" * (6 + len(BUDGETS))]
    for n, seg in sorted({(int(r["n_objects"]), r["segmenter"]) for r in rows}):
        rs = [r for r in rows if int(r["n_objects"]) == n and r["segmenter"] == seg]
        won = [r for r in rs if str(r["retrieved"]) == "True"]
        got = [int(r["removed"]) for r in won]
        # A blocker pick that lifted the goal is only allowed while another removal is.
        need = [int(r["removed"]) + (str(r["by_blocker_pick"]) == "True") for r in won]
        cells = [_pct(sum(x <= k for x in need), len(rs)) for k in BUDGETS] + [_pct(len(got), len(rs))]
        mean = f"{sum(got) / len(got):.1f}" if got else "-"
        lost = sum(int(r["lost"]) > 0 for r in rs)
        out.append(f"| {n} | {seg} | {len(rs)} | " + " | ".join(cells) + f" | {mean} | {lost} |")
    out += ["", "## Why runs ended without the object", ""]
    ended = Counter(r["stop_reason"] for r in rows if str(r["retrieved"]) != "True")
    out += [f"- {k}: {v}" for k, v in ended.most_common()]
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=50)
    ap.add_argument("--seed0", type=int, default=7000)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--out", default="results/retrieve")
    ap.add_argument("--summarise-only", action="store_true")
    args = ap.parse_args()
    csv_path, md_path = args.out + ".csv", args.out + ".md"
    if not args.summarise_only:
        cfgs = [TrialConfig(n_objects=n, segmenter=s, n_cameras=3, layout="pile", object_set="ycb",
                            planner="rrt_connect", target_query=True)
                for n, s in itertools.product((4, 8), ("euclidean", "convex", "oracle"))]
        jobs = [(s, c) for c in cfgs for s in range(args.seed0, args.seed0 + args.trials)]
        print(f"{len(jobs)} runs", flush=True)
        t = time.time()
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            rows = list(pool.map(_job, jobs))
        print(f"done in {time.time() - t:.0f} s")
        write_csv(rows, csv_path)
    with open(csv_path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    table = summarise(rows)
    with open(md_path, "w", encoding="utf-8") as f:
        f.write(f"# Retrieve a requested object\n\n{len(rows)} runs from `{csv_path}`. Seeds are paired across cells.\n\n{table}\n")
    print(table)


if __name__ == "__main__":
    main()
