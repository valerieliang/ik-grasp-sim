"""Milestone 2 experiment: clutter and segmentation.

Grid: layout (spread, pile) x segmenter (euclidean, convex) x objects (4, 8),
with 3 cameras and D435-like depth noise. Seeds start at 1000 because the
convex segmenter's parameters were tuned on piles from seeds 0-11.
Writes results/clutter.csv and results/clutter.md.

    python scripts/run_clutter.py --trials 50
    python scripts/run_clutter.py --summarise-only
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ik_grasp_sim.experiment import grid, read_csv, run_grid, summarise, write_csv  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=50, help="trials per cell")
    ap.add_argument("--seed0", type=int, default=1000)
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--out", default="results/clutter")
    ap.add_argument("--summarise-only", action="store_true")
    args = ap.parse_args()

    csv_path, md_path = args.out + ".csv", args.out + ".md"
    if not args.summarise_only:
        configs = grid(objects=(4, 8), cameras=(3,), noise=(True,),
                       layouts=("spread", "pile"), segmenters=("euclidean", "convex"))
        seeds = range(args.seed0, args.seed0 + args.trials)
        print(f"{len(configs)} cells x {args.trials} trials = {len(configs) * args.trials} trials")
        t = time.time()
        rows = run_grid(configs, seeds, workers=args.workers)
        print(f"done in {time.time() - t:.0f} s")
        write_csv(rows, csv_path)
    rows = read_csv(csv_path)
    header = (
        "# Milestone 2: clutter, piles and segmentation\n\n"
        f"{len(rows)} trials from `{csv_path}`. Seeds are paired across cells.\n\n"
    )
    table = summarise(rows)
    with open(md_path, "w", encoding="utf-8") as f:
        f.write(header + table + "\n")
    print(table)


if __name__ == "__main__":
    main()
