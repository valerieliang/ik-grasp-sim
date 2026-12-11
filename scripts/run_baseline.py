"""Milestone 1 baseline: open-loop picks with position servos.

Grid: clutter (1, 4 objects) x cameras (1, 2, 3) x depth noise (off, D435-like),
paired seeds across cells. Writes results/baseline.csv and results/baseline.md.

    python scripts/run_baseline.py --trials 50
    python scripts/run_baseline.py --summarise-only   # rebuild the table from the CSV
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
    ap.add_argument("--seed0", type=int, default=0)
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--out", default="results/baseline")
    ap.add_argument("--summarise-only", action="store_true")
    args = ap.parse_args()

    csv_path, md_path = args.out + ".csv", args.out + ".md"
    if not args.summarise_only:
        configs = grid()
        seeds = range(args.seed0, args.seed0 + args.trials)
        print(f"{len(configs)} cells x {args.trials} trials = {len(configs) * args.trials} trials")
        t = time.time()
        rows = run_grid(configs, seeds, workers=args.workers)
        print(f"done in {time.time() - t:.0f} s")
        write_csv(rows, csv_path)
    rows = read_csv(csv_path)
    header = (
        "# Milestone 1 baseline: open-loop picks, joint position servo\n\n"
        f"{len(rows)} trials from `{csv_path}`. Seeds are paired across cells.\n\n"
    )
    table = summarise(rows)
    with open(md_path, "w", encoding="utf-8") as f:
        f.write(header + table + "\n")
    print(table)


if __name__ == "__main__":
    main()
