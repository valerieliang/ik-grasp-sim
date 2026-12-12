"""Milestone 2 experiment: YCB objects.

Needs the prepared meshes: python -I scripts/prepare_ycb.py

Two parts, 3 cameras and D435-like depth noise throughout:
  single  each of the 15 YCB objects alone on the table, 20 scenes each
  clutter YCB objects spread (4) and in piles (4 and 8), Euclidean vs convex
          segmentation, 50 scenes per cell
Seeds start at 2000, away from the primitive-object experiments (1000+) and the
segmenter's tuning seeds (0-11). Writes results/ycb.csv and results/ycb.md.

    python scripts/run_ycb.py
    python scripts/run_ycb.py --single 20 --clutter 50
    python scripts/run_ycb.py --summarise-only
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ik_grasp_sim.experiment import grid, read_csv, run_grid, summarise, write_csv  # noqa: E402
from ik_grasp_sim.pick import TrialConfig  # noqa: E402
from ik_grasp_sim.scene import load_ycb  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--single", type=int, default=20, help="scenes per object, one object alone")
    ap.add_argument("--clutter", type=int, default=50, help="scenes per clutter cell")
    ap.add_argument("--seed0", type=int, default=2000)
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--out", default="results/ycb")
    ap.add_argument("--summarise-only", action="store_true")
    args = ap.parse_args()

    csv_path, md_path = args.out + ".csv", args.out + ".md"
    if not args.summarise_only:
        names = load_ycb()[1]["objects"]
        singles = [TrialConfig(n_objects=1, n_cameras=3, depth_noise=True, object_names=(n,), object_set="ycb")
                   for n in names]
        clutter = (grid(objects=(4,), cameras=(3,), noise=(True,), layouts=("spread",),
                        segmenters=("euclidean", "convex"), object_set="ycb")
                   + grid(objects=(4, 8), cameras=(3,), noise=(True,), layouts=("pile",),
                          segmenters=("euclidean", "convex"), object_set="ycb"))
        t = time.time()
        rows = []
        print(f"single: {len(singles)} objects x {args.single} scenes", flush=True)
        rows += run_grid(singles, range(args.seed0, args.seed0 + args.single), workers=args.workers)
        print(f"clutter: {len(clutter)} cells x {args.clutter} scenes", flush=True)
        rows += run_grid(clutter, range(args.seed0, args.seed0 + args.clutter), workers=args.workers)
        print(f"done in {time.time() - t:.0f} s")
        write_csv(rows, csv_path)
    rows = read_csv(csv_path)
    header = (
        "# Milestone 2: YCB objects\n\n"
        f"{len(rows)} trials from `{csv_path}`. Seeds are paired across clutter cells.\n\n"
    )
    table = summarise(rows)
    with open(md_path, "w", encoding="utf-8") as f:
        f.write(header + table + "\n")
    print(table)


if __name__ == "__main__":
    main()
