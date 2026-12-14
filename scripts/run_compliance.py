"""Milestone 4 experiment: position servo against impedance control under grasp pose error.

Grid: layout x pose error x controller x force stop, with 3 cameras and
D435-like depth noise.
  spread   4 objects standing apart
  pile     8 objects dropped into a heap
Pose error: the executed grasp is offset sideways by 0, 5, 10 or 20 mm in a
random direction. Seeds start at 4000, clear of those used to tune the
controller (100 to 159) and of earlier milestones.
Writes results/compliance.csv and results/compliance.md.

    python scripts/run_compliance.py --trials 100
    python scripts/run_compliance.py --summarise-only
"""

import argparse
import os
import sys
import time

import numpy as np
from scipy.stats import binomtest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ik_grasp_sim.experiment import read_csv, run_grid, summarise, write_csv  # noqa: E402
from ik_grasp_sim.pick import TrialConfig  # noqa: E402

FORCE_STOP = 20.0  # N
SCENES = [("spread", 4, "euclidean"), ("pile", 8, "convex")]
POSE_NOISE = (0.0, 0.005, 0.01, 0.02)
VARIANTS = [("servo", 0.0), ("servo", FORCE_STOP), ("impedance", 0.0), ("impedance", FORCE_STOP)]
CONTACT = 0.5  # N; below this the approach is counted as contact-free


def _label(controller, stop):
    return controller + (" + stop" if stop > 0 else "")


def contact_summary(rows) -> str:
    """Impact forces on the approach, and paired wins and losses against the servo."""
    out = ["## Contact on the approach and paired comparison", "",
           f"`touched` counts approaches with more than {CONTACT} N on the robot; the force columns "
           "are over those trials only. `stopped` counts approaches ended by the force stop. "
           "`won / lost` compares with the plain servo on the same seeds: trials this variant "
           "got right and the servo did not, and the reverse, with the exact two-sided sign test.", "",
           "| layout | pose error | variant | success | touched | median peak N | 90th percentile N | stopped | won / lost | p |",
           "|---|---|---|---|---|---|---|---|---|---|"]
    for layout, _, _ in SCENES:
        for noise in POSE_NOISE:
            cell = [r for r in rows if r["layout"] == layout and r["pose_noise"] == noise]
            base = {r["seed"]: r["outcome"] == "success" for r in cell
                    if r["controller"] == "servo" and r["force_stop"] == 0}
            for controller, stop in VARIANTS:
                rs = [r for r in cell if r["controller"] == controller and r["force_stop"] == stop]
                if not rs:
                    continue
                forces = [float(r["peak_force"]) for r in rs]
                hit = [f for f in forces if f > CONTACT]  # NaN (no approach) compares False
                ok = {r["seed"]: r["outcome"] == "success" for r in rs}
                won = sum(ok[s] and not base[s] for s in ok)
                lost = sum(base[s] and not ok[s] for s in ok)
                p = binomtest(won, won + lost).pvalue if won + lost else 1.0
                compare = "- | -" if (controller, stop) == VARIANTS[0] else f"{won} / {lost} | {p:.2g}"
                out.append(
                    f"| {layout} | {noise * 1000:.0f} mm | {_label(controller, stop)} | "
                    f"{100 * np.mean(list(ok.values())):.0f}% | {len(hit)}/{len(rs)} | "
                    + (f"{np.median(hit):.0f} | {np.percentile(hit, 90):.0f}" if hit else "- | -")
                    + f" | {sum(r['stopped_early'] in (True, 'True') for r in rs)} | {compare} |"
                )
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=100, help="trials per cell")
    ap.add_argument("--seed0", type=int, default=4000)
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--out", default="results/compliance")
    ap.add_argument("--summarise-only", action="store_true")
    args = ap.parse_args()

    csv_path, md_path = args.out + ".csv", args.out + ".md"
    if not args.summarise_only:
        configs = [
            TrialConfig(n_objects=n, n_cameras=3, depth_noise=True, layout=lay, segmenter=seg,
                        pose_noise=pn, controller=c, force_stop=f)
            for lay, n, seg in SCENES for pn in POSE_NOISE for c, f in VARIANTS
        ]
        seeds = range(args.seed0, args.seed0 + args.trials)
        print(f"{len(configs)} cells x {args.trials} trials = {len(configs) * args.trials} trials")
        t = time.time()
        rows = run_grid(configs, seeds, workers=args.workers)
        print(f"done in {time.time() - t:.0f} s")
        write_csv(rows, csv_path)
    rows = read_csv(csv_path)
    header = (
        "# Milestone 4: impedance control under grasp pose error\n\n"
        f"{len(rows)} trials from `{csv_path}`. Seeds are paired across cells.\n\n"
    )
    table = summarise(rows) + "\n\n" + contact_summary(rows)
    with open(md_path, "w", encoding="utf-8") as f:
        f.write(header + table + "\n")
    print(table)


if __name__ == "__main__":
    main()
