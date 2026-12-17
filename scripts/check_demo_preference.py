"""Stretch A, step 2: does the fixed closing direction help each object?

    python -I scripts/check_demo_preference.py

Runs the classical stack on the development scenes, one object per scene, with
and without the closing preference, and reads the grasp direction from the demos
of both kinds (data/demos/<object> and <object>_any_yaw, if recorded). Writes
results/stretch_a_classical.csv and .md.

The preference is kept for an object if it narrows the spread of the closing
direction by at least MIN_NARROWING degrees and costs at most MAX_LOSS points of
classical success.
"""

import argparse
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))

from plot_demo_grasps import folded_std, grasp_angles  # noqa: E402

from ik_grasp_sim import evaluation as ev  # noqa: E402
from ik_grasp_sim.demos import DEMO_CLOSING_YAW, demo_config  # noqa: E402
from ik_grasp_sim.experiment import read_csv, run_grid, write_csv  # noqa: E402
from ik_grasp_sim.scene import catalogue  # noqa: E402

MIN_NARROWING, MAX_LOSS = 5.0, 5.0
VARIANTS = (("preference", DEMO_CLOSING_YAW, ""), ("any", None, "_any_yaw"))


def spread(folder: str) -> float | None:
    directory = os.path.join(ROOT, "data", "demos", folder)
    return folded_std(grasp_angles(directory)[0]) if os.path.isdir(directory) else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trials", type=int, default=50)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--summarise-only", action="store_true")
    args = ap.parse_args()
    path = os.path.join(ROOT, "results", "stretch_a_classical.csv")
    names = [o.name for o in catalogue("ycb_demo")]

    if not args.summarise_only:
        rows = []
        for variant, yaw, _ in VARIANTS:
            cfgs = [demo_config(name, closing_yaw=yaw) for name in names]
            got = run_grid(cfgs, range(ev.SEED0, ev.SEED0 + args.trials), workers=args.workers)
            rows += [{"variant": variant, **r} for r in got]
        write_csv(rows, path)
    rows = read_csv(path)

    lines = ["| object | success, preference | success, any | spread, preference | spread, any | keep |",
             "|---|---|---|---|---|---|"]
    for name in names:
        rates, spreads = [], []
        for variant, _, suffix in VARIANTS:
            group = [r for r in rows if r["variant"] == variant and r["scene_objects"] == name]
            rates.append(100 * sum(r["outcome"] == "success" for r in group) / len(group))
            spreads.append(spread(name + suffix))
        keep = ""
        if None not in spreads:
            keep = "yes" if spreads[1] - spreads[0] >= MIN_NARROWING and rates[1] - rates[0] <= MAX_LOSS else "no"
        shown = ["" if s is None else f"{s:.0f}°" for s in spreads]
        lines.append(f"| {name} | {rates[0]:.0f}% | {rates[1]:.0f}% | {shown[0]} | {shown[1]} | {keep} |")
    text = "\n".join(lines) + "\n"
    print(text)
    with open(os.path.splitext(path)[0] + ".md", "w", encoding="utf-8", newline="\n") as f:
        f.write(text)


if __name__ == "__main__":
    main()
