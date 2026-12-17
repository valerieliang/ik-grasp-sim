"""Stretch A, step 3: which object does the classical stack pick from a pile?

    python -I scripts/check_pick_order.py

Runs the classical stack on piles of --n-objects objects from the demo set, with
and without the highest-first preference (TrialConfig.prefer_highest), on the
development scenes. For each trial it records the rank of the picked object by
height in the scene before the arm moved (0 = the highest object, by centre
height) and whether the pick succeeded. Writes results/stretch_a_pick_order.csv
and .md.
"""

import argparse
import dataclasses
import os
import sys
from collections import Counter

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)

import numpy as np  # noqa: E402

from ik_grasp_sim import evaluation as ev  # noqa: E402
from ik_grasp_sim.demos import demo_config  # noqa: E402
from ik_grasp_sim.experiment import read_csv, run_grid, wilson, write_csv  # noqa: E402
from ik_grasp_sim.scene import make_scene  # noqa: E402

VARIANTS = (("normal order", False), ("highest first", True))


def height_ranks(seed: int, cfg) -> dict[str, int]:
    """{object name: 0 for the highest object, 1 for the next, ...} before any motion."""
    sc = make_scene(cfg.n_objects, seed, object_names=cfg.object_names, layout=cfg.layout,
                    object_set=cfg.object_set)
    order = np.argsort([-sc.obj_pos(i)[2] for i in range(len(sc.objects))])
    return {sc.objects[i].name: rank for rank, i in enumerate(order)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n-objects", type=int, default=4)
    ap.add_argument("--trials", type=int, default=50)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--summarise-only", action="store_true")
    args = ap.parse_args()
    path = os.path.join(ROOT, "results", "stretch_a_pick_order.csv")
    seeds = range(ev.SEED0, ev.SEED0 + args.trials)
    base = demo_config(object_set="ycb_demo", n_objects=args.n_objects, closing_yaw=None)

    if not args.summarise_only:
        rows = []
        for label, flag in VARIANTS:
            got = run_grid([dataclasses.replace(base, prefer_highest=flag)], seeds, workers=args.workers)
            for r in got:
                rank = height_ranks(r["seed"], base).get(r["picked"] or r["target"], "")
                rows.append({"variant": label, "rank": rank, **r})
        write_csv(rows, path)
    rows = read_csv(path)

    lines = ["| variant | success | highest object picked | second | lower | no pick |", "|---|---|---|---|---|---|"]
    for label, _ in VARIANTS:
        group = [r for r in rows if r["variant"] == label]
        k = sum(r["outcome"] == "success" for r in group)
        lo, hi = wilson(k, len(group))
        ranks = Counter(r["rank"] for r in group if r["target"])
        top, second = ranks.get("0", 0), ranks.get("1", 0)
        lower = sum(v for key, v in ranks.items() if key not in ("0", "1"))
        none = sum(1 for r in group if not r["target"])
        lines.append(f"| {label} | {k} of {len(group)} ({100 * lo:.0f} to {100 * hi:.0f}%) | "
                     f"{top} | {second} | {lower} | {none} |")
    text = "\n".join(lines) + "\n"
    print(text)
    with open(os.path.splitext(path)[0] + ".md", "w", encoding="utf-8", newline="\n") as f:
        f.write(text)


if __name__ == "__main__":
    main()
