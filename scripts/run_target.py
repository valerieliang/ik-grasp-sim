"""Pick-this-object experiment: how clutter and segmentation affect picking a *given* object.

The robot is asked for one object, identified by a noisy horizontal location (a
stand-in for a detector or a click). It only considers grasps on the cluster
nearest that location, optionally within a radius of it, and counts a pick as a
success only if that object is lifted and held. YCB objects dropped into piles,
3 cameras, D435-like noise, RRT-Connect, servo; seeds 7000 to 7049 as in the grid.
Writes results/target.csv and results/target.md.

    python scripts/run_target.py --trials 50
    python scripts/run_target.py --summarise-only
"""

import argparse
import itertools
import os
import sys
import time
from collections import Counter, defaultdict

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ik_grasp_sim.experiment import _pct, read_csv, run_grid, write_csv  # noqa: E402
from ik_grasp_sim.pick import TrialConfig  # noqa: E402

OUTCOMES = ["success", "wrong_object", "perception_miss", "no_grasp", "no_ik", "planning_failure",
            "collision", "slip", "drop"]


def configs():
    base = dict(n_cameras=3, depth_noise=True, layout="pile", object_set="ycb", planner="rrt_connect")
    out = []
    for n, seg in itertools.product((4, 8), ("euclidean", "convex")):  # any-object reference
        out.append(TrialConfig(n_objects=n, segmenter=seg, **base))
    for n, seg, rad in itertools.product((4, 8), ("euclidean", "convex", "oracle"), (0.04, None)):
        out.append(TrialConfig(n_objects=n, segmenter=seg, target_query=True, query_radius=rad, **base))
    for n in (4, 8):  # a coarser request
        out.append(TrialConfig(n_objects=n, segmenter="convex", target_query=True, query_noise=0.03, **base))
    return out


def summarise(rows):
    cells = defaultdict(list)
    for r in rows:
        cells[(int(r["n_objects"]), r["segmenter"], r["goal"] != "", r.get("qr", ""), r.get("qn", ""))].append(r)
    out = ["## Success by condition", "",
           "`any` is the grid's task (any object counts). `this` asks for one object; success needs that object. "
           "Wilson 95% intervals; failure columns count trials.", "",
           "| objects | segmenter | task | query sigma | grasp radius | n | success | "
           + " | ".join(OUTCOMES[1:]) + " | goal segmented | nearest cluster is goal |",
           "|" + "---|" * (9 + len(OUTCOMES))]
    for key in sorted(cells, key=lambda k: (k[0], k[2], k[3], k[4], k[1])):
        rs = cells[key]
        n, c = len(rs), Counter(r["outcome"] for r in rs)
        task = "this" if key[2] else "any"
        seg = f"{sum(r['goal_segmented'] == 'True' for r in rs)}/{n}" if key[2] else "-"
        hit = f"{sum(r['query_hit'] == 'True' for r in rs)}/{n}" if key[2] else "-"
        out.append(f"| {key[0]} | {key[1]} | {task} | {key[4] or '-'} | {key[3] or '-'} | {n} | {_pct(c['success'], n)} | "
                   + " | ".join(str(c[o]) for o in OUTCOMES[1:]) + f" | {seg} | {hit} |")
    return "\n".join(out)


def tag(rows):
    for r in rows:
        r["qn"] = f"{float(r['query_noise']) * 1000:.0f} mm" if r["goal"] != "" else ""
        r["qr"] = ("none" if r["query_radius"] in ("", "nan") else f"{float(r['query_radius']) * 1000:.0f} mm") if r["goal"] != "" else ""
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=50)
    ap.add_argument("--seed0", type=int, default=7000)
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--out", default="results/target")
    ap.add_argument("--summarise-only", action="store_true")
    args = ap.parse_args()
    csv_path, md_path = args.out + ".csv", args.out + ".md"
    if not args.summarise_only:
        cfgs = configs()
        print(f"{len(cfgs)} cells x {args.trials} trials = {len(cfgs) * args.trials} trials")
        t = time.time()
        rows = run_grid(cfgs, range(args.seed0, args.seed0 + args.trials), workers=args.workers)
        print(f"done in {time.time() - t:.0f} s")
        write_csv(rows, csv_path)
    import csv
    with open(csv_path, newline="", encoding="utf-8") as f:
        rows = tag(list(csv.DictReader(f)))
    table = summarise(rows)
    with open(md_path, "w", encoding="utf-8") as f:
        f.write(f"# Pick this object\n\n{len(rows)} trials from `{csv_path}`. Seeds are paired across cells.\n\n{table}\n")
    print(table)


if __name__ == "__main__":
    main()
