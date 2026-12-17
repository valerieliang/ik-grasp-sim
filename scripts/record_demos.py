"""Stretch A: record demos of the classical stack, then check that they replay.

    python -I scripts/record_demos.py

Records successful trials, one .npz per demo (see ik_grasp_sim/demos.py), from
seed 20000 upwards until there are --n of them. Demos already on disk are kept,
so --n 100 adds to a run of 50. Then replays the first --replay demos from their
20 Hz actions; at least 90% must succeed, or the script exits with status 1.

Scenes hold either one named object (--object; several names are recorded one
after another, each into its own folder, --n of each) or --n-objects objects
drawn from --object-set, for example --object-set ycb_demo --n-objects 4.

Needs the YCB data (python -I scripts/prepare_ycb.py).
"""

import argparse
import glob
import os
import sys
import time

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)

import numpy as np  # noqa: E402

from ik_grasp_sim.demos import DEMO_CLOSING_YAW, demo_config, record_demo, replay  # noqa: E402
from ik_grasp_sim.scene import CATALOGUE_NAMES  # noqa: E402

SEED0 = 20000  # never overlaps the test scenes (evaluation.SEED0 onwards)


def closing_yaw(text: str) -> float | None:
    return None if text == "none" else float(text)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    what = ap.add_mutually_exclusive_group()
    what.add_argument("--object", nargs="+", default=["018_plum"], help="one object per scene")
    what.add_argument("--object-set", choices=CATALOGUE_NAMES, help="draw each scene's objects from a set")
    ap.add_argument("--n-objects", type=int, default=1, help="objects per scene, with --object-set")
    ap.add_argument("--closing-yaw", type=closing_yaw, default=DEMO_CLOSING_YAW,
                    help="preferred closing direction, degrees, or 'none'")
    ap.add_argument("--prefer-highest", action="store_true",
                    help="try grasps on the highest segment first (see grasp.prefer_highest)")
    ap.add_argument("--n", type=int, default=50, help="successful demos wanted per folder")
    ap.add_argument("--replay", type=int, default=10, help="demos to replay afterwards, per folder")
    ap.add_argument("--out", default=None,
                    help="default: data/demos/<object> or data/demos/<set>_<n objects>")
    args = ap.parse_args()

    if args.object_set:
        runs = [(f"{args.object_set}_{args.n_objects}" + ("_highest" if args.prefer_highest else ""),
                 demo_config(object_set=args.object_set, n_objects=args.n_objects, closing_yaw=args.closing_yaw,
                             prefer_highest=args.prefer_highest))]
    else:
        if args.n_objects != 1:
            ap.error("--n-objects needs --object-set")
        if args.prefer_highest:
            ap.error("--prefer-highest needs --object-set")
        if args.out and len(args.object) > 1:
            ap.error("--out takes one folder: record one object at a time")
        runs = [(name, demo_config(name, closing_yaw=args.closing_yaw)) for name in args.object]

    failed = False
    for folder, cfg in runs:
        print(f"--- {folder}", flush=True)
        failed |= not record(args.out or os.path.join(ROOT, "data", "demos", folder), cfg, args.n, args.replay)
    if failed:
        sys.exit(1)


def record(out: str, cfg, n: int, n_replay: int) -> bool:
    """Fill `out` up to n demos, then replay some. False if too few replays succeed."""
    os.makedirs(out, exist_ok=True)
    paths = sorted(glob.glob(os.path.join(out, "demo_?????.npz")))
    seed = max((int(p[-9:-4]) + 1 for p in paths), default=SEED0)
    tried = 0
    t = time.time()
    while len(paths) < n:
        res, demo = record_demo(seed, cfg)
        tried += 1
        if demo is None:
            print(f"seed {seed}: {res.outcome}, not kept", flush=True)
        else:
            path = os.path.join(out, f"demo_{seed:05d}.npz")
            np.savez_compressed(path + ".tmp.npz", **demo)
            os.replace(path + ".tmp.npz", path)  # an interrupted run leaves no half demo
            paths.append(path)
            print(f"seed {seed}: {len(demo['action'])} frames ({len(paths)}/{n})", flush=True)
        seed += 1
    if tried:
        print(f"recorded in {time.time() - t:.0f} s, {tried} trials tried")

    check = paths[:n_replay]
    if not check:
        return True
    ok = 0
    for path in check:
        with np.load(path) as demo:
            s = int(demo["seed"])
            won = replay(s, cfg, demo["action"])
        ok += won
        print(f"replay seed {s}: {'success' if won else 'FAILED'}", flush=True)
    print(f"replay: {ok}/{len(check)} succeeded")
    return ok >= 0.9 * len(check)


if __name__ == "__main__":
    main()
