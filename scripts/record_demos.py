"""Stretch A: record demos of the classical stack, then check that they replay.

    python -I scripts/record_demos.py

Records successful trials, one .npz per demo (see ik_grasp_sim/demos.py), from
seed 20000 upwards until there are --n of them. Demos already on disk are kept,
so --n 100 adds to a run of 50. Then replays the first --replay demos from their
20 Hz actions; at least 90% must succeed, or the script exits with status 1.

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

from ik_grasp_sim import evaluation as ev  # noqa: E402
from ik_grasp_sim.demos import DEMO_CLOSING_YAW, record_demo, replay  # noqa: E402
from ik_grasp_sim.pick import TrialConfig  # noqa: E402

SEED0 = 20000  # never overlaps the test scenes (ev.SEED0 onwards)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--object", default="018_plum")
    ap.add_argument("--n", type=int, default=50, help="successful demos wanted")
    ap.add_argument("--replay", type=int, default=10, help="demos to replay afterwards")
    ap.add_argument("--out", default=None, help="default: data/demos/<object>")
    args = ap.parse_args()
    out = args.out or os.path.join(ROOT, "data", "demos", args.object)
    os.makedirs(out, exist_ok=True)

    cfg = TrialConfig(n_objects=1, object_names=(args.object,), object_set="ycb", layout="pile",
                      segmenter="convex", closing_yaw=DEMO_CLOSING_YAW, **ev.REFERENCE)

    paths = sorted(glob.glob(os.path.join(out, "demo_*.npz")))
    seed = max((int(p[-9:-4]) + 1 for p in paths), default=SEED0)
    tried = 0
    t = time.time()
    while len(paths) < args.n:
        res, demo = record_demo(seed, cfg)
        tried += 1
        if demo is None:
            print(f"seed {seed}: {res.outcome}, not kept", flush=True)
        else:
            path = os.path.join(out, f"demo_{seed:05d}.npz")
            np.savez_compressed(path + ".tmp.npz", **demo)
            os.replace(path + ".tmp.npz", path)  # an interrupted run leaves no half demo
            paths.append(path)
            print(f"seed {seed}: {len(demo['action'])} frames ({len(paths)}/{args.n})", flush=True)
        seed += 1
    if tried:
        print(f"recorded in {time.time() - t:.0f} s, {tried} trials tried")

    check = paths[: args.replay]
    if not check:
        return
    ok = 0
    for path in check:
        with np.load(path) as demo:
            s = int(demo["seed"])
            won = replay(s, cfg, demo["action"])
        ok += won
        print(f"replay seed {s}: {'success' if won else 'FAILED'}", flush=True)
    print(f"replay: {ok}/{len(check)} succeeded")
    if ok < 0.9 * len(check):
        sys.exit(1)


if __name__ == "__main__":
    main()
