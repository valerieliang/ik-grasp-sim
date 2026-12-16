"""Stretch A: turn recorded demos into a LeRobotDataset (run it with .venv-learn).

    .venv-learn/Scripts/python -I scripts/make_lerobot_dataset.py

Reads the .npz demos written by scripts/record_demos.py from one or more folders
(--demos; folder by folder, each in seed order) and writes a dataset with the images saved as PNG (no video encoding, so no
ffmpeg). --episodes 5 takes the first five only, for the overfitting check.
"""

import argparse
import glob
import os
import sys

# Nothing here needs the Hub.
os.environ.setdefault("HF_HUB_OFFLINE", "1")

import numpy as np  # noqa: E402
from lerobot.datasets.lerobot_dataset import LeRobotDataset  # noqa: E402

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)

from ik_grasp_sim.demos import FPS, OBS_H, OBS_W  # noqa: E402
from ik_grasp_sim.scene import CAMERAS  # noqa: E402

JOINTS = [f"joint{i}" for i in range(1, 8)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--demos", nargs="+", default=[os.path.join(ROOT, "data", "demos", "018_plum")])
    ap.add_argument("--out", default=os.path.join(ROOT, "data", "lerobot", "plum"), help="must not exist yet")
    ap.add_argument("--episodes", type=int, default=None, help="default: every demo")
    ap.add_argument("--task", default="pick up an object")
    args = ap.parse_args()

    paths = []
    for folder in args.demos:
        found = sorted(glob.glob(os.path.join(folder, "demo_?????.npz")))
        if not found:
            sys.exit(f"no demos in {folder}: run scripts/record_demos.py")
        paths += found
    paths = paths[: args.episodes]
    if os.path.exists(args.out):
        sys.exit(f"{args.out} exists: delete it or pass another --out")

    image = {"dtype": "image", "shape": (OBS_H, OBS_W, 3), "names": ["height", "width", "channels"]}
    features = {f"observation.images.{c.name}": image for c in CAMERAS}
    features["observation.state"] = {"dtype": "float32", "shape": (8,), "names": JOINTS + ["finger_width"]}
    features["action"] = {"dtype": "float32", "shape": (8,), "names": JOINTS + ["gripper"]}
    ds = LeRobotDataset.create(repo_id=f"local/{os.path.basename(os.path.normpath(args.out))}", fps=FPS, features=features, root=args.out,
                               use_videos=False, image_writer_threads=4)
    for path in paths:
        with np.load(path) as demo:
            demo = dict(demo)  # read each array once, not once per frame
        for t in range(len(demo["action"])):
            frame = {f"observation.images.{c.name}": demo[f"rgb_{c.name}"][t] for c in CAMERAS}
            frame["observation.state"] = demo["state"][t]
            frame["action"] = demo["action"][t]
            frame["task"] = args.task
            ds.add_frame(frame)
        ds.save_episode()
    ds.finalize()
    print(f"wrote {ds.meta.total_episodes} episodes, {ds.meta.total_frames} frames to {args.out}")


if __name__ == "__main__":
    main()
