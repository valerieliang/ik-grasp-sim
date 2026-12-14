"""Record pick trials to animated GIFs, without opening a window.

    python scripts/record.py --seed 0 --out clip.gif
    python scripts/record.py --seed 0 --cameras 1 --out single_view.gif
    python scripts/record.py --seed 5 --objects 1 --azimuth 200 --out side.gif

Each clip shows the planner's view (point cloud, candidate grasps, chosen
grasp) while the camera orbits, then the pick in real time, then the result.
Options match scripts/watch.py; see --help. To record what you watch live,
use `scripts/watch.py --record clip.gif` instead.
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ik_grasp_sim.pick import TrialConfig, run_clearing, run_trial  # noqa: E402
from ik_grasp_sim.recording import Recorder, View  # noqa: E402


def add_view_args(ap):
    v = View()
    ap.add_argument("--width", type=int, default=480, help="pixels (max 640)")
    ap.add_argument("--height", type=int, default=360, help="pixels (max 480)")
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--azimuth", type=float, default=v.azimuth, help="camera angle around the table, degrees")
    ap.add_argument("--elevation", type=float, default=v.elevation, help="degrees, negative looks down")
    ap.add_argument("--distance", type=float, default=v.distance, help="metres from the table centre")
    ap.add_argument("--no-cloud", action="store_true", help="hide the point cloud in the clip")


def recorder_from_args(args, caption: str) -> Recorder:
    view = View(azimuth=args.azimuth, elevation=args.elevation, distance=args.distance)
    return Recorder(
        width=min(args.width, 640), height=min(args.height, 480), fps=args.fps,
        view=view, caption=caption, show_cloud=not args.no_cloud,
    )


def caption_for(seed, cfg: TrialConfig) -> str:
    parts = [f"seed {seed}", f"{cfg.n_objects} object{'s' if cfg.n_objects > 1 else ''}",
             f"{cfg.n_cameras} camera{'s' if cfg.n_cameras > 1 else ''}",
             "depth noise" if cfg.depth_noise else "no noise"]
    if cfg.pose_noise:
        parts.append(f"{cfg.pose_noise * 1000:.0f} mm pose error")
    if cfg.controller != "servo":
        parts.append(f"{cfg.controller} control")
    if cfg.force_stop:
        parts.append(f"{cfg.force_stop:.0f} N force stop")
    if cfg.layout == "pile":
        parts.insert(1, "pile")
    if cfg.object_set != "primitive":
        parts.insert(1, "YCB")
    if cfg.segmenter != "euclidean":
        parts.append(f"{cfg.segmenter} segmentation")
    return " | ".join(parts)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--objects", type=int, default=4)
    ap.add_argument("--cameras", type=int, default=3, choices=[1, 2, 3])
    ap.add_argument("--no-noise", action="store_true")
    ap.add_argument("--pose-noise", type=float, default=0.0, help="grasp position error in metres")
    ap.add_argument("--controller", default="servo", choices=["servo", "impedance"],
                    help="impedance: torque control, compliant from the approach onwards")
    ap.add_argument("--force-stop", type=float, default=0.0,
                    help="stop the approach above this contact force in newtons (0 = never)")
    ap.add_argument("--object-set", default="primitive",
                    choices=["primitive", "ycb", "ycb_seen", "ycb_heldout"],
                    help="where random objects come from (ycb needs: python -I scripts/prepare_ycb.py)")
    ap.add_argument("--layout", default="spread", choices=["spread", "pile"],
                    help="spread: objects apart and upright; pile: dropped into a touching heap")
    ap.add_argument("--segmenter", default=None, choices=["euclidean", "convex"],
                    help="default: euclidean for spread, convex for pile")
    ap.add_argument("--clear", action="store_true",
                    help="keep picking, carrying each object to a bin, until the table is clear or no grasp is found")
    ap.add_argument("--caption", default=None, help="first caption line (default: the settings)")
    ap.add_argument("--out", default=None, help="GIF path (default: clips/seed<N>.gif)")
    add_view_args(ap)
    args = ap.parse_args()

    cfg = TrialConfig(n_objects=args.objects, n_cameras=args.cameras,
                      depth_noise=not args.no_noise, pose_noise=args.pose_noise,
                      layout=args.layout,
                      controller=args.controller, force_stop=args.force_stop,
                      object_set=args.object_set,
                      segmenter=args.segmenter or ("convex" if args.layout == "pile" else "euclidean"))
    out = args.out or os.path.join("clips", f"seed{args.seed}.gif")
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    rec = recorder_from_args(args, args.caption or caption_for(args.seed, cfg))
    result = (run_clearing if args.clear else run_trial)(args.seed, cfg, rec.hooks())
    rec.finish(result)
    n = len(rec.frames)
    rec.save(out)
    print(f"{result.outcome} ({result.picked or result.target or '-'}), scene {result.scene_objects}")
    print(f"wrote {out}: {n} frames, {os.path.getsize(out) / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
