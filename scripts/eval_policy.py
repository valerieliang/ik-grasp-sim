"""Stretch A: run trained LeRobot policies on simulator scenes (run it with .venv-learn).

    .venv-learn/Scripts/python scripts/eval_policy.py CHECKPOINT [CHECKPOINT ...] --seeds 7000:7050 \
        --classical --out results/policy_check.csv

A CHECKPOINT is a .../checkpoints/<step>/pretrained_model directory written by
lerobot-train. --seeds takes a range (first:end) or a comma-separated list.
Each scene gets one rollout per checkpoint (see ik_grasp_sim/policy.py). Scenes
are set as in record_demos.py: one object (--object, several names are tested in
turn) or --n-objects drawn from --object-set. A failed rollout is labelled
never_touched, not_lifted or not_held.
--classical also runs the classical stack on the same scenes, with the closing
preference the demos were recorded with. --out writes one CSV row per trial and,
next to it, a .md summary with 95% Wilson intervals.
"""

import argparse
import csv
import os
import sys
from collections import Counter
from dataclasses import asdict

os.environ.setdefault("HF_HUB_OFFLINE", "1")

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)

from ik_grasp_sim import evaluation as ev  # noqa: E402
from ik_grasp_sim.demos import DEMO_CLOSING_YAW, demo_config  # noqa: E402
from ik_grasp_sim.experiment import run_grid, wilson  # noqa: E402
from ik_grasp_sim.policy import failure_reason, rollout  # noqa: E402
from ik_grasp_sim.scene import CAMERAS, CATALOGUE_NAMES, make_scene  # noqa: E402

COLUMNS = ["method", "seed", "success", "held_at_end", "max_lift", "touched", "success_time", "outcome", "objects"]


class LeRobotPolicy:
    def __init__(self, checkpoint: str, device: str = "cuda"):
        # imported here so the worker processes of the classical run do not load torch
        import torch
        from lerobot.policies.act.modeling_act import ACTPolicy
        from lerobot.policies.factory import make_pre_post_processors

        self.torch = torch
        self.policy = ACTPolicy.from_pretrained(checkpoint).to(device).eval()
        self.pre, self.post = make_pre_post_processors(self.policy.config, pretrained_path=checkpoint)

    def reset(self):
        self.policy.reset()

    def __call__(self, obs: dict):
        torch = self.torch
        batch = {f"observation.images.{c.name}":
                 torch.from_numpy(obs[f"rgb_{c.name}"]).permute(2, 0, 1).float() / 255 for c in CAMERAS}
        batch["observation.state"] = torch.from_numpy(obs["state"])
        with torch.inference_mode():
            action = self.post(self.policy.select_action(self.pre(batch)))
        return action.squeeze(0).cpu().numpy()


def parse_seeds(text: str) -> list[int]:
    if ":" in text:
        first, end = text.split(":")
        return list(range(int(first), int(end)))
    return [int(s) for s in text.split(",")]


def method_name(checkpoint: str) -> str:
    """'act_030000' for .../checkpoints/030000/pretrained_model."""
    return "act_" + os.path.basename(os.path.dirname(os.path.normpath(checkpoint)))


def closing_yaw(text: str) -> float | None:
    return None if text == "none" else float(text)


def summary(rows: list[dict]) -> str:
    """Successes and failure counts per method, then per object if scenes hold one."""
    methods = list(dict.fromkeys(r["method"] for r in rows))
    lines = ["| method | successes | 95% Wilson interval | still held at the end | failures |",
             "|---|---|---|---|---|"]
    for method in methods:
        group = [r for r in rows if r["method"] == method]
        k, n = sum(r["success"] for r in group), len(group)
        lo, hi = wilson(k, n)
        held = "" if method == "classical" else str(sum(r["held_at_end"] for r in group))
        fails = Counter(r["outcome"] for r in group if not r["success"])
        why = ", ".join(f"{name} {count}" for name, count in fails.most_common())
        lines.append(f"| {method} | {k} of {n} | {100 * lo:.0f} to {100 * hi:.0f}% | {held} | {why} |")
    names = sorted({r["objects"] for r in rows})
    if len(names) > 1 and not any("+" in name for name in names):
        lines += ["", "| object | " + " | ".join(methods) + " |", "|---" * (len(methods) + 1) + "|"]
        for name in names:
            cells = []
            for method in methods:
                group = [r for r in rows if r["method"] == method and r["objects"] == name]
                cells.append(f"{sum(r['success'] for r in group)} of {len(group)}")
            lines.append(f"| {name} | " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("checkpoints", nargs="+")
    ap.add_argument("--seeds", type=parse_seeds, default=parse_seeds(f"{ev.SEED0}:{ev.SEED0 + 50}"))
    what = ap.add_mutually_exclusive_group()
    what.add_argument("--object", nargs="+", default=["018_plum"], help="one object per scene")
    what.add_argument("--object-set", choices=CATALOGUE_NAMES, help="draw each scene's objects from a set")
    ap.add_argument("--n-objects", type=int, default=1, help="objects per scene, with --object-set")
    ap.add_argument("--closing-yaw", type=closing_yaw, default=DEMO_CLOSING_YAW,
                    help="as the demos were recorded, for --classical: degrees or 'none'")
    ap.add_argument("--prefer-highest", action="store_true",
                    help="for --classical: grasps on the highest segment first, as the demos were recorded")
    ap.add_argument("--classical", action="store_true", help="also run the classical stack on these seeds")
    ap.add_argument("--out", default=None, help="CSV with one row per trial")
    args = ap.parse_args()

    if args.object_set:
        cfgs = [demo_config(object_set=args.object_set, n_objects=args.n_objects, closing_yaw=args.closing_yaw,
                            prefer_highest=args.prefer_highest)]
    else:
        if args.n_objects != 1:
            ap.error("--n-objects needs --object-set")
        if args.prefer_highest:
            ap.error("--prefer-highest needs --object-set")
        cfgs = [demo_config(name, closing_yaw=args.closing_yaw) for name in args.object]

    rows = []
    for checkpoint in args.checkpoints:
        method, policy = method_name(checkpoint), LeRobotPolicy(checkpoint)
        for cfg in cfgs:
            for seed in args.seeds:
                sc = make_scene(cfg.n_objects, seed, object_names=cfg.object_names, layout=cfg.layout,
                                object_set=cfg.object_set)
                objects = "+".join(o.name for o in sc.objects)
                policy.reset()
                r = rollout(seed, cfg, policy)
                rows.append({"method": method, **asdict(r), "outcome": failure_reason(r), "objects": objects})
                print(f"{method} {objects} seed {seed}: {'success' if r.success else failure_reason(r)}  "
                      f"lift {100 * r.max_lift:.0f} cm", flush=True)
    if args.classical:
        for r in run_grid(cfgs, args.seeds, progress=False):
            won = r["outcome"] == "success"
            rows.append({"method": "classical", "seed": r["seed"], "success": won,
                         "outcome": "" if won else r["outcome"], "objects": r["scene_objects"]})
    text = summary(rows)
    print(text)
    if args.out:
        os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
        with open(args.out, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=COLUMNS, lineterminator="\n")
            w.writeheader()
            w.writerows(rows)
        with open(os.path.splitext(args.out)[0] + ".md", "w", encoding="utf-8", newline="\n") as f:
            f.write(text)


if __name__ == "__main__":
    main()
