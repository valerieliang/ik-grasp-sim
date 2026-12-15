"""Stretch A: run trained LeRobot policies on simulator scenes (run it with .venv-learn).

    .venv-learn/Scripts/python scripts/eval_policy.py CHECKPOINT [CHECKPOINT ...] --seeds 7000:7050 \
        --classical --out results/policy_check.csv

A CHECKPOINT is a .../checkpoints/<step>/pretrained_model directory written by
lerobot-train. --seeds takes a range (first:end) or a comma-separated list.
Each scene gets one rollout per checkpoint (see ik_grasp_sim/policy.py).
--classical also runs the classical stack on the same scenes, with the closing
preference the demos were recorded with. --out writes one CSV row per trial and,
next to it, a .md summary with 95% Wilson intervals.
"""

import argparse
import csv
import os
import sys
from dataclasses import asdict

os.environ.setdefault("HF_HUB_OFFLINE", "1")

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)

from ik_grasp_sim import evaluation as ev  # noqa: E402
from ik_grasp_sim.demos import DEMO_CLOSING_YAW  # noqa: E402
from ik_grasp_sim.experiment import run_grid, wilson  # noqa: E402
from ik_grasp_sim.pick import TrialConfig  # noqa: E402
from ik_grasp_sim.policy import rollout  # noqa: E402
from ik_grasp_sim.scene import CAMERAS  # noqa: E402

COLUMNS = ["method", "seed", "success", "held_at_end", "max_lift", "touched", "success_time", "outcome"]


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


def summary(rows: list[dict]) -> str:
    lines = ["| method | successes | 95% Wilson interval | still held at the end |", "|---|---|---|---|"]
    for method in dict.fromkeys(r["method"] for r in rows):
        group = [r for r in rows if r["method"] == method]
        k, n = sum(r["success"] for r in group), len(group)
        lo, hi = wilson(k, n)
        held = "" if method == "classical" else str(sum(r["held_at_end"] for r in group))
        lines.append(f"| {method} | {k} of {n} | {100 * lo:.0f} to {100 * hi:.0f}% | {held} |")
    return "\n".join(lines) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("checkpoints", nargs="+")
    ap.add_argument("--seeds", type=parse_seeds, default=parse_seeds(f"{ev.SEED0}:{ev.SEED0 + 50}"))
    ap.add_argument("--object", default="018_plum")
    ap.add_argument("--classical", action="store_true", help="also run the classical stack on these seeds")
    ap.add_argument("--out", default=None, help="CSV with one row per trial")
    args = ap.parse_args()

    cfg = TrialConfig(n_objects=1, object_names=(args.object,), object_set="ycb", layout="pile")
    rows = []
    for checkpoint in args.checkpoints:
        method, policy = method_name(checkpoint), LeRobotPolicy(checkpoint)
        for seed in args.seeds:
            policy.reset()
            r = rollout(seed, cfg, policy)
            rows.append({"method": method, **asdict(r), "outcome": ""})
            print(f"{method} seed {seed}: {'success' if r.success else 'FAILED'}  lift {100 * r.max_lift:.0f} cm, "
                  f"pads {'touched' if r.touched else 'never touched'}", flush=True)
    if args.classical:
        classical = TrialConfig(n_objects=1, object_names=(args.object,), object_set="ycb", layout="pile",
                                segmenter="convex", closing_yaw=DEMO_CLOSING_YAW, **ev.REFERENCE)
        for r in run_grid([classical], args.seeds, progress=False):
            rows.append({"method": "classical", "seed": r["seed"], "success": r["outcome"] == "success",
                         "outcome": r["outcome"]})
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
