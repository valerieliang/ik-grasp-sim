"""Record the GIFs embedded in README.md into docs/media/.

Each scenario lists the outcome it is meant to show. The simulation is
deterministic for a given seed and settings, so these should reproduce; if a
code change alters an outcome the script says so, and the README caption
needs checking.

    python scripts/make_readme_gifs.py            # all scenarios
    python scripts/make_readme_gifs.py slip       # only names containing "slip"
"""

import os
import sys
from dataclasses import dataclass

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ik_grasp_sim.pick import TrialConfig, run_trial  # noqa: E402
from ik_grasp_sim.recording import Recorder, View  # noqa: E402

OUT_DIR = os.path.join(os.path.dirname(__file__), "..", "docs", "media")


@dataclass
class Scenario:
    name: str
    seed: int
    cfg: TrialConfig
    expect: str
    caption: str
    view: View = None


SCENARIOS = [
    Scenario("clutter_success", 0, TrialConfig(n_objects=4, n_cameras=3), "success",
             "4 objects, 3 cameras: plan, pick, lift"),
    Scenario("single_view_no_grasp", 0, TrialConfig(n_objects=4, n_cameras=1), "no_grasp",
             "same scene, 1 camera: back faces never seen"),
    Scenario("flat_box_2_cameras", 9, TrialConfig(n_objects=1, n_cameras=2, depth_noise=False), "no_grasp",
             "flat box, 2 cameras: no antipodal pair"),
    Scenario("flat_box_3_cameras", 9, TrialConfig(n_objects=1, n_cameras=3, depth_noise=False), "success",
             "flat box, 3 cameras: third view finds the far side"),
    Scenario("tuna_can_width_limit", 3, TrialConfig(n_objects=1, n_cameras=3), "no_grasp",
             "7 cm tuna can: wider than the hand allows"),
    Scenario("pose_error_slip", 16, TrialConfig(n_objects=1, n_cameras=3, pose_noise=0.01), "slip",
             "can, grasp executed 1 cm off: slip"),
    Scenario("pose_error_collision", 20, TrialConfig(n_objects=1, n_cameras=3, pose_noise=0.02), "collision",
             "ball, grasp executed 2 cm off: hand bumps it first"),
]


def record(sc: Scenario, out_dir: str) -> tuple[str, str]:
    rec = Recorder(width=420, height=315, fps=12, view=sc.view, caption=sc.caption)
    result = run_trial(sc.seed, sc.cfg, rec.hooks())
    rec.finish(result)
    path = os.path.join(out_dir, sc.name + ".gif")
    rec.save(path)
    return result.outcome, path


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    filt = sys.argv[1] if len(sys.argv) > 1 else ""
    mismatches = 0
    for sc in SCENARIOS:
        if filt not in sc.name:
            continue
        outcome, path = record(sc, OUT_DIR)
        flag = "ok" if outcome == sc.expect else f"EXPECTED {sc.expect}"
        mismatches += outcome != sc.expect
        print(f"{sc.name:24s} {outcome:10s} {flag:20s} {os.path.getsize(path) / 1e6:.1f} MB", flush=True)
    if mismatches:
        print(f"{mismatches} scenario(s) changed outcome: check the README captions.")
        sys.exit(1)


if __name__ == "__main__":
    main()
