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

from ik_grasp_sim.pick import TrialConfig, run_clearing, run_trial  # noqa: E402
from ik_grasp_sim.recording import Recorder, View  # noqa: E402

OUT_DIR = os.path.join(os.path.dirname(__file__), "..", "docs", "media")


@dataclass
class Scenario:
    name: str
    seed: int
    cfg: TrialConfig
    expect: str
    caption: str
    clear: bool = False  # keep picking until the table is clear (pick.run_clearing)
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
    # Milestone 2: piles and segmentation.
    Scenario("pile_euclidean_merged", 1001,
             TrialConfig(n_objects=4, n_cameras=3, layout="pile", segmenter="euclidean"), "no_grasp",
             "pile, euclidean clusters: one merged blob"),
    Scenario("pile_convex_split", 1001,
             TrialConfig(n_objects=4, n_cameras=3, layout="pile", segmenter="convex"), "success",
             "same pile, convex segmentation: split at creases"),
    Scenario("pile_8_objects", 2,
             TrialConfig(n_objects=8, n_cameras=3, layout="pile", segmenter="convex"), "success",
             "8-object pile, convex segmentation"),
    Scenario("clear_table_3", 0, TrialConfig(n_objects=3, n_cameras=3), "cleared",
             "clearing the table: pick, carry to a bin, look again", clear=True),
    # Milestone 2: YCB meshes (need data/ycb: python -I scripts/prepare_ycb.py).
    Scenario("ycb_pile_8", 2005,
             TrialConfig(n_objects=8, n_cameras=3, layout="pile", segmenter="convex", object_set="ycb"), "success",
             "8 YCB objects in a pile"),
    Scenario("ycb_pile_euclidean_fail", 2002,
             TrialConfig(n_objects=4, n_cameras=3, layout="pile", segmenter="euclidean", object_set="ycb"), "no_grasp",
             "YCB pile, euclidean clusters: merged blob"),
    Scenario("ycb_marker_too_thin", 2000,
             TrialConfig(n_objects=1, n_cameras=3, object_set="ycb", object_names=("040_large_marker",)), "no_grasp",
             "YCB marker, 2 cm thick: no grasp fits"),
]


def record(sc: Scenario, out_dir: str) -> tuple[str, str]:
    rec = Recorder(width=420, height=315, fps=12, view=sc.view, caption=sc.caption)
    result = (run_clearing if sc.clear else run_trial)(sc.seed, sc.cfg, rec.hooks())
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
