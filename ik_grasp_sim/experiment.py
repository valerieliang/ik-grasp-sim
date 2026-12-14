"""Run a grid of pick trials with paired seeds and summarise them.

Every condition uses the same scene seeds, so differences between cells come
from the factor, not from different object layouts.
"""

import csv
import itertools
import os
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict

import numpy as np

from .pick import TrialConfig, TrialResult, run_trial

OUTCOMES = ["success", "perception_miss", "no_grasp", "no_ik", "planning_failure", "collision", "slip", "drop"]


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    """95% Wilson score interval for k successes out of n."""
    if n == 0:
        return (float("nan"), float("nan"))
    p = k / n
    den = 1 + z**2 / n
    c = (p + z**2 / (2 * n)) / den
    h = z * np.sqrt(p * (1 - p) / n + z**2 / (4 * n**2)) / den
    return (max(0.0, c - h), min(1.0, c + h))


def _job(args):
    seed, cfg = args
    try:
        return asdict(run_trial(seed, cfg))
    except Exception as e:  # keep the grid running; record the crash
        return asdict(
            TrialResult(seed, cfg.n_objects, cfg.n_cameras, cfg.depth_noise, cfg.pose_noise,
                        f"error:{type(e).__name__}", layout=cfg.layout, segmenter=cfg.segmenter,
                        object_set=cfg.object_set, planner=cfg.planner,
                        controller=cfg.controller, force_stop=cfg.force_stop)
        )


def run_grid(configs: list[TrialConfig], seeds, workers: int | None = None, progress=True) -> list[dict]:
    jobs = [(s, c) for c in configs for s in seeds]
    # Each worker holds a GL context and imports MuJoCo; more than a few can
    # exhaust memory on a laptop.
    workers = workers or min(4, max(1, (os.cpu_count() or 2) - 1))
    rows = []
    with ProcessPoolExecutor(max_workers=workers) as pool:
        for i, row in enumerate(pool.map(_job, jobs, chunksize=4)):
            rows.append(row)
            if progress and (i + 1) % 50 == 0:
                print(f"  {i + 1}/{len(jobs)} trials", flush=True)
    return rows


def write_csv(rows: list[dict], path: str):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def read_csv(path: str) -> list[dict]:
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        for k in ("n_objects", "n_cameras"):
            r[k] = int(r[k])
        r["depth_noise"] = r["depth_noise"] == "True"
        r["pose_noise"] = float(r["pose_noise"])
        # CSVs from milestone 1 predate these columns.
        r.setdefault("layout", "spread")
        r.setdefault("segmenter", "euclidean")
        r.setdefault("object_set", "primitive")
        r.setdefault("planner", "straight")
        r.setdefault("controller", "servo")
        r["force_stop"] = float(r.get("force_stop", 0.0))
    return rows


def _held_out_names() -> set:
    """YCB objects reserved for the learned-policy comparison (empty if YCB is not prepared)."""
    try:
        from .scene import load_ycb

        return set(load_ycb()[1]["held_out"])
    except FileNotFoundError:
        return set()


def _pct(k, n):
    lo, hi = wilson(k, n)
    return f"{100 * k / n:.0f}% [{100 * lo:.0f}, {100 * hi:.0f}]"


def _motion_label(r):
    """Planner, plus the controller and force stop when they are not the defaults."""
    label = r["planner"]
    if r.get("controller", "servo") != "servo":
        label += f" + {r['controller']}"
    if float(r.get("force_stop", 0.0)) > 0:
        label += f" + stop {float(r['force_stop']):.0f} N"
    return label


def _cell_key(r):
    return (r["object_set"], r["layout"], r["segmenter"], r["n_objects"], r["n_cameras"],
            r["depth_noise"], r["pose_noise"], _motion_label(r))


def summarise(rows: list[dict]) -> str:
    cells = defaultdict(list)
    for r in rows:
        cells[_cell_key(r)].append(r)
    out = ["## Success by condition", "",
           "Success rate with 95% Wilson interval. Failure columns count trials.", "",
           "| objects from | layout | segmenter | objects | cameras | depth noise | pose noise | planner | n | success | "
           + " | ".join(OUTCOMES[1:]) + " | median s/trial |",
           "|" + "---|" * (10 + len(OUTCOMES)) ]
    for key in sorted(cells):
        rs = cells[key]
        c = Counter(r["outcome"] for r in rs)
        n = len(rs)
        t = np.median([float(r["t_perception"]) + float(r["t_grasp"]) + float(r["t_ik"]) + float(r["t_execute"]) for r in rs])
        out.append(
            f"| {key[0]} | {key[1]} | {key[2]} | {key[3]} | {key[4]} | {'D435-like' if key[5] else 'off'} | {key[6] * 1000:.0f} mm | {key[7]} | {n} | "
            f"{_pct(c['success'], n)} | " + " | ".join(str(c[o]) for o in OUTCOMES[1:]) + f" | {t:.1f} |"
        )

    # Segmentation quality, where the CSV has it.
    seg_rows = [r for r in rows if "seg_visible" in r and not str(r["outcome"]).startswith("error")]
    if seg_rows:
        out += ["", "## Segmentation quality", "",
                "Scored with ground-truth labels on the points above the table. An object counts as "
                "correctly segmented when its best-matching segment has IoU >= 0.5. A merged segment "
                "holds >= 30% of each of two or more objects; a split object has >= 20% of its "
                "points in each of two segments.", "",
                "| objects from | layout | segmenter | objects | cameras | depth noise | visible objects | correctly segmented | merged segments | split objects | mean IoU |",
                "|---|---|---|---|---|---|---|---|---|---|---|"]
        seg_cells = defaultdict(list)
        for r in seg_rows:
            seg_cells[_cell_key(r)[:6]].append(r)
        for key in sorted(seg_cells):
            rs = seg_cells[key]
            vis = sum(int(r["seg_visible"]) for r in rs)
            cor = sum(int(r["seg_correct"]) for r in rs)
            ious = [float(r["seg_mean_iou"]) for r in rs if str(r["seg_mean_iou"]) != "nan"]
            out.append(
                f"| {key[0]} | {key[1]} | {key[2]} | {key[3]} | {key[4]} | {'D435-like' if key[5] else 'off'} | {vis} | "
                f"{_pct(cor, vis) if vis else '-'} | {sum(int(r['seg_merged']) for r in rs)} | "
                f"{sum(int(r['seg_split']) for r in rs)} | {np.mean(ious):.2f} |"
            )
    errors = Counter(r["outcome"] for r in rows if r["outcome"].startswith("error"))
    if errors:
        out += ["", f"Crashed trials: {dict(errors)}"]

    # Per-object success where the target is unambiguous: one object in the scene.
    singles = [r for r in rows if r["n_objects"] == 1]
    if singles:
        out += ["", "## Single-object success by object and camera count", "",
                "Pooled over depth-noise settings. Objects are attributed by ground truth.", ""]
        cams = sorted({r["n_cameras"] for r in singles})
        out.append("| object | " + " | ".join(f"{c} cam" for c in cams) + " |")
        out.append("|---|" + "---|" * len(cams))
        held_out = _held_out_names()
        names = sorted({r["scene_objects"] for r in singles})
        for name in names:
            cellstr = []
            for c in cams:
                rs = [r for r in singles if r["n_cameras"] == c and r["scene_objects"] == name]
                k = sum(r["outcome"] == "success" for r in rs)
                cellstr.append(_pct(k, len(rs)) + f" (n={len(rs)})" if rs else "-")
            out.append(f"| {name}{' (held out)' if name in held_out else ''} | " + " | ".join(cellstr) + " |")
    return "\n".join(out)


def grid(objects=(1, 4), cameras=(1, 2, 3), noise=(False, True), pose_noise=(0.0,),
         layouts=("spread",), segmenters=("euclidean",), object_set="primitive", planners=("straight",)):
    return [
        TrialConfig(n_objects=o, n_cameras=c, depth_noise=dn, pose_noise=pn, layout=lay,
                    segmenter=sg, object_set=object_set, planner=pl)
        for lay, sg, o, c, dn, pn, pl in itertools.product(layouts, segmenters, objects, cameras, noise, pose_noise, planners)
    ]
