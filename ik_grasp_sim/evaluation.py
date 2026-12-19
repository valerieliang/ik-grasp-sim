"""The milestone 5 evaluation grid: what is run, and the tables built from it.

Three blocks of trials, all on YCB objects dropped into piles with convex
segmentation, so the clutter level is the only thing that changes about the
scene:

  grid     the full factorial of section 3 of the proposal: clutter x cameras x
           depth noise x planner x controller x grasp-pose error.
  objects  each YCB object alone, at the reference condition (per-object success).
  straight the reference condition without collision checking, to show what the
           checker costs or saves.

Every cell of a clutter level uses the same scene seeds.
"""

import csv
import itertools
import multiprocessing as mp
import os
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import fields

import numpy as np

from .experiment import OUTCOMES, _job, wilson
from .pick import TrialConfig, TrialResult

FAILURES = OUTCOMES[1:]

CLUTTER = (1, 4, 8)
CAMERA_COUNTS = (1, 2, 3)
DEPTH_NOISE = (False, True)
PLANNERS = ("rrt_connect", "ompl")
CONTROLLERS = ("servo", "impedance")
POSE_NOISE = (0.0, 0.005, 0.01)

# Factor columns, their levels, and how to write them.
FACTORS = (
    ("n_objects", "clutter (objects)", CLUTTER, str),
    ("n_cameras", "cameras", CAMERA_COUNTS, str),
    ("depth_noise", "depth noise", DEPTH_NOISE, lambda v: "D435-like" if v else "off"),
    ("pose_noise", "grasp-pose error", POSE_NOISE, lambda v: f"{v * 1000:.0f} mm"),
    ("planner", "planner", PLANNERS, str),
    ("controller", "controller", CONTROLLERS, str),
)

# The condition other blocks and the clips use: the best sensing, no added error.
REFERENCE = {"n_cameras": 3, "depth_noise": True, "pose_noise": 0.0, "planner": "rrt_connect", "controller": "servo"}

BLOCKS = ("grid", "objects", "straight")
CONTACT = 0.5  # N; below this an approach counts as contact-free
SEED0 = 7000  # clear of the seeds used to tune or evaluate earlier milestones


def _config(n_objects, object_names=None, **kw) -> TrialConfig:
    return TrialConfig(n_objects=n_objects, object_names=object_names, object_set="ycb", layout="pile",
                       segmenter="convex", **{**REFERENCE, **kw})


def jobs(trials: int, object_names, planners=PLANNERS, seed0: int = SEED0) -> list[tuple[str, int, TrialConfig]]:
    """(block, seed, config) for every trial of the evaluation."""
    seeds = range(seed0, seed0 + trials)
    out = []
    for n, cams, noise, planner, controller, pose in itertools.product(
            CLUTTER, CAMERA_COUNTS, DEPTH_NOISE, planners, CONTROLLERS, POSE_NOISE):
        cfg = _config(n, n_cameras=cams, depth_noise=noise, planner=planner, controller=controller, pose_noise=pose)
        out += [("grid", s, cfg) for s in seeds]
    for name in object_names:
        cfg = _config(1, object_names=(name,))
        out += [("objects", s, cfg) for s in seeds]
    for n in CLUTTER:
        cfg = _config(n, planner="straight")
        out += [("straight", s, cfg) for s in seeds]
    return out


# ---- Running ---------------------------------------------------------------

_INT = {f.name for f in fields(TrialResult) if f.type in (int, "int")}
_FLOAT = {f.name for f in fields(TrialResult) if f.type in (float, "float")}
_BOOL = {f.name for f in fields(TrialResult) if f.type in (bool, "bool")}
COLUMNS = ["block"] + [f.name for f in fields(TrialResult)]


def _key(block, seed, n_objects, n_cameras, depth_noise, pose_noise, planner, controller, obj):
    return (block, seed, n_objects, n_cameras, depth_noise, round(pose_noise, 6), planner, controller, obj)


def job_key(job):
    block, seed, c = job
    return _key(block, seed, c.n_objects, c.n_cameras, c.depth_noise, c.pose_noise, c.planner, c.controller,
                c.object_names[0] if block == "objects" else "")


def row_key(r):
    return _key(r["block"], r["seed"], r["n_objects"], r["n_cameras"], r["depth_noise"], r["pose_noise"],
                r["planner"], r["controller"], r["scene_objects"] if r["block"] == "objects" else "")


def read_rows(path: str) -> list[dict]:
    """Rows of a grid CSV with their types restored. A half-written last line is dropped."""
    out = []
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if None in r.values():
                continue
            for k, v in r.items():
                if k in _INT:
                    r[k] = int(v)
                elif k in _FLOAT:
                    r[k] = float(v)
                elif k in _BOOL:
                    r[k] = v == "True"
            out.append(r)
    return out


def write_rows(rows: list[dict], path: str):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def run_jobs(job_list, path: str, workers: int, resume: bool = False) -> list[dict]:
    """Run the trials, appending each to `path` as it finishes.

    With resume, trials already in the file are kept and skipped. The finished
    file is rewritten sorted, so its order does not depend on the scheduling.
    """
    wanted = {job_key(j) for j in job_list}
    done = {}
    if resume and os.path.exists(path):
        done = {row_key(r): r for r in read_rows(path) if row_key(r) in wanted and not r["outcome"].startswith("error")}
    todo = [j for j in job_list if job_key(j) not in done]
    print(f"{len(job_list)} trials, {len(done)} already done, {len(todo)} to run on {workers} workers", flush=True)

    write_rows(list(done.values()), path)
    # spawn, not fork: forking a process that has already created a GL context
    # (any earlier render) deadlocks on Linux. Windows already spawns.
    with ProcessPoolExecutor(max_workers=workers, mp_context=mp.get_context("spawn")) as pool, open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS, lineterminator="\n")
        futures = {pool.submit(_job, (seed, cfg)): (block, seed, cfg) for block, seed, cfg in todo}
        for i, fut in enumerate(as_completed(futures)):
            job = futures[fut]
            row = {"block": job[0], **fut.result()}
            if row["block"] == "objects":
                row["scene_objects"] = job[2].object_names[0]  # also set when the trial crashed
            done[job_key(job)] = row
            w.writerow(row)
            f.flush()
            if (i + 1) % 250 == 0:
                print(f"  {i + 1}/{len(todo)} trials", flush=True)
    rows = [done[job_key(j)] for j in job_list]
    write_rows(rows, path)
    return read_rows(path)


# ---- Statistics ------------------------------------------------------------


def pct(k, n) -> str:
    lo, hi = wilson(k, n)
    return f"{100 * k / n:.0f}% [{100 * lo:.0f}, {100 * hi:.0f}]"


def cluster_bootstrap(values, rng=None, n_boot: int = 4000) -> tuple[float, float, float]:
    """(mean, low, high): 95% bootstrap interval over independent scenes.

    `values` holds one number per scene: a success rate over that scene's
    trials, or a paired difference. Trials sharing a scene are not independent,
    so scenes are resampled, not trials.
    """
    v = np.asarray(values, float)
    rng = rng or np.random.default_rng(0)
    means = v[rng.integers(len(v), size=(n_boot, len(v)))].mean(axis=1)
    return float(v.mean()), float(np.percentile(means, 2.5)), float(np.percentile(means, 97.5))


def scene_rates(rows, key=("n_objects", "seed")) -> dict:
    """Success rate of each scene (clutter level, seed) over the given trials."""
    acc = defaultdict(list)
    for r in rows:
        acc[tuple(r[k] for k in key)].append(r["outcome"] == "success")
    return {k: float(np.mean(v)) for k, v in acc.items()}


def paired_effect(rows, factor: str, base, level) -> tuple[float, float, float]:
    """Success at `level` minus success at `base`, in points, paired by scene.

    Clutter levels are different scenes, so they are paired by seed only.
    """
    key = ("seed",) if factor == "n_objects" else ("n_objects", "seed")
    a = scene_rates((r for r in rows if r[factor] == base), key)
    b = scene_rates((r for r in rows if r[factor] == level), key)
    m, lo, hi = cluster_bootstrap([b[k] - a[k] for k in sorted(a.keys() & b.keys())])
    return 100 * m, 100 * lo, 100 * hi


def multi_view(rows) -> list[dict]:
    """Grid rows with two or three cameras. One camera almost always fails at
    grasp synthesis, so pooling it in would hide what the other factors do."""
    return [r for r in rows if r["n_cameras"] > 1]


def factor_rows(rows, factor: str) -> list[dict]:
    """The grid rows a factor is compared over."""
    return rows if factor == "n_cameras" else multi_view(rows)


def cell_table(rows) -> list[dict]:
    """One summary row per grid cell."""
    cells = defaultdict(list)
    for r in rows:
        if r["block"] == "grid":
            cells[tuple(r[f[0]] for f in FACTORS)].append(r)
    out = []
    for key in sorted(cells):
        rs = cells[key]
        c = Counter(r["outcome"] for r in rs)
        lo, hi = wilson(c["success"], len(rs))
        out.append({
            **{f[0]: v for f, v in zip(FACTORS, key)},
            "n": len(rs), "success": c["success"], "success_rate": round(c["success"] / len(rs), 4),
            "wilson_low": round(lo, 4), "wilson_high": round(hi, 4),
            **{o: c[o] for o in FAILURES},
        })
    return out


# ---- Markdown --------------------------------------------------------------


def _table(header: list, body: list[list]) -> list[str]:
    return ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)] + [
        "| " + " | ".join(str(c) for c in row) + " |" for row in body]


def _fmt_ci(m, lo, hi, signed=False):
    s = "+" if signed else ""
    return f"{m:{s}.0f} [{lo:{s}.0f}, {hi:{s}.0f}]"


def _reference_section(grid) -> list[str]:
    ref = [r for r in grid if all(r[k] == v for k, v in REFERENCE.items())]
    body = []
    for n in CLUTTER:
        rs = [r for r in ref if r["n_objects"] == n]
        c = Counter(r["outcome"] for r in rs)
        body.append([n, len(rs), pct(c["success"], len(rs))] + [c[o] for o in FAILURES])
    return ["## Success by clutter level, reference condition", "",
            "3 cameras, D435-like depth noise, RRT-Connect, position servo, no added pose error. "
            "95% Wilson intervals; failure columns count trials.", ""] + _table(
                ["objects", "n", "success"] + FAILURES, body)


def _marginal_section(grid) -> list[str]:
    body = []
    for factor, label, levels, fmt in FACTORS:
        rows = factor_rows(grid, factor)
        for level in levels:
            rs = [r for r in rows if r[factor] == level]
            if not rs:
                continue
            rates = scene_rates(rs)
            m, lo, hi = cluster_bootstrap(list(rates.values()))
            cells = [label, fmt(level), len(rs), _fmt_ci(100 * m, 100 * lo, 100 * hi)]
            for n in CLUTTER:
                at = [r for r in rs if r["n_objects"] == n]
                cells.append(f"{100 * np.mean([r['outcome'] == 'success' for r in at]):.0f}" if at else "-")
            if level == levels[0]:
                cells.append("-")
            else:
                cells.append(_fmt_ci(*paired_effect(rows, factor, levels[0], level), signed=True))
            body.append(cells)
    return ["## Success by factor", "",
            "Each row pools every cell with that level. All rows except the camera ones pool the 2- and "
            "3-camera cells only, because one camera almost always fails. The same scenes appear in many "
            "cells, so the interval is a 95% bootstrap over scenes, not a Wilson interval over trials. "
            "The last column is the change from the factor's first level, paired by scene (by seed for clutter, "
            "where the scenes differ), in points.", ""] + _table(
                ["factor", "level", "trials", "success %", "1 object %", "4 objects %", "8 objects %",
                 "change (points)"], body)


def _failure_section(grid) -> list[str]:
    body = []
    for factor, label, levels, fmt in FACTORS:
        rows = factor_rows(grid, factor)
        for level in levels:
            rs = [r for r in rows if r[factor] == level]
            if not rs:
                continue
            c = Counter(r["outcome"] for r in rs)
            body.append([label, fmt(level), len(rs)] + [f"{100 * c[o] / len(rs):.1f}" for o in FAILURES])
    return ["## Failure taxonomy by factor", "",
            "Percentage of trials ending in each failure, pooled as above. "
            "See [failure_taxonomy.png](failure_taxonomy.png).", ""] + _table(
                ["factor", "level", "trials"] + FAILURES, body)


def _median(values, fmt="{:.2f}"):
    v = [x for x in values if np.isfinite(x)]
    return fmt.format(np.median(v)) if v else "-"


def _secondary_section(grid) -> list[str]:
    rows = multi_view(grid)
    body = []
    for planner in PLANNERS:
        for n in CLUTTER:
            rs = [r for r in rows if r["planner"] == planner and r["n_objects"] == n]
            planned = [r for r in rs if r["plan_checks"] > 0]
            if not planned:
                continue
            free = [r["t_free"] for r in planned if r["t_free"] > 0]
            body.append([
                planner, n, len(planned),
                _median([1000 * t for t in free], "{:.0f}"),
                f"{1000 * np.percentile(free, 95):.0f}" if free else "-",
                _median([r["t_plan"] for r in planned]),
                _median([r["path_len"] for r in planned]),
            ])
    out = ["## Planning time and path length", "",
           "Trials with 2 or 3 cameras that reached the collision check. `free-space` is the time in "
           "the planner itself (home to pregrasp); `checking + planning` adds the collision checks on "
           "the approach and lift of every candidate grasp. Wall-clock times from parallel workers, "
           "so compare rows rather than reading them as absolute.", ""]
    out += _table(["planner", "objects", "trials", "free-space median ms", "free-space 95th pct ms",
                   "checking + planning median s", "median path rad"], body)
    body = []
    for controller in CONTROLLERS:
        for n in CLUTTER:
            ok = [r for r in rows if r["controller"] == controller and r["n_objects"] == n
                  and r["outcome"] == "success"]
            if not ok:
                continue
            think = [r["t_perception"] + r["t_grasp"] + r["t_ik"] for r in ok]
            body.append([controller, n, len(ok), _median(think), _median([r["motion_s"] for r in ok], "{:.1f}"),
                         _median([t + r["motion_s"] for t, r in zip(think, ok)], "{:.1f}")])
    out += ["", "## Time to pick", "",
            "Successful trials with 2 or 3 cameras. `computing` is wall-clock sensing, grasp sampling, IK and "
            "planning; `moving` is simulated time from leaving home to the end of the 1 s hold.", ""]
    out += _table(["controller", "objects", "successes", "median computing s", "median moving s",
                   "median time to pick s"], body)
    return out


def _force_section(grid) -> list[str]:
    rows = [r for r in multi_view(grid) if np.isfinite(r["peak_force"])]
    body = []
    for pose in POSE_NOISE:
        for controller in CONTROLLERS:
            rs = [r for r in rows if r["pose_noise"] == pose and r["controller"] == controller]
            hit = [r["peak_force"] for r in rs if r["peak_force"] > CONTACT]
            if not rs:
                continue
            body.append([f"{pose * 1000:.0f} mm", controller, len(rs), f"{100 * len(hit) / len(rs):.0f}%",
                         _median(hit, "{:.0f}"), f"{np.percentile(hit, 90):.0f}" if hit else "-"])
    return ["## Contact force on the approach", "",
            f"Trials with 2 or 3 cameras that executed a pick. `touched` is the share with more than {CONTACT} N "
            "on the robot; the force columns are over those only. Simulated forces without sensor noise.", ""
            ] + _table(["pose error", "controller", "approaches", "touched", "median peak N",
                        "90th percentile N"], body)


def _object_section(rows, held_out) -> list[str]:
    objs = [r for r in rows if r["block"] == "objects"]
    if not objs:
        return []
    body = []
    for name in sorted({r["scene_objects"] for r in objs}):
        rs = [r for r in objs if r["scene_objects"] == name]
        c = Counter(r["outcome"] for r in rs)
        body.append([name + (" (held out)" if name in held_out else ""), len(rs), pct(c["success"], len(rs))]
                    + [c[o] for o in FAILURES])
    return ["## Success by object", "", "Each object alone, dropped from a height, at the reference condition. "
            "95% Wilson intervals.", ""] + _table(["object", "n", "success"] + FAILURES, body)


def _straight_section(rows) -> list[str]:
    straight = [r for r in rows if r["block"] == "straight"]
    ref = [r for r in rows if r["block"] == "grid" and all(r[k] == v for k, v in REFERENCE.items())]
    if not straight:
        return []
    body = []
    for n in CLUTTER:
        a = [r for r in straight if r["n_objects"] == n]
        b = [r for r in ref if r["n_objects"] == n]
        ok_a = {r["seed"]: r["outcome"] == "success" for r in a}
        ok_b = {r["seed"]: r["outcome"] == "success" for r in b}
        won = sum(ok_a[s] and not ok_b[s] for s in ok_a)
        lost = sum(ok_b[s] and not ok_a[s] for s in ok_a)
        body.append([n, pct(sum(ok_a.values()), len(a)), pct(sum(ok_b.values()), len(b)), f"{won} / {lost}"])
    return ["## What collision checking costs", "",
            "The reference condition without the collision check (`straight`, not part of the grid), on the "
            "same scenes. The last column counts scenes only one of the two solved: unchecked / checked.", ""
            ] + _table(["objects", "straight, unchecked", "rrt_connect, checked", "won only by"], body)


def _cell_section(cells) -> list[str]:
    body = [[fmt(c[k]) for k, _, _, fmt in FACTORS] + [c["n"], pct(c["success"], c["n"])] + [c[o] for o in FAILURES]
            for c in cells]
    return ["## Every cell", "", "95% Wilson intervals; failure columns count trials.", ""] + _table(
        [f[1] for f in FACTORS] + ["n", "success"] + FAILURES, body)


def report(rows: list[dict], held_out=()) -> str:
    grid = [r for r in rows if r["block"] == "grid"]
    cells = cell_table(rows)
    errors = Counter(r["outcome"] for r in rows if r["outcome"].startswith("error"))
    seeds = sorted({r["seed"] for r in grid})
    missing = [p for p in PLANNERS if not any(r["planner"] == p for r in grid)]
    out = ["# Milestone 5: the full evaluation grid", "",
           f"{len(rows)} trials from `results/grid.csv`: {len(cells)} grid cells of {cells[0]['n']} trials, "
           f"scene seeds {seeds[0]} to {seeds[-1]}, paired across cells. YCB objects dropped into piles, "
           "convex segmentation, no force stop. Per-cell numbers are also in `results/grid_cells.csv`.", "",
           f"Crashed trials: {dict(errors) if errors else 'none'}."]
    if missing:
        out += ["", f"**Incomplete: no {', '.join(missing)} cells** (OMPL was not installed)."]
    for section in (_reference_section(grid), _marginal_section(grid), _failure_section(grid),
                    _secondary_section(grid), _force_section(grid),
                    _object_section(rows, set(held_out)), _straight_section(rows),
                    _cell_section(cells)):
        if section:
            out += [""] + section
    return "\n".join(out) + "\n"
