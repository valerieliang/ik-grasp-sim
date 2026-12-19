# Usage

[README](../README.md)

```bash
python -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"
export MUJOCO_GL=egl            # headless Linux only
python -m pytest
python scripts/run_baseline.py --trials 50
```

On Windows (PowerShell), the same with `.venv\Scripts\` in front of each
command:

```powershell
python -m venv .venv
.venv\Scripts\pip install -e ".[dev]"
.venv\Scripts\python -m pytest
.venv\Scripts\python scripts\run_baseline.py --trials 50
```

Optional extras: `pip install -e ".[ompl]"` adds the OMPL reference planner
(Linux or WSL). The scanned YCB objects are built with
`python -I scripts/prepare_ycb.py` (about 15 minutes); tests that need them or
OMPL skip themselves when missing. The remaining examples below use the
PowerShell form; on Linux or macOS use `python scripts/...` instead.

## Watching it

```powershell
.venv\Scripts\python scripts\watch.py
```

This opens the MuJoCo viewer once the robot has looked and planned (a few
seconds). It shows what the planner saw: the point cloud as dots (one colour
per detected object, grey for the table), the top candidate grasps as yellow
lines, and the chosen grasp as green finger pads with its approach line. After
a short pause the pick plays in real time, and the result appears in the
corner and in the terminal.

| Option | Effect |
|---|---|
| `--seeds 0 1 2 3` | several trials in a row (seed = scene layout) |
| `--objects 1` | objects on the table (default 4) |
| `--cameras 1` | 1, 2 or 3 cameras; with 1 you can see the cloud only covers one side, so no grasp is found |
| `--no-noise` | turn off the depth noise |
| `--pose-noise 0.01` | offset the executed grasp by 1 cm |
| `--controller impedance` | torque control, compliant from the approach onwards (default `servo`) |
| `--force-stop 20` | stop the approach above 20 N of contact force |
| `--layout pile` | drop the objects into a touching pile |
| `--object-set ycb` | draw objects from the 15 YCB scans (`primitive`, `ycb`, `ycb_seen`, `ycb_heldout`; needs `data/ycb`) |
| `--clear` | keep picking until the table is clear: each object is carried to a virtual bin, then the scene is sensed again |
| `--segmenter convex` | `euclidean` or `convex` (default: convex for piles, euclidean otherwise) |
| `--speed 0.5` | slow motion |

A normal trial is one scene and one pick, so the viewer stops after the first
lift. With `--clear` it repeats: pick, carry the object over a bin beside the
table, open the hand, return home and look again. The bin is virtual (the
released object is moved out of sight), and nothing is remembered between
looks. A run stops when the table is empty, when planning finds nothing to
execute (the next look would see the same scene), or after three failed picks
in a row. For example, on 12 three-object primitive scenes (seeds 0 to 11),
10 were fully cleared; the other two stopped on `no_grasp` and `no_ik` after
2 and 1 successful picks. Six YCB objects in a pile (seed 2005) stop at 5 of
6, because the last one is the screwdriver, which the sampler cannot grasp.

In the window, 1 toggles the cloud, 2 toggles the grasp overlays and 3 skips
to the next trial. The usual MuJoCo mouse controls work: drag to orbit,
right-drag to pan, scroll to zoom. The last trial stays open until you close
the window.

## Recording clips

```powershell
.venv\Scripts\python scripts\record.py --seed 0 --out clips\seed0.gif
```

This records a trial to a GIF without opening a window. It takes the same
scene options as `watch.py`, plus camera options: `--azimuth`, `--elevation`,
`--distance`, `--width`, `--height`, `--fps` and `--no-cloud`. To save what you
are watching live, add `--record clip.gif` to `watch.py`; with several seeds
it writes one GIF per seed.

To add a clip to the README gallery, add a `Scenario` to
[make_readme_gifs.py](../scripts/make_readme_gifs.py) with the outcome it should
show, then run it. Clips go to `docs/media/`.

## Experiments

```powershell
.venv\Scripts\python scripts\run_clutter.py --trials 50
.venv\Scripts\python scripts\run_ycb.py
```

Each experiment script writes a CSV (one row per trial) and a Markdown table
to `results/`: `run_baseline.py` makes `baseline.*` (milestone 1) and
`run_clutter.py` makes `clutter.*` and `run_ycb.py` makes `ycb.*` (milestone 2),
`run_planning.py` makes `planning.*` (milestone 3) and `run_compliance.py`
makes `compliance.*` (milestone 4) and `run_grid.py` makes `grid.*`
(milestone 5). `run_target.py` makes `target.*` and `run_retrieve.py` makes
`retrieve.*` (picking a chosen object). `--summarise-only` rebuilds
the tables from the CSV. They use 4 worker processes by default (`--workers`).
