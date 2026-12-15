# ik-grasp-sim

RGB-D pick-and-place with a simulated Franka Panda in MuJoCo, built from
classical parts: depth perception, antipodal grasp sampling, damped
least-squares IK and joint position control. The full plan is in
[docs/PROPOSAL.md](docs/PROPOSAL.md). This README covers **milestone 1** and
**milestone 2** (piled clutter, segmentation and YCB objects),
**milestone 3** (collision-checked motion planning),
**milestone 4** (torque control and Cartesian impedance) and
**milestone 5** (the [full evaluation](#milestone-5-the-full-evaluation)) and
the first step of **stretch A** (a [one-object check](#stretch-a-learned-policy-one-object-check)
of an imitation-learning policy).

![Panda picking a tall box from four objects](docs/media/clutter_success.gif)

The dots are the point cloud the robot sees (one colour per detected object),
the yellow lines are candidate grasps, and the green pads are the grasp it
chose.

## Milestone 1: what is built

| Stage | Implementation | File |
|---|---|---|
| Robot | Panda arm and hand in MJCF. Joint origins and limits from Franka's URDF; capsule and box collision geometry; 8 cm hand with a force-limited (80 N) position-controlled gripper | [robot.py](ik_grasp_sim/robot.py) |
| Scene | Table, 7 primitive objects sized like household items (cube, tall box, flat box, can, bottle, tuna can, ball), random non-overlapping layouts, up to three 640x480 cameras (58° vertical FOV) | [scene.py](ik_grasp_sim/scene.py) |
| Sensing | Rendered depth with a D435-like noise model: axial sigma = z² · 0.08 px / (f · 50 mm), dropout at depth edges and at random, 1 mm quantisation; back-projection to a world-frame cloud | [camera.py](ik_grasp_sim/camera.py) |
| Perception | Multi-view fusion, workspace crop, 4 mm voxel grid, PCA normals oriented to the viewing camera, RANSAC table plane, Euclidean clustering (12 mm) | [perception.py](ik_grasp_sim/perception.py) |
| Grasp synthesis | Antipodal pairs inside a μ = 0.5 friction cone on the partial cloud; approach tilts up to 60° from vertical; open hand and its 10 cm approach checked against the cloud and the table plane; scored on closing-region points, antipodality, verticality and centring | [grasp.py](ik_grasp_sim/grasp.py) |
| IK | Damped least squares (λ = 0.03) with an active set for joint limits and random restarts; tries both hand yaws | [ik.py](ik_grasp_sim/ik.py) |
| Execution | Open loop: min-jerk joint moves to pregrasp, a 10 cm straight-line approach, close, 12 cm straight lift, 1 s hold. Arm links are checked against the table only | [pick.py](ik_grasp_sim/pick.py) |
| Evaluation | Paired seeds across conditions, success with 95% Wilson intervals, one failure label per trial | [experiment.py](ik_grasp_sim/experiment.py) |

Two simplifications, both planned for later milestones:

- Primitive objects in milestone 1 (milestone 2 added YCB meshes), and a
  hand-built Panda model instead of the MuJoCo Menagerie one.
- No collision-aware motion planning. Arm links can hit objects on the way
  in; those trials are labelled `collision` (milestone 3).

**Success** means an object rose at least 8 cm and was still between both
pads after a 1 s hold. **Failure labels**: `perception_miss` (no cluster),
`no_grasp` (no collision-free antipodal grasp), `no_ik` (no IK solution for
pregrasp, approach and lift among the top 25 grasps), `collision` (unplanned
contact, or the target pushed more than 1.5 cm before closing, then failure),
`slip` (never secured, or lost while lifting) and `drop` (lost during the hold).

## Milestone 2: piles, segmentation and YCB objects

| Part | Implementation | File |
|---|---|---|
| Piled clutter | `layout="pile"`: objects dropped one at a time onto a growing heap in random orientations, so they touch, lean on and hide each other. Velocity damping while the pile forms stands in for dropping into a bin, and is removed before the robot acts. The scene waits until nothing is moving before the cameras capture it | [scene.py](ik_grasp_sim/scene.py) |
| Convex segmentation | `segmenter="convex"`: region growing over adjacent 4 mm voxels, joining points where the surface is smooth (normals within 8°) or bends outward, and cutting where it bends inward, the crease where objects touch. Includes LCCP's sanity check for steps that run along a crease | [perception.py](ik_grasp_sim/perception.py) |
| Segmentation metrics | Per trial, scored with ground-truth labels: objects correctly segmented (IoU ≥ 0.5), merged segments, split objects, mean IoU | [perception.py](ik_grasp_sim/perception.py) |
| Physics | Round objects get 3 mm rolling resistance, so a can on its side doesn't roll off the table. Rerunning the milestone 1 baseline afterwards changed none of its 600 outcomes | [scene.py](ik_grasp_sim/scene.py) |

| YCB objects | 15 scanned objects from the [YCB set](https://ycb-benchmarks.s3.amazonaws.com/index.html) (`google_16k` meshes, 109 MB of downloads). The cameras see the real scan; collisions use up to 16 convex pieces per object from [CoACD](https://github.com/SarahWeiii/CoACD). Mass is estimated (400 kg/m³ of hull volume, clamped to 0.05 to 0.5 kg) because the scans carry none, and the centre of mass is taken from the mesh. Objects start in their stable resting poses on the table. Ten objects are "seen" and five are held out for the learned-policy comparison | [prepare_ycb.py](scripts/prepare_ycb.py), [scene.py](ik_grasp_sim/scene.py) |

The YCB data is not in the repository (`data/` is gitignored). Rebuild it with
`python -I scripts/prepare_ycb.py` (about 15 minutes, mostly convex
decomposition). Without it, the YCB tests skip and the primitive experiments
run as before.

## Milestone 3: collision-checked motion

| Part | Implementation | File |
|---|---|---|
| Collision checker | Each arm link becomes a set of spheres (capsules along their axis, boxes in cells). A configuration is free when every sphere is farther than its radius plus a margin from every point of the fused cloud. The planner sees only what the cameras saw, so the margin (15 mm in free space, 4 mm for the final approach) has to cover surfaces nobody observed. The table is checked as a plane | [planning.py](ik_grasp_sim/planning.py) |
| RRT-Connect | Written from scratch, with random shortcut smoothing; a single-tree `rrt` is the ablation | [planning.py](ik_grasp_sim/planning.py) |
| Collision-aware grasp choice | For each candidate grasp the straight approach and lift are checked against every object except the one being grasped. A grasp that fails is retried with up to 8 other IK postures (random seeds) before being rejected | [pick.py](ik_grasp_sim/pick.py) |
| New outcome | `planning_failure`: IK solutions existed, but each was rejected by the collision check or had no free-space path | [pick.py](ik_grasp_sim/pick.py) |
| `pillars` layout | Two wide blocks (14 x 14 x 28 cm, too wide for the hand) stand between the robot and 3 objects | [scene.py](ik_grasp_sim/scene.py) |
| OMPL | OMPL's RRTConnect (2.x bindings, tested with 2.0.3) on the same checker, with the same 0.35 rad step and the same shortcut smoothing, as a reference for the from-scratch planner. There is no Windows wheel, so it runs on Linux or WSL and is skipped elsewhere | [planning.py](ik_grasp_sim/planning.py) |

`TrialConfig.planner` picks the behaviour: `straight` (milestone 1, the default,
so earlier results are unchanged), `straight_checked` (same motion, but
grasps whose motion hits the cloud are rejected), `rrt`, `rrt_connect` and
`ompl`. Results are in [results/planning.md](results/planning.md). To reproduce
them, including OMPL, run this in Linux or WSL:

```bash
pip install -r requirements.txt ompl
python -I scripts/run_planning.py --trials 50
```

Without OMPL the script runs the other four planners. Planning stops on a time
limit and OMPL draws its own random numbers, so results can differ by a few
trials between runs and platforms.

### What the experiment found (50 paired trials per cell)

| layout | straight | straight_checked | rrt | rrt_connect | ompl |
|---|---|---|---|---|---|
| pillars, 3 objects | 52% [39, 65] | 58% [44, 71] | 60% [46, 72] | 62% [48, 74] | 62% [48, 74] |
| pile, 8 objects | 96% [87, 99] | 84% [71, 92] | 84% [71, 92] | 84% [71, 92] | 84% [71, 92] |

- **Checking turns most collisions into refusals, not successes.** Behind the
  pillars, the straight motion collides 24 times in 50. With `rrt_connect` that
  falls to 2, but 17 trials end in `planning_failure` instead. The success gain
  is within the confidence intervals.
- **Free-space search rarely mattered.** The straight joint-space line from home
  to the pregrasp was seldom blocked, so the sampled planners add only a few
  points over the checked straight line. Most failures come from the final
  approach and the arm posture, which is why trying other IK postures helps.
- **The from-scratch RRT-Connect matches OMPL** on success, grasps rejected and
  median path length (1.66 rad in piles, 1.81 rad behind pillars).
- **In piles the checker hurts** (96% to 84%). With 4 mm clearance around fingers
  that must reach between touching objects, it rejects approaches that in fact
  succeed. The cloud is also partial, so it is conservative in some places and
  blind in others. The cameras crop at 30 cm, so scenery taller than that is
  invisible to the checker (a taller version of the pillars confirmed this: the
  checker called paths free and the arm hit the pillars).
- Planning is cheap: a median of under 0.1 s per trial.

Next steps this points to: a tuned or learned clearance per link instead of one
margin, a second look from the wrist camera, and an obstacle that actually
blocks the home-to-pregrasp motion to exercise the planners.

## Milestone 4: torque control and impedance

| Part | Implementation | File |
|---|---|---|
| Torque control | The seven arm servos become torque motors with the Franka torque limits, after the scene has settled, so both controllers start from identical scenes. Free-space motion uses a stiff joint-space computed-torque tracker | [control.py](ik_grasp_sim/control.py) |
| Cartesian impedance | From the approach onwards the hand behaves like a damped spring: 100 N/m sideways, 1000 N/m along the approach, 10 Nm/rad in rotation, with a weak posture spring in the null space | [control.py](ik_grasp_sim/control.py) |
| Force stop | The approach ends when the net contact force on the robot passes a threshold for 3 steps; the hand closes where it is | [pick.py](ik_grasp_sim/pick.py) |

`TrialConfig.controller` is `servo` (the default, so earlier results are
unchanged) or `impedance`, and `TrialConfig.force_stop` is a threshold in
newtons (0 = off). The stiffness was chosen on seeds 100 to 159; stiffness that
was equal in every direction did worse there. Results are in
[results/compliance.md](results/compliance.md):

```powershell
.venv\Scripts\python scripts\run_compliance.py --trials 100
```

### What the experiment found (100 paired trials per cell)

Success, and the median peak contact force over the approaches that touched
something, when the grasp is offset sideways by 20 mm:

| layout | servo | servo + 20 N stop | impedance | impedance + 20 N stop |
|---|---|---|---|---|
| spread, 4 objects | 74%, 254 N | 55%, 108 N | 79%, 110 N | 56%, 87 N |
| pile, 8 objects | 70%, 156 N | 51%, 51 N | 75%, 55 N | 51%, 51 N |

- **Impedance lowers impact forces without costing success.** At 20 mm its
  median peak is less than half the servo's. It succeeds a little more often
  (9 won / 4 lost spread, 10 / 5 in piles), but that difference is not
  significant (p = 0.27 and 0.30).
- **Up to 10 mm, the controller hardly matters for success**, which stays at
  90% or more for both without the force stop.
- **The force stop hurts.** At 20 mm it loses about 20 points under either
  controller (p < 0.0001). A finger that lands on top of an object trips it,
  and closing right there grabs nothing. Using it would need a reaction such as
  lifting, shifting and trying again.
- **The forces are still high** for light objects. They are impact spikes
  against stiff simulated contacts, read from the simulator without sensor
  noise, so compare them between columns rather than with a real arm. They
  cover the approach only, not the fingers snapping shut.

## Milestone 5: the full evaluation

The grid of section 3 of the proposal, run as one full factorial on YCB
objects dropped into piles (convex segmentation, no force stop):

| factor | levels |
|---|---|
| clutter | 1, 4, 8 objects |
| cameras | 1, 2, 3 |
| depth noise | off, D435-like |
| grasp-pose error | 0, 5, 10 mm |
| planner | from-scratch RRT-Connect, OMPL RRTConnect |
| controller | position servo, impedance |

That is 216 cells of 50 trials, with the same 50 scenes (seeds 7000 to 7049)
for every cell of a clutter level. Two smaller blocks add each object alone
(15 × 50) and the reference condition without collision checking (3 × 50), for
11,700 trials in total. None crashed. The **reference condition** is 3 cameras,
depth noise on, RRT-Connect, servo and no pose error.

One command runs all of it and rebuilds the tables, the figure and the two
clips. OMPL has no Windows wheel, so run it in Linux or WSL, after
`pip install -r requirements.txt ompl` and `python -I scripts/prepare_ycb.py`:

```bash
python -I scripts/run_grid.py
```

It took 53 minutes on 8 workers. `--resume` continues an interrupted run,
`--summarise-only` rebuilds the outputs from the CSV, and `--without-ompl` runs
the other half on Windows. Outputs: [grid.md](results/grid.md) (all tables,
including every cell), [grid.csv](results/grid.csv) (one row per trial) and
[grid_cells.csv](results/grid_cells.csv) (one row per cell).

| A successful pick | A failed pick |
|---|---|
| ![successful pick from 8 YCB objects](docs/media/grid_success.gif) | ![failed pick: the hand collides on the approach](docs/media/grid_failure.gif) |
| 8 objects: the soup can is lifted off the pile. | 8 objects: the hand disturbs the pile on the way in and comes up empty (`collision`). |

### Success at the reference condition

| objects | success (95% Wilson) | no_grasp | planning_failure | collision | slip |
|---|---|---|---|---|---|
| 1 | 62% [48, 74] | 18 | 0 | 0 | 1 |
| 4 | 76% [63, 86] | 6 | 6 | 0 | 0 |
| 8 | 84% [71, 92] | 2 | 4 | 2 | 0 |

### How picks fail

![share of trials ending in each failure, by factor level](results/failure_taxonomy.png)

### Findings

- **Camera count is the factor that matters.** One camera succeeds 0% of the
  time (3,600 trials, almost all `no_grasp`), two 43%, three 76%. An antipodal
  sampler needs to see both contact faces, and nothing here completes the
  hidden side.
- **D435-like depth noise costs 7 points** (95% interval 3 to 11), mostly as
  extra `no_grasp`.
- **More clutter gives higher success, and that is not robustness.** The task
  is "pick any object", so eight objects offer more chances than one that
  something is graspable. `planning_failure` and `collision` do rise with
  clutter. This grid cannot say how well the pipeline picks a *given* object
  out of a pile.
- **Single YCB objects are mostly all or nothing.** Plum 100%, strawberry 98%,
  lemon 96%; sugar box, mustard bottle, pudding box, gelatin box and potted
  meat can 16 to 18%; marker 0%. The sugar box scored 75% in milestone 2,
  where objects started in scanned resting poses; here they are dropped. A separate check of the same 50 scenes per object found that in 87%
  of the failures of those five box-like objects, the object lay with every
  horizontal width over 70 mm, the widest grasp the sampler allows. Its thin
  side faces up, and an approach tilted at most 60° cannot close on it. The
  marker is about 19 mm high, which leaves no room for the fingers. This is a
  limit of the hand and the sampler, not of perception.
- **The planner comparison is inconclusive, because planning was never hard.**
  RRT-Connect and OMPL gave the same outcome in all 3,600 paired trials. The
  straight line from home to the pregrasp was free in all but 2 of the 2,494
  RRT-Connect trials that reached the check, so our planner almost never
  searched. The median time difference (1 to 2 ms against 3 to 4 ms) reflects
  that shortcut and says nothing about the planners. A useful comparison needs
  obstacles that block the path, as in milestone 3's `pillars` layout.
- **Collision checking costs picks and saved none here.** Without it, the same
  scenes scored 88% against 76% with 4 objects (6 scenes won, 0 lost) and 92%
  against 84% with 8 (4 won, 0 lost). The 15 mm and 4 mm margins around a
  partial cloud reject approaches that would have worked. Some
  `planning_failure` happens even with one object alone (12 of 50 for the soup
  can), where the object's own points are the likely obstacle; convex
  segmentation splitting it explains part of that, not all.
- **Impedance control does not change success, but it softens contact.** The
  outcome differed in 12 of 3,600 pairs, 6 each way. With 10 mm pose error the
  median peak force, over approaches that touched something, fell from 63 N to
  38 N and the 90th percentile from 133 N to 67 N. It also touched more often
  (18% against 13%).
- **Pose errors up to 10 mm barely matter** (-1 point, interval -2 to +1).
  Milestone 4 needed 20 mm to separate conditions.
- **Execution rarely fails once there is a plan.** `collision` is 1.6% and
  `slip` 0.8% of 2- and 3-camera trials, and there were no drops. Most failures
  happen before the arm moves, so grasp synthesis is where to work next: shape
  completion or a wrist view, a side grasp for flat objects, and a "pick this
  object" task.
- **A pick takes 8 to 9 s:** 6.2 s of simulated motion plus a median of 1.3 to
  2.6 s of sensing and planning.

How to read the numbers: intervals on pooled figures resample scenes, not
trials, because each scene appears in many cells. Planning has wall-clock
limits and OMPL draws its own random numbers, so a rerun can differ by a few
trials. Everything is simulation, with estimated object masses.

## Stretch A: learned policy, one-object check

Question: can ACT (action chunking transformer, via LeRobot), trained on demos
from the classical stack, pick one object in this simulation at all? The plan,
steps and decision thresholds are in [docs/STRETCH_A_CHECK.md](docs/STRETCH_A_CHECK.md).

**Setup.** One object (`018_plum`, dropped alone), 50 demos from successful
classical-stack trials (seeds 20000 to 20049, so they never overlap the test
scenes). The policy sees the three fixed cameras as RGB at 320x240, the 7 joint
angles and the finger width, and outputs joint targets and a gripper command at
20 Hz. It gets **no depth**, so it sees less than the classical stack does.
ACT ran with default settings (ResNet-18, batch 8). Success uses the grid's
rule (lifted 8 cm, held 1 s, both pads touching) at any time within 12 s.

**Checks along the way**

- Replaying 10 recorded action sequences in fresh scenes: 10 of 10 succeeded,
  so the recording and the 20 Hz rate are sound.
- A plum is round, so grasp yaw was close to random between demos (std 28°).
  A demo-only closing-direction preference (`TrialConfig.closing_yaw`, off by
  default so the grid is unchanged) cut the spread to 15°, with 43 of 50 demos
  within 10° of one direction. The classical stack still succeeds 50 of 50.
- Overfitting 5 demos and running on those scenes: 5 of 5.

**Result** on test seeds 7000 to 7049 ([results/policy_check.md](results/policy_check.md)):

| Method | Successes of 50 | 95% Wilson interval | Still held at the end |
|---|---|---|---|
| ACT, 30,000 steps | 38 | 63 to 86% | 32 |
| ACT, 100,000 steps | 37 | 60 to 84% | 31 |
| Classical stack, same seeds and closing preference | 50 | 93 to 100% | |

Both checkpoints clear the pre-set bar of 30 of 50, so the decision is to go on
to the full comparison (more objects, then clutter).

- **More training did not help.** The two checkpoints are one trial apart.
- **Failures are scene-specific.** Eight seeds fail in both runs (7013, 7020,
  7022, 7025, 7029, 7045, 7048, 7049). In the 30k run, 8 of 12 failures never
  lifted the plum (5 never touched it) and 4 lifted it 9 to 14 cm without
  holding it for a second.
- **Some successes do not last:** 6 of the 38 and 6 of the 37 dropped the plum
  again before the 12 s ended.
- **Caveats:** RGB only against the classical stack's depth; one object, one
  layout and a preferred closing direction; 50 trials leave an interval of
  about 23 points; the classical 50 of 50 uses test scenes that also informed
  the 12-grasp fallback.

Reproduce it in a separate Python 3.12 environment (LeRobot needs 3.12):

```powershell
py -3.12 -m venv .venv-learn
.venv-learn\Scripts\python -m pip install -r requirements-learn.txt
```

Scripts: `scripts/record_demos.py` (demos), `scripts/make_lerobot_dataset.py`
(dataset), `scripts/plot_demo_grasps.py` (yaw check) and
`scripts/eval_policy.py` (the table above).

## Highlights

| Piled objects, convex segmentation | YCB pile | Clearing the table |
|---|---|---|
| ![pile convex](docs/media/pile_convex_split.gif) | ![YCB pile](docs/media/ycb_pile_8.gif) | ![clearing the table](docs/media/clear_table_3.gif) |
| Cutting at inward creases separates touching objects, so the robot can pick one from the pile. | Scanned YCB objects in a pile; the robot lifts the pudding box. | Three objects picked one after another, sensing the scene again after each. |

Every clip is reproducible: `scripts/make_readme_gifs.py` records them and
checks that each still ends the way its caption says. More clips, including
the failure cases, are in [docs/media](docs/media).


## Running it

```powershell
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
.venv\Scripts\python -m pytest
.venv\Scripts\python scripts\run_baseline.py --trials 50
```

### Watching it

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

### Recording clips

```powershell
.venv\Scripts\python scripts\record.py --seed 0 --out clips\seed0.gif
```

This records a trial to a GIF without opening a window. It takes the same
scene options as `watch.py`, plus camera options: `--azimuth`, `--elevation`,
`--distance`, `--width`, `--height`, `--fps` and `--no-cloud`. To save what you
are watching live, add `--record clip.gif` to `watch.py`; with several seeds
it writes one GIF per seed.

To add a clip to the README gallery, add a `Scenario` to
[make_readme_gifs.py](scripts/make_readme_gifs.py) with the outcome it should
show, then run it. Clips go to `docs/media/`.

### Experiments

```powershell
.venv\Scripts\python scripts\run_clutter.py --trials 50
.venv\Scripts\python scripts\run_ycb.py
```

Each experiment script writes a CSV (one row per trial) and a Markdown table
to `results/`: `run_baseline.py` makes `baseline.*` (milestone 1) and
`run_clutter.py` makes `clutter.*` and `run_ycb.py` makes `ycb.*` (milestone 2),
`run_planning.py` makes `planning.*` (milestone 3) and `run_compliance.py`
makes `compliance.*` (milestone 4) and `run_grid.py` makes `grid.*`
(milestone 5, below). `--summarise-only` rebuilds
the tables from the CSV. They use 4 worker processes by default (`--workers`).

## Milestone 1 results

From `scripts/run_baseline.py --trials 50`: 600 trials, about 5 minutes on 4
workers, with no crashed trials.

### Success by condition

Success rate with 95% Wilson interval. Failure columns count trials.

| objects | cameras | depth noise | pose noise | n | success | perception_miss | no_grasp | no_ik | collision | slip | drop | median s/trial |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 1 | off | 0 mm | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0.5 |
| 1 | 1 | D435-like | 0 mm | 50 | 2% [0, 10] | 0 | 49 | 0 | 0 | 0 | 0 | 0.6 |
| 1 | 2 | off | 0 mm | 50 | 90% [79, 96] | 0 | 5 | 0 | 0 | 0 | 0 | 1.2 |
| 1 | 2 | D435-like | 0 mm | 50 | 82% [69, 90] | 0 | 9 | 0 | 0 | 0 | 0 | 1.2 |
| 1 | 3 | off | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 2.2 |
| 1 | 3 | D435-like | 0 mm | 50 | 92% [81, 97] | 0 | 3 | 1 | 0 | 0 | 0 | 1.8 |
| 4 | 1 | off | 0 mm | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0.5 |
| 4 | 1 | D435-like | 0 mm | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0.6 |
| 4 | 2 | off | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 2.5 |
| 4 | 2 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 2.2 |
| 4 | 3 | off | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 6.1 |
| 4 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 5.0 |

### Single-object success by object and camera count

Pooled over depth-noise settings. Object counts are uneven because objects
are drawn at random per seed.

| object | 1 cam | 2 cam | 3 cam |
|---|---|---|---|
| ball | 0% [0, 15] (n=22) | 100% [85, 100] (n=22) | 100% [85, 100] (n=22) |
| bottle | 8% [1, 35] (n=12) | 100% [76, 100] (n=12) | 100% [76, 100] (n=12) |
| can | 0% [0, 19] (n=16) | 100% [81, 100] (n=16) | 100% [81, 100] (n=16) |
| cube | 0% [0, 16] (n=20) | 90% [70, 97] (n=20) | 100% [84, 100] (n=20) |
| flat_box | 0% [0, 32] (n=8) | 25% [7, 59] (n=8) | 100% [68, 100] (n=8) |
| tall_box | 0% [0, 39] (n=6) | 67% [30, 90] (n=6) | 100% [61, 100] (n=6) |
| tuna_can | 0% [0, 19] (n=16) | 75% [51, 90] (n=16) | 75% [51, 90] (n=16) |

### What the baseline shows

- **One camera fails, for the expected reason.** One success in 200
  single-view trials. Every other single-view trial ends in `no_grasp`: from
  one side the back faces are never seen, so the antipodal sampler finds no
  opposing contact. The one success (a bottle, with depth noise on) probably
  came from noisy normals forming a spurious pair, not a real grasp signal.
  Perception itself is fine with one view (no `perception_miss` at all), so
  the fix belongs in grasp synthesis (shape completion, symmetry priors) or a
  second view.
- **Two views recover most of it, and three close the gap.** Single objects
  succeed 86% of the time with two views and 96% with three (pooled over
  noise). The remaining two-view misses are on box faces and the tuna can.
- **Depth noise costs about 8 points with one object** (90 → 82% at two
  views, 100 → 92% at three), all through `no_grasp`: noisy normals push
  contacts out of the friction cone.
- **The tuna can (7 cm across) is at the hand's limit.** The sampler caps the
  width at 7 cm to leave pad clearance, so it fails 25% of the time even with
  three views. That failure is geometric, not perceptual.
- **The 4-object scenes are not harder yet, so their 100% doesn't show
  robustness to clutter.** The task is "pick any object", and with four
  candidates the planner picks the easiest one. Objects are also placed at
  least 12 mm apart, so segmentation never merges them. Milestone 2's
  touching piles are where clutter should start to hurt.
- **Execution never failed once a plan existed:** no `collision`, `slip` or
  `drop`. Two reasons: the grasp sampler already rejects any approach whose
  hand sweep touches the cloud, and the position servo tracks almost exactly
  in simulation. The controller and pose-noise ablations (milestone 4) need
  pose noise or contact-rich scenes to show any difference.

## Milestone 2 results: piles and segmentation

From `scripts/run_clutter.py --trials 50`: 400 trials, about 7 minutes on 4
workers. Spread vs pile, Euclidean vs convex segmentation, 4 vs 8 objects; 3
cameras and depth noise throughout. Seeds 1000 to 1049: the convex segmenter
was tuned on piles from seeds 0 to 11, so these are held out. Two trials hit a
scene-generation bug (8 objects that would not fit apart); after the fix they
were rerun, and both succeeded.

### Success by condition

| layout | segmenter | objects | cameras | depth noise | pose noise | n | success | perception_miss | no_grasp | no_ik | collision | slip | drop | median s/trial |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| pile | convex | 4 | 3 | D435-like | 0 mm | 50 | 98% [90, 100] | 0 | 1 | 0 | 0 | 0 | 0 | 2.4 |
| pile | convex | 8 | 3 | D435-like | 0 mm | 50 | 98% [90, 100] | 0 | 1 | 0 | 0 | 0 | 0 | 2.9 |
| pile | euclidean | 4 | 3 | D435-like | 0 mm | 50 | 92% [81, 97] | 0 | 3 | 0 | 0 | 1 | 0 | 2.0 |
| pile | euclidean | 8 | 3 | D435-like | 0 mm | 50 | 94% [84, 98] | 0 | 1 | 2 | 0 | 0 | 0 | 2.1 |
| spread | convex | 4 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 4.2 |
| spread | convex | 8 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 5.6 |
| spread | euclidean | 4 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 5.3 |
| spread | euclidean | 8 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 7.7 |

### Segmentation quality

Scored with ground-truth labels on the points above the table. An object is
correctly segmented when its best-matching segment has IoU ≥ 0.5. A merged
segment holds ≥ 30% of each of two or more objects; a split object has ≥ 20%
of its points in each of two segments.

| layout | segmenter | objects | cameras | depth noise | visible objects | correctly segmented | merged segments | split objects | mean IoU |
|---|---|---|---|---|---|---|---|---|---|
| pile | convex | 4 | 3 | D435-like | 200 | 94% [89, 96] | 1 | 9 | 0.79 |
| pile | convex | 8 | 3 | D435-like | 399 | 86% [82, 89] | 6 | 22 | 0.76 |
| pile | euclidean | 4 | 3 | D435-like | 200 | 24% [19, 30] | 51 | 0 | 0.42 |
| pile | euclidean | 8 | 3 | D435-like | 399 | 15% [12, 19] | 59 | 1 | 0.28 |
| spread | convex | 4 | 3 | D435-like | 200 | 100% [97, 100] | 0 | 2 | 0.86 |
| spread | convex | 8 | 3 | D435-like | 400 | 99% [98, 100] | 0 | 0 | 0.86 |
| spread | euclidean | 4 | 3 | D435-like | 200 | 100% [98, 100] | 0 | 0 | 1.00 |
| spread | euclidean | 8 | 3 | D435-like | 400 | 98% [96, 99] | 7 | 0 | 0.98 |

### What milestone 2 shows so far

- **Euclidean clustering fails on piles, as expected.** Touching objects
  join into one cluster: only 15 to 24% of objects get their own segment.
- **Convex segmentation fixes most of it.** 86 to 94% of objects in piles are
  correctly segmented, and merged segments drop from 51 and 59 to 1 and 6.
  The cost is some over-splitting (9 and 22 split objects). On spread scenes
  it does no harm (99 to 100% correct).
- **Better segmentation barely changes pick success, and that is a limit of
  the task, not a win for clutter.** Piles with Euclidean clustering still
  succeed 92 to 94% of the time, against 98% with convex. The task is "pick
  any object": inside a merged blob the antipodal sampler usually still finds
  a pair on a single object, and the hand's collision check uses the whole
  cloud, so it doesn't need to know where one object ends. Merging only
  shows up as `no_grasp` when no pair in the blob is usable (3 of the 4
  Euclidean failures with 4 objects). A **"pick this object"** task would
  test segmentation properly; that is the natural next experiment.
- **Both convex failures are geometric, not perceptual:** `no_grasp` with 4/4
  and 7/8 objects correctly segmented.
- **Piles still produce almost no execution failures** (one `slip` in 400
  trials): open-loop picks off the top of a pile work as well as from a
  spread layout.
- **Known limit:** two objects whose visible faces are flush and coplanar
  (equal boxes side by side) look like one smooth surface and stay merged.

## Milestone 2 results: YCB objects

From `scripts/run_ycb.py`: 600 trials, seeds 2000 and up (clear of the
segmenter's tuning seeds), 3 cameras and D435-like noise throughout. Each of
the 15 objects alone for 20 scenes, plus 4-object spread scenes and 4- and
8-object piles drawn from all 15, 50 scenes per cell with the same seeds
across cells.

### Success by condition

Success rate with 95% Wilson interval. Failure columns count trials.

| objects from | layout | segmenter | objects | cameras | depth noise | pose noise | n | success | perception_miss | no_grasp | no_ik | collision | slip | drop | median s/trial |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ycb | pile | convex | 4 | 3 | D435-like | 0 mm | 50 | 74% [60, 84] | 0 | 9 | 1 | 3 | 0 | 0 | 2.4 |
| ycb | pile | convex | 8 | 3 | D435-like | 0 mm | 50 | 88% [76, 94] | 0 | 1 | 2 | 2 | 1 | 0 | 3.2 |
| ycb | pile | euclidean | 4 | 3 | D435-like | 0 mm | 50 | 76% [63, 86] | 0 | 10 | 0 | 0 | 2 | 0 | 1.8 |
| ycb | pile | euclidean | 8 | 3 | D435-like | 0 mm | 50 | 86% [74, 93] | 0 | 1 | 1 | 0 | 5 | 0 | 2.6 |
| ycb | spread | convex | 4 | 3 | D435-like | 0 mm | 50 | 90% [79, 96] | 0 | 1 | 0 | 0 | 4 | 0 | 2.3 |
| ycb | spread | euclidean | 1 | 3 | D435-like | 0 mm | 300 | 70% [65, 75] | 0 | 75 | 0 | 0 | 13 | 2 | 1.7 |
| ycb | spread | euclidean | 4 | 3 | D435-like | 0 mm | 50 | 90% [79, 96] | 0 | 0 | 0 | 0 | 5 | 0 | 3.3 |

### Segmentation quality

Scored with ground-truth labels on the points above the table. An object counts as correctly segmented when its best-matching segment has IoU >= 0.5. A merged segment holds >= 30% of each of two or more objects; a split object has >= 20% of its points in each of two segments.

| objects from | layout | segmenter | objects | cameras | depth noise | visible objects | correctly segmented | merged segments | split objects | mean IoU |
|---|---|---|---|---|---|---|---|---|---|---|
| ycb | pile | convex | 4 | 3 | D435-like | 200 | 86% [81, 90] | 0 | 15 | 0.73 |
| ycb | pile | convex | 8 | 3 | D435-like | 397 | 83% [79, 86] | 1 | 19 | 0.72 |
| ycb | pile | euclidean | 4 | 3 | D435-like | 200 | 35% [29, 42] | 50 | 1 | 0.45 |
| ycb | pile | euclidean | 8 | 3 | D435-like | 397 | 15% [12, 19] | 53 | 1 | 0.27 |
| ycb | spread | convex | 4 | 3 | D435-like | 200 | 95% [91, 97] | 0 | 7 | 0.79 |
| ycb | spread | euclidean | 1 | 3 | D435-like | 300 | 100% [99, 100] | 0 | 0 | 1.00 |
| ycb | spread | euclidean | 4 | 3 | D435-like | 200 | 100% [98, 100] | 0 | 0 | 1.00 |

### Single-object success by object

Pooled over depth-noise settings. Objects are attributed by ground truth.

| object | 3 cam |
|---|---|
| 004_sugar_box | 75% [53, 89] (n=20) |
| 005_tomato_soup_can | 80% [58, 92] (n=20) |
| 006_mustard_bottle | 55% [34, 74] (n=20) |
| 008_pudding_box | 90% [70, 97] (n=20) |
| 009_gelatin_box (held out) | 60% [39, 78] (n=20) |
| 010_potted_meat_can (held out) | 20% [8, 42] (n=20) |
| 011_banana | 75% [53, 89] (n=20) |
| 012_strawberry (held out) | 100% [84, 100] (n=20) |
| 014_lemon | 100% [84, 100] (n=20) |
| 016_pear | 100% [84, 100] (n=20) |
| 018_plum | 100% [84, 100] (n=20) |
| 040_large_marker | 0% [0, 16] (n=20) |
| 043_phillips_screwdriver (held out) | 15% [5, 36] (n=20) |
| 056_tennis_ball (held out) | 100% [84, 100] (n=20) |
| 061_foam_brick | 80% [58, 92] (n=20) |

### What the YCB runs show

- **Real shapes are harder than primitives.** Spread scenes with 4 objects
  succeed 90% of the time, against 100% for primitives, and single objects
  70% (n = 300). The failures are `no_grasp` (75 trials) and `slip` (13).
- **Failure is concentrated in thin and awkward objects.** The marker (0%),
  screwdriver (15%) and potted meat can (20%) account for most
  `no_grasp` trials; the fruit and the tennis ball are at 100%. The marker
  is 19 mm high lying down and the screwdriver 36 mm, and in the failed
  trials the sampler found zero candidates. I did not isolate which check
  rejects them; a thin object lying flat leaves little room for the fingers
  and the hand against the table, which is the likely cause.
- **Segmentation gaps carry over.** In piles, convex segmentation gets 83 to
  86% of objects right against 15 to 35% for Euclidean. Spread objects are
  95% with convex, against 98 to 100% on primitives and 100% for Euclidean:
  curved scans (the banana, the pear) sometimes get cut in two.
- **Pick success does not separate the segmenters here either.** Piles: 74%
  (convex) vs 76% (Euclidean) with 4 objects, 88% vs 86% with 8. The
  intervals overlap completely, and this is still a "pick any object" task.
  With 8 objects there is more to choose from, which is probably why that
  pile does better than the 4-object one.
- **The seen / held-out split is not difficulty-matched.** The held-out
  objects average 59% single-object success against 76% for the seen ones,
  because the potted meat can and the screwdriver landed in the held-out set.
  Any later comparison on held-out objects has to account for that.
- **Not checked:** the mass and inertia are estimates, so slips on heavier
  scans (the potted meat can had 5) may partly reflect the mass guess.

## Not done yet

- A "pick this object" task, which would measure how clutter and segmentation
  affect picking a given object.
- Grasping flat or thin objects (boxes lying down, the marker): needs a sampler
  that can grasp from the side or slide a finger under, or a different hand.
- A planner comparison on scenes where the straight path is blocked.
- The rest of stretch A: the one-object check passed, but the full
  comparison (more objects, clutter, held-out objects) has not been run.
