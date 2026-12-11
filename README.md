# ik-grasp-sim

RGB-D pick-and-place with a simulated Franka Panda in MuJoCo, built from
classical parts: depth perception, antipodal grasp sampling, damped
least-squares IK and joint position control. The full plan is in
[docs/PROPOSAL.md](docs/PROPOSAL.md). This README covers **milestone 1**.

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

- Primitive objects instead of YCB meshes (milestone 2), and a hand-built
  Panda model instead of the MuJoCo Menagerie one.
- No collision-aware motion planning. Arm links can hit objects on the way
  in; those trials are labelled `collision` (milestone 3).

**Success** means an object rose at least 8 cm and was still between both
pads after a 1 s hold. **Failure labels**: `perception_miss` (no cluster),
`no_grasp` (no collision-free antipodal grasp), `no_ik` (no IK solution for
pregrasp, approach and lift among the top 25 grasps), `collision` (unplanned
contact, or the target pushed more than 1.5 cm before closing, then failure),
`slip` (never secured, or lost while lifting) and `drop` (lost during the hold).

## Running it

```powershell
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
.venv\Scripts\python -m pytest
.venv\Scripts\python scripts\run_baseline.py --trials 50
```

The baseline writes `results/baseline.csv` (one row per trial) and
`results/baseline.md` (the tables below). `--summarise-only` rebuilds the
tables from the CSV. It uses 4 worker processes by default (`--workers`).

## Baseline results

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

### Not done yet in milestone 1

- Grasp-pose noise is implemented (`TrialConfig.pose_noise`) but is not in
  this grid.
- 8-object clutter, YCB objects, motion planning and impedance control belong
  to later milestones (see the proposal).
- No video clip yet.
