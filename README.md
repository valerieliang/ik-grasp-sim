# ik-grasp-sim

[![tests](https://github.com/valerieliang/ik-grasp-sim/actions/workflows/ci.yml/badge.svg)](https://github.com/valerieliang/ik-grasp-sim/actions/workflows/ci.yml)
[![license: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)

A simulated Franka Panda that sees a table of objects through depth cameras
and picks one up, built from classical parts: depth perception, antipodal grasp
sampling, damped least-squares IK, collision-checked motion planning and
torque control, all in MuJoCo. It is then evaluated over 11,700 trials across
clutter, cameras, sensor noise, grasp error, planner and controller, with
every failure given a cause. A stretch goal compares the classical stack with
a learned policy (ACT) trained on its own demonstrations.

![Panda picking a tall box from four objects](docs/media/clutter_success.gif)

*The dots are the point cloud the robot sees (one colour per detected object),
the yellow lines are candidate grasps, and the green pads are the grasp it
chose.*

## Try it in two minutes

No GPU, display or downloads needed (Linux or macOS; Windows commands are in
[docs/usage.md](docs/usage.md)):

```bash
git clone https://github.com/valerieliang/ik-grasp-sim && cd ik-grasp-sim
python -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"
export MUJOCO_GL=egl          # headless rendering on Linux; skip on macOS and Windows
python scripts/record.py --seed 0 --out clips/seed0.gif   # one pick, like the clip above
python -m pytest              # about 2 minutes
```

On Linux, headless rendering needs Mesa's EGL (`sudo apt install libegl1 libgl1
libgl1-mesa-dri libglx-mesa0`). With a display, `python scripts/watch.py` opens
the live viewer. Every option is in [docs/usage.md](docs/usage.md).

## What it found

- **Cameras matter most.** One camera picks 0% of the time, two 43%, three 76%
  (YCB piles). An antipodal sampler has to see both contact faces.
- **Segmentation matters for perception, not for "pick any object".** Convex
  segmentation recovers 83 to 94% of objects in piles where Euclidean
  clustering gets 15 to 35%, yet pick success barely moves.
- **Retrieving a chosen object is much harder than picking any object**: 16 to
  34% of requests on the first try. Moving blockers first raises that to 28 to
  50%; what is left is limited by what the hand can grasp.
- **Collision checking made planning safer, not more successful.** It turns
  most collisions into refusals; on a partial point cloud its margins also
  reject approaches that would have worked.
- **Impedance control softens contact without costing picks.** Median peak
  force halves at a 20 mm grasp error.
- **Most failures happen before the arm moves**, in grasp synthesis: thin or
  flat objects the hand cannot close on, and sides the cameras never saw.
- **A learned policy does as well as the classical stack one object at a time
  and fails in piles.** ACT trained on demos from the classical stack gets 538
  of 900 picks on nine objects, one per scene (57 to 63%), against 499 for the
  classical stack (52 to 59%), though it sees RGB where the classical stack
  sees depth; in four-object piles it gets 23 of 100 against 81.

## The pipeline

| Stage | What it does | File |
|---|---|---|
| Scene | Table, primitive or scanned YCB objects, spread or piled, up to three 640x480 cameras | [scene.py](ik_grasp_sim/scene.py) |
| Sensing | Rendered depth with a D435-like noise model, fused into a world-frame cloud | [camera.py](ik_grasp_sim/camera.py) |
| Perception | Table-plane RANSAC, then Euclidean or convex (crease-cutting) segmentation | [perception.py](ik_grasp_sim/perception.py) |
| Grasp synthesis | Antipodal pairs in a friction cone on the partial cloud, hand and approach checked against the cloud | [grasp.py](ik_grasp_sim/grasp.py) |
| IK | Damped least squares with joint-limit active set and random restarts | [ik.py](ik_grasp_sim/ik.py) |
| Planning | Collision checker on the cloud, RRT-Connect from scratch, OMPL as reference | [planning.py](ik_grasp_sim/planning.py) |
| Control | Position servo, or torque control with Cartesian impedance and a force stop | [control.py](ik_grasp_sim/control.py) |
| Execution | Pregrasp, straight approach, close, lift, 1 s hold | [pick.py](ik_grasp_sim/pick.py) |
| Evaluation | Paired seeds, 95% Wilson intervals, one failure label per trial | [experiment.py](ik_grasp_sim/experiment.py), [evaluation.py](ik_grasp_sim/evaluation.py) |

**Success** means an object rose at least 8 cm and was still between both pads
after a 1 s hold. **Failure labels**: `perception_miss` (no cluster),
`no_grasp` (no collision-free antipodal grasp), `no_ik` (no IK solution among
the top 25 grasps), `planning_failure` (IK solutions existed but none had a
collision-free path), `collision` (unplanned contact, or the target pushed
more than 1.5 cm before closing), `slip` (never secured, or lost while
lifting) and `drop` (lost during the hold).

Design details for each milestone are in [docs/DESIGN.md](docs/DESIGN.md), and
the original plan is in [docs/archive/PROPOSAL.md](docs/archive/PROPOSAL.md).

## Results at a glance

**Why one camera is not enough.** The same scene, seen from one camera and from
three: an antipodal sampler needs both contact faces in the point cloud.

| One camera | Three cameras |
|---|---|
| ![one camera: no grasp](docs/media/single_view_no_grasp.gif) | ![three cameras: pick](docs/media/clutter_success.gif) |
| The back faces are never seen, so no opposing contacts exist (`no_grasp`). | The cloud covers both sides and the pick succeeds. |

**Success at the reference condition** (full factorial grid: YCB objects
dropped into piles; 3 cameras, D435-like depth noise, RRT-Connect, position
servo, 50 scenes per row):

| objects | success (95% Wilson) | no_grasp | planning_failure | collision | slip |
|---|---|---|---|---|---|
| 1 | 62% [48, 74] | 18 | 0 | 0 | 1 |
| 4 | 76% [63, 86] | 6 | 6 | 0 | 0 |
| 8 | 84% [71, 92] | 2 | 4 | 2 | 0 |

More clutter scores higher only because the task is "pick any object": eight
objects give more chances that something is graspable. Retrieving a *chosen*
object is the hard version, and it succeeds 16 to 34% of the time on the first
try ([experiment 2](docs/experiments/2-clutter.md#picking-a-chosen-object)).

**How picks fail**, by factor level (more cameras remove `no_grasp`; execution
rarely fails once a plan exists):

![share of trials ending in each failure, by factor level](results/failure_taxonomy.png)

**Learned policy against the classical stack.** ACT trained on demos from the
classical stack (450 for the nine-object stage, 500 for the piles), run on final
scenes it never saw (RGB only, where the classical stack sees depth):

| | Classical | ACT |
|---|---|---|
| Nine objects, one per scene (900 scenes) | 499 | 538 |
| Four-object piles (100 scenes) | 81 | 23 |

Full tables, setup and caveats: [docs/experiments/6-learned-policy.md](docs/experiments/6-learned-policy.md).

## What is written here, and what is used

**Written for this project:** the Panda MJCF model, depth-noise sensor model and
multi-view fusion, table-plane RANSAC and both segmenters (Euclidean and convex
crease-cutting), the antipodal grasp sampler, damped least-squares IK with a
joint-limit active set, the collision checker, RRT-Connect, the Cartesian
impedance controller, the demo recorder for imitation learning, and the
evaluation harness (paired seeds, Wilson intervals, failure taxonomy).

**Used, not written:** MuJoCo for physics and rendering, NumPy and SciPy, the
YCB object scans (with CoACD for convex collision pieces), OMPL as the
reference planner, and LeRobot's ACT implementation for the learned policy.

## The experiments

| | Question | Headline |
|---|---|---|
| [1. Seeing](docs/experiments/1-seeing.md) | How many cameras does grasping need? | One camera 0%, two 43%, three 76% |
| [2. Clutter](docs/experiments/2-clutter.md) | Does segmentation matter? Can it fetch a chosen object? | Segmentation yes, pick success no; chosen object 16 to 34% |
| [3. Moving](docs/experiments/3-planning.md) | What does collision-checked planning buy? | Safer, not more successful; matches OMPL |
| [4. Touching](docs/experiments/4-compliance.md) | Does impedance control help? | Peak force halves, success unchanged |
| [5. Full evaluation](docs/experiments/5-full-evaluation.md) | Which factors matter, how do picks fail? | 11,700 trials; failures are mostly before the arm moves |
| [6. Learned policy](docs/experiments/6-learned-policy.md) | Can ACT match the classical stack? | Single objects yes, piles no |

Reproduce the whole evaluation with one command (53 minutes on 8 workers; Linux
or WSL, after `pip install -e ".[dev,ompl]"` and
`python -I scripts/prepare_ycb.py`):

```bash
python -I scripts/run_grid.py
```

## Not done yet

- Retrieving objects the hand cannot grasp: pushing or other non-grasping
  moves, and recognising the requested object rather than being told where it is.
- Grasping flat or thin objects (boxes lying down, the marker): needs a sampler
  that can grasp from the side or slide a finger under, or a different hand.
- A planner comparison on scenes where the straight path is blocked.
- Why ACT fails in piles, and whether more demos, a wrist camera, or telling
  it which object to pick closes the gap; eight-object piles; diffusion policy.

## Repository map

| Where | What |
|---|---|
| [ik_grasp_sim/](ik_grasp_sim) | The simulator, perception, planning, control and evaluation code |
| [scripts/](scripts) | One script per experiment, plus `watch.py`, `record.py` and `make_readme_gifs.py` |
| [tests/](tests) | Pipeline, evaluation and demo tests (YCB and OMPL tests skip when those are missing) |
| [results/](results) | CSV (one row per trial) and Markdown tables for every experiment |
| [docs/](docs/README.md) | Experiment write-ups, usage, design notes, detailed tables, archived plans |
