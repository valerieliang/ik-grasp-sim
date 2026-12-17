# ik-grasp-sim

A simulated Franka Panda that sees a table of objects through depth cameras
and picks one up, built from classical parts: depth perception, antipodal grasp
sampling, damped least-squares IK, collision-checked motion planning and
torque control, all in MuJoCo. Then it is measured: 11,700 trials across
clutter, cameras, sensor noise, grasp error, planner and controller, with
every failure given a cause. A stretch goal compares the classical stack with
a learned policy (ACT) trained on its own demonstrations.

![Panda picking a tall box from four objects](docs/media/clutter_success.gif)

*The dots are the point cloud the robot sees (one colour per detected object),
the yellow lines are candidate grasps, and the green pads are the grasp it
chose.*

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
- **A learned policy matches the classical stack one object at a time and
  fails in piles.** ACT trained on demos from the classical stack gets 538 of
  900 picks on nine objects, one per scene, against 499 for the classical
  stack; in four-object piles it gets 23 of 100 against 81.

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
the full plan is in [docs/PROPOSAL.md](docs/PROPOSAL.md).

## 1. Seeing: why one camera is not enough

| One camera | Three cameras |
|---|---|
| ![one camera: no grasp](docs/media/single_view_no_grasp.gif) | ![three cameras: pick](docs/media/clutter_success.gif) |
| Same scene, one camera: the back faces are never seen, so the sampler finds no opposing contacts (`no_grasp`). | Three cameras: the cloud covers both sides and the pick succeeds. |

| Flat box, two cameras | Flat box, three cameras |
|---|---|
| ![flat box, 2 cameras](docs/media/flat_box_2_cameras.gif) | ![flat box, 3 cameras](docs/media/flat_box_3_cameras.gif) |
| No antipodal pair is visible. | The third view finds the far side. |

In the 600-trial baseline, single objects succeed 86% of the time with two
views and 96% with three; one view succeeds once in 200 trials. Depth noise
costs about 8 points, all through `no_grasp`, because noisy normals push
contacts out of the friction cone. Execution never failed once a plan
existed. Tables: [docs/RESULTS.md](docs/RESULTS.md).

## 2. Clutter: piles, segmentation and real objects

Objects dropped into a heap touch and hide each other, so one cluster can hold
several objects. Convex segmentation cuts where a surface bends inward, the
crease between two objects.

| Euclidean clustering | Convex segmentation |
|---|---|
| ![pile, euclidean: merged blob](docs/media/pile_euclidean_merged.gif) | ![pile, convex: split at creases](docs/media/pile_convex_split.gif) |
| Touching objects merge into one blob and no grasp is found. | The same pile, cut at inward creases: the robot picks one object. |

| 8 YCB objects in a pile | Clearing the table |
|---|---|
| ![YCB pile](docs/media/ycb_pile_8.gif) | ![clearing the table](docs/media/clear_table_3.gif) |
| Scanned YCB objects (15 meshes, convex pieces from CoACD for collisions); the robot lifts the pudding box. | Three objects picked one after another, sensing the scene again after each. |

- Euclidean clustering gets 15 to 35% of objects in piles right; convex gets
  83 to 94%, at the cost of some over-split curved objects.
- **Pick success does not separate the segmenters** (74% against 76% with 4
  YCB objects), because the task is "pick any object". Asking for one object
  is below.
- Real shapes are harder than primitives: 4-object spread scenes succeed 90%
  against 100%, and single YCB objects 70%. The marker (0%), screwdriver
  (15%) and potted meat can (20%) account for most `no_grasp` trials.

Rebuilding the YCB data (not in the repository) takes about 15 minutes:
`python -I scripts/prepare_ycb.py`. Tables: [docs/RESULTS.md](docs/RESULTS.md).

### Picking a chosen object

Here the robot is asked for one object, identified by a location with a 1 cm
error (a stand-in for a detector or a click). It considers only grasps on the
segment nearest that location, within 4 cm of it, and only that object counts.
If it can plan no pick for it, it may move other objects to the bin and look
again. YCB piles, 50 runs per cell, seeds and requested objects paired:

| Segmentation | 4 objects: first try | 4 objects: with clearing | 8 objects: first try | 8 objects: with clearing |
|---|---|---|---|---|
| Euclidean | 32% | 48% | 16% | 30% |
| Convex | 26% | 42% | 16% | 28% |
| Ground truth (upper bound) | 34% | 50% | 16% | 42% |

- **Segmentation is not the bottleneck.** Even ground truth gets only 34% and
  16% on the first try, and the intervals overlap.
- **Over half of the missing grasps are the object itself.** With ground-truth
  segmentation, 61 of 100 requested objects had no candidate grasp. Removing
  every other object, without moving the requested one, gave 27 of them a
  grasp; the other 34, mostly flat boxes and the marker, still had none.
- **Poor segmentation picks the wrong thing.** If any grasp on the selected
  segment is allowed, Euclidean clustering lifts the wrong object 19 and 22
  times in 50 (4 and 8 objects), convex 0 and 3 times.
- **Clearing stalls on ungraspable piles.** 173 of 180 failed runs ended with
  no pick plannable for anything left. Getting further needs a way to move what
  cannot be grasped, such as pushing, or better grasps for flat boxes.
- **Caveats:** the location is horizontal only, so a stacked object can be
  mistaken for the one below; it is re-read from the simulator on each look; a
  requested object lifted while clearing counts, though nothing recognises it.

Tables: [results/target.md](results/target.md) and
[results/retrieve.md](results/retrieve.md). Reproduce with
`scripts/run_target.py`, `scripts/run_retrieve.py` and
`scripts/diagnose_target.py` (the missing-grasp counts).

## 3. Moving: collision-checked motion planning

The planner sees only what the cameras saw, so each link becomes spheres
checked against the fused cloud with a margin (15 mm in free space, 4 mm on
the final approach). RRT-Connect was written from scratch and compared with
OMPL's on the same checker. On the `pillars` layout (two wide blocks between
the robot and three objects):

| layout | straight | straight_checked | rrt | rrt_connect | ompl |
|---|---|---|---|---|---|
| pillars, 3 objects | 52% [39, 65] | 58% [44, 71] | 60% [46, 72] | 62% [48, 74] | 62% [48, 74] |
| pile, 8 objects | 96% [87, 99] | 84% [71, 92] | 84% [71, 92] | 84% [71, 92] | 84% [71, 92] |

- Checking turns most collisions into refusals rather than successes: behind
  the pillars `collision` falls from 24 to 2 in 50, but 17 trials end in
  `planning_failure` instead.
- The from-scratch RRT-Connect matches OMPL on success, rejected grasps and
  path length.
- In piles the checker hurts (96% to 84%): 4 mm clearance rejects approaches
  between touching objects that in fact succeed, and scenery taller than the
  30 cm camera crop is invisible to it.

OMPL has no Windows wheel, so it runs in Linux or WSL
(`pip install -r requirements.txt ompl`, then `python -I scripts/run_planning.py --trials 50`).
Full findings: [docs/DESIGN.md](docs/DESIGN.md#milestone-3-collision-checked-motion).

## 4. Touching: torque control and impedance

From the approach onwards the hand behaves like a damped spring (100 N/m
sideways, 1000 N/m along the approach). A force stop ends the approach when
contact force passes a threshold. With a 20 mm grasp offset, success and
median peak contact force:

| layout | servo | servo + 20 N stop | impedance | impedance + 20 N stop |
|---|---|---|---|---|
| spread, 4 objects | 74%, 254 N | 55%, 108 N | 79%, 110 N | 56%, 87 N |
| pile, 8 objects | 70%, 156 N | 51%, 51 N | 75%, 55 N | 51%, 51 N |

Impedance lowers impact forces without costing success. The force stop hurts
(about 20 points): a finger landing on top of an object trips it, and closing
there grabs nothing. Forces are simulator impact spikes with no sensor noise,
so compare columns rather than reading them against a real arm.

| Grasp executed 1 cm off: slip | 2 cm off: the hand bumps the ball first |
|---|---|
| ![pose error: slip](docs/media/pose_error_slip.gif) | ![pose error: collision](docs/media/pose_error_collision.gif) |
| A can, grasped off-centre, slips out. | A ball is pushed away before the fingers close. |

## 5. Measuring everything: the full evaluation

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

### Where it breaks

| A 7 cm tuna can | A 2 cm marker |
|---|---|
| ![tuna can width limit](docs/media/tuna_can_width_limit.gif) | ![marker too thin](docs/media/ycb_marker_too_thin.gif) |
| Wider than the hand allows (the sampler caps width at 7 cm for pad clearance). | Lying flat, there is no room for the fingers. |

These are limits of the hand and the sampler, not of perception.

## 6. Stretch A: a learned policy

Can ACT (action chunking transformer, via LeRobot), trained on demos from the
classical stack, pick one object in this simulation at all? The plan, steps
and decision thresholds are in [docs/STRETCH_A_CHECK.md](docs/STRETCH_A_CHECK.md).

**Setup.** One object (`018_plum`, dropped alone), 50 demos from successful
classical-stack trials (seeds 20000 to 20049, never overlapping the test
scenes). The policy sees the three fixed cameras as RGB at 320x240, the 7 joint
angles and the finger width, and outputs joint targets and a gripper command at
20 Hz. It gets **no depth**, so it sees less than the classical stack does.
ACT ran with default settings (ResNet-18, batch 8). Success uses the grid's
rule at any time within 12 s.

**Making the demos consistent.** A plum is round, so the sampler's grasp yaw
was close to random from demo to demo, which gives a policy similar images with
different right answers. A demo-only closing-direction preference
(`TrialConfig.closing_yaw`, off by default so the grid is unchanged) cut the
spread from 28° to 15°, with 43 of 50 demos within 10° of one direction, and
the classical stack still succeeds 50 of 50.

![grasp yaw and tilt of the 50 demos, with and without the preference](results/demo_grasps.png)

Other checks: replaying 10 recorded action sequences in fresh scenes (10 of 10
succeeded) and overfitting 5 demos (5 of 5).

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

### The full comparison: nine objects, then piles

The one-object check passed, so the comparison went on in two stages (plan and
pre-set thresholds in [docs/STRETCH_A_PLAN.md](docs/STRETCH_A_PLAN.md)). Both
use the same ACT settings and the same task, picking up any object. Policies
were chosen on development scenes (seeds 7000 to 7049) and run once on fresh
final scenes (seeds 8000 to 8099). Every demo comes from a successful classical
trial. The policy sees RGB only; the classical stack sees depth.

**Nine objects, one per scene.** The seen YCB objects except the marker, which
the classical stack never picks (0 of 20) and so cannot demonstrate. Each is
dropped in a random orientation, so the scenes are harder for the classical
stack than the upright, spread-out ones of milestone 2. 450 demos (50 per
object), 100,000 steps (2 h 50 min), 100 final scenes per object
([results/stretch_a_stage2_final.md](results/stretch_a_stage2_final.md)):

| Object | ACT | Classical |
|---|---|---|
| 018_plum | 94 | 99 |
| 014_lemon | 91 | 97 |
| 011_banana | 86 | 48 |
| 016_pear | 84 | 71 |
| 005_tomato_soup_can | 59 | 49 |
| 061_foam_brick | 57 | 73 |
| 006_mustard_bottle | 33 | 34 |
| 008_pudding_box | 19 | 13 |
| 004_sugar_box | 15 | 15 |
| **All nine, of 900** | **538 (57 to 63%)** | **499 (52 to 59%)** |

- **The total hides who is better where.** In the 514 scenes where the
  classical stack planned a grasp it succeeded in 499 (97%), and ACT in 422
  (82%). In the other 386 the arm never moved (no grasp or no plan), and ACT
  succeeded in 116 of them.
- **ACT is not winning by retrying.** 511 of its 538 successes came within 7 s,
  at a median of 5.8 s.
- **The fixed closing direction helped only the round objects.** The plum and
  lemon keep it; for the other seven it barely narrowed the spread of the
  demos ([results/stretch_a_classical.md](results/stretch_a_classical.md)).

**Four objects in a pile.** Four objects drawn from the same nine and dropped
together. Which object to pick is the new problem, so the demos try the highest
segment first (`TrialConfig.prefer_highest`, demo-only, off by default). That
raised the share of picks on the highest object from 20 to 27 of 44 and cost the
classical stack one scene in 50. 500 demos (682 trials), 100,000 steps.

| Final scenes (100) | Successes | 95% Wilson interval |
|---|---|---|
| Classical stack | 81 | 72 to 87% |
| ACT, 100,000 steps | 23 | 16 to 32% |

ACT is under the pre-set line (30% of the classical stack's successes) on both
the development scenes (10 of 50 against 42) and the final ones. Of its 77
failures, 53 never had an object between both pads, 21 touched one without
lifting it, and 3 lifted one without holding it. The classical stack succeeded
in 62 scenes where ACT failed, and ACT in 4 where the classical stack failed.
These are counts, not causes: more demos, longer training, a wrist camera or a
policy told which object to pick are untested.

**Objects never in a demo.** The five held-out YCB objects, run once with no
retraining ([results/stretch_a_heldout_single.md](results/stretch_a_heldout_single.md),
[results/stretch_a_heldout_pile.md](results/stretch_a_heldout_pile.md)):

| Held-out object, alone, 100 scenes | ACT | Classical |
|---|---|---|
| 043_phillips_screwdriver | 90 | 26 |
| 009_gelatin_box | 27 | 16 |
| 010_potted_meat_can | 35 | 33 |
| 012_strawberry | 91 | 95 |
| 056_tennis_ball | 94 | 92 |
| **All five, of 500** | **337 (63 to 71%)** | **262 (48 to 57%)** |

- **One object at a time, ACT does as well on unseen objects as on seen ones**
  (67% against 60%). Most of the gap to the classical stack is the
  screwdriver; without it the totals are 247 and 236 of 400.
- **In piles of held-out objects it does no better than on seen ones:** 24 of
  100 against 75 for the classical stack.

**Caveats.** RGB against depth; the classical stack refuses a scene it cannot
plan for, while ACT always moves; both policies saw only these nine objects;
intervals are about 6 points wide at 900 trials and 15 at 100, and a policy was
trained once per stage, so a different training seed could move a result. The
nine-object result needs the first caveat most: the classical stack's 55% here
is a property of these scenes (random orientations), not of the pipeline.

```powershell
.venv-learn\Scripts\python scripts\eval_policy.py CHECKPOINT --object-set ycb_demo --n-objects 4 --prefer-highest --closing-yaw none --seeds 8000:8100 --classical
```

`scripts/check_demo_preference.py` and `scripts/check_pick_order.py` make the
two baseline tables above; `record_demos.py` takes `--object` (several names, one
folder each) or `--object-set` with `--n-objects`.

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
| [results/](results) | CSV (one row per trial) and Markdown tables for every experiment |
| [docs/DESIGN.md](docs/DESIGN.md) | What each of milestones 1 to 4 built and found |
| [docs/RESULTS.md](docs/RESULTS.md) | Detailed tables for milestones 1 and 2 |
| [docs/STRETCH_A_CHECK.md](docs/STRETCH_A_CHECK.md) | The stretch A one-object check, its plan and result |
| [docs/STRETCH_A_PLAN.md](docs/STRETCH_A_PLAN.md) | The full stretch A comparison: nine objects, piles, held-out objects |
| [docs/PROPOSAL.md](docs/PROPOSAL.md) | The original plan |
| [docs/media/](docs/media) | Every clip; `scripts/make_readme_gifs.py` records them and checks each still ends the way its caption says |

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
(milestone 5). `run_target.py` makes `target.*` and `run_retrieve.py` makes
`retrieve.*` (picking a chosen object). `--summarise-only` rebuilds
the tables from the CSV. They use 4 worker processes by default (`--workers`).
