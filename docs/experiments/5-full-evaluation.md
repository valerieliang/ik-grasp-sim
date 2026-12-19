# 5. Measuring everything: the full evaluation

[README](../../README.md) · [all experiments](README.md)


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
the other half on Windows. Outputs: [grid.md](../../results/grid.md) (all tables,
including every cell), [grid.csv](../../results/grid.csv) (one row per trial) and
[grid_cells.csv](../../results/grid_cells.csv) (one row per cell).

| A successful pick | A failed pick |
|---|---|
| ![successful pick from 8 YCB objects](../media/grid_success.gif) | ![failed pick: the hand collides on the approach](../media/grid_failure.gif) |
| 8 objects: the soup can is lifted off the pile. | 8 objects: the hand disturbs the pile on the way in and comes up empty (`collision`). |

## Success at the reference condition

| objects | success (95% Wilson) | no_grasp | planning_failure | collision | slip |
|---|---|---|---|---|---|
| 1 | 62% [48, 74] | 18 | 0 | 0 | 1 |
| 4 | 76% [63, 86] | 6 | 6 | 0 | 0 |
| 8 | 84% [71, 92] | 2 | 4 | 2 | 0 |

## How picks fail

![share of trials ending in each failure, by factor level](../../results/failure_taxonomy.png)

## Findings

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

## Where it breaks

| A 7 cm tuna can | A 2 cm marker |
|---|---|
| ![tuna can width limit](../media/tuna_can_width_limit.gif) | ![marker too thin](../media/ycb_marker_too_thin.gif) |
| Wider than the hand allows (the sampler caps width at 7 cm for pad clearance). | Lying flat, there is no room for the fingers. |

These are limits of the hand and the sampler, not of perception.
