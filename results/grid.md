# Milestone 5: the full evaluation grid

11700 trials from `results/grid.csv`: 216 grid cells of 50 trials, scene seeds 7000 to 7049, paired across cells. YCB objects dropped into piles, convex segmentation, no force stop. Per-cell numbers are also in `results/grid_cells.csv`.

Crashed trials: none.

## Success by clutter level, reference condition

3 cameras, D435-like depth noise, RRT-Connect, position servo, no added pose error. 95% Wilson intervals; failure columns count trials.

| objects | n | success | perception_miss | no_grasp | no_ik | planning_failure | collision | slip | drop |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 50 | 62% [48, 74] | 0 | 18 | 0 | 0 | 0 | 1 | 0 |
| 4 | 50 | 76% [63, 86] | 0 | 6 | 0 | 6 | 0 | 0 | 0 |
| 8 | 50 | 84% [71, 92] | 0 | 2 | 0 | 4 | 2 | 0 | 0 |

## Success by factor

Each row pools every cell with that level. All rows except the camera ones pool the 2- and 3-camera cells only, because one camera almost always fails. The same scenes appear in many cells, so the interval is a 95% bootstrap over scenes, not a Wilson interval over trials. The last column is the change from the factor's first level, paired by scene (by seed for clutter, where the scenes differ), in points.

| factor | level | trials | success % | 1 object % | 4 objects % | 8 objects % | change (points) |
|---|---|---|---|---|---|---|---|
| clutter (objects) | 1 | 2400 | 47 [36, 58] | 47 | - | - | - |
| clutter (objects) | 4 | 2400 | 61 [52, 70] | - | 61 | - | +15 [-1, +30] |
| clutter (objects) | 8 | 2400 | 71 [63, 78] | - | - | 71 | +24 [+10, +38] |
| cameras | 1 | 3600 | 0 [0, 0] | 0 | 0 | 0 | - |
| cameras | 2 | 3600 | 43 [36, 50] | 32 | 43 | 53 | +43 [+36, +50] |
| cameras | 3 | 3600 | 76 [70, 82] | 62 | 80 | 88 | +76 [+70, +82] |
| depth noise | off | 3600 | 63 [57, 69] | 48 | 65 | 77 | - |
| depth noise | D435-like | 3600 | 56 [50, 62] | 46 | 58 | 64 | -7 [-11, -3] |
| grasp-pose error | 0 mm | 2400 | 60 [54, 65] | 46 | 62 | 71 | - |
| grasp-pose error | 5 mm | 2400 | 60 [54, 66] | 48 | 62 | 71 | +0 [-1, +2] |
| grasp-pose error | 10 mm | 2400 | 59 [53, 65] | 46 | 61 | 70 | -1 [-2, +1] |
| planner | rrt_connect | 3600 | 60 [54, 65] | 47 | 61 | 71 | - |
| planner | ompl | 3600 | 60 [54, 65] | 47 | 61 | 71 | +0 [+0, +0] |
| controller | servo | 3600 | 60 [54, 65] | 47 | 61 | 71 | - |
| controller | impedance | 3600 | 60 [54, 65] | 47 | 62 | 71 | -0 [-0, +0] |

## Failure taxonomy by factor

Percentage of trials ending in each failure, pooled as above. See [failure_taxonomy.png](failure_taxonomy.png).

| factor | level | trials | perception_miss | no_grasp | no_ik | planning_failure | collision | slip | drop |
|---|---|---|---|---|---|---|---|---|---|
| clutter (objects) | 1 | 2400 | 0.0 | 49.0 | 0.0 | 2.8 | 0.0 | 1.4 | 0.0 |
| clutter (objects) | 4 | 2400 | 0.0 | 27.0 | 0.0 | 8.5 | 2.3 | 0.8 | 0.0 |
| clutter (objects) | 8 | 2400 | 0.0 | 14.5 | 1.7 | 10.3 | 2.6 | 0.2 | 0.0 |
| cameras | 1 | 3600 | 0.7 | 99.3 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 |
| cameras | 2 | 3600 | 0.0 | 45.3 | 0.8 | 9.0 | 1.9 | 0.2 | 0.0 |
| cameras | 3 | 3600 | 0.0 | 15.0 | 0.3 | 5.4 | 1.4 | 1.4 | 0.0 |
| depth noise | off | 3600 | 0.0 | 27.0 | 0.8 | 6.7 | 1.6 | 0.8 | 0.0 |
| depth noise | D435-like | 3600 | 0.0 | 33.3 | 0.3 | 7.8 | 1.7 | 0.8 | 0.0 |
| grasp-pose error | 0 mm | 2400 | 0.0 | 30.2 | 0.5 | 7.5 | 1.7 | 0.5 | 0.0 |
| grasp-pose error | 5 mm | 2400 | 0.0 | 30.2 | 0.5 | 6.7 | 1.7 | 0.8 | 0.0 |
| grasp-pose error | 10 mm | 2400 | 0.0 | 30.2 | 0.7 | 7.5 | 1.6 | 1.1 | 0.0 |
| planner | rrt_connect | 3600 | 0.0 | 30.2 | 0.6 | 7.2 | 1.6 | 0.8 | 0.0 |
| planner | ompl | 3600 | 0.0 | 30.2 | 0.6 | 7.2 | 1.6 | 0.8 | 0.0 |
| controller | servo | 3600 | 0.0 | 30.2 | 0.6 | 7.2 | 1.7 | 0.8 | 0.0 |
| controller | impedance | 3600 | 0.0 | 30.2 | 0.6 | 7.2 | 1.6 | 0.8 | 0.0 |

## Planning time and path length

Trials with 2 or 3 cameras that reached the collision check. `free-space` is the time in the planner itself (home to pregrasp); `checking + planning` adds the collision checks on the approach and lift of every candidate grasp. Wall-clock times from parallel workers, so compare rows rather than reading them as absolute.

| planner | objects | trials | free-space median ms | free-space 95th pct ms | checking + planning median s | median path rad |
|---|---|---|---|---|---|---|
| rrt_connect | 1 | 612 | 1 | 12 | 0.01 | 1.60 |
| rrt_connect | 4 | 876 | 2 | 12 | 0.02 | 1.64 |
| rrt_connect | 8 | 1006 | 1 | 4 | 0.01 | 1.68 |
| ompl | 1 | 612 | 4 | 14 | 0.02 | 1.60 |
| ompl | 4 | 876 | 4 | 14 | 0.03 | 1.64 |
| ompl | 8 | 1006 | 3 | 5 | 0.01 | 1.68 |

## Time to pick

Successful trials with 2 or 3 cameras. `computing` is wall-clock sensing, grasp sampling, IK and planning; `moving` is simulated time from leaving home to the end of the 1 s hold.

| controller | objects | successes | median computing s | median moving s | median time to pick s |
|---|---|---|---|---|---|
| servo | 1 | 562 | 1.63 | 6.2 | 7.9 |
| servo | 4 | 736 | 2.64 | 6.2 | 9.1 |
| servo | 8 | 848 | 1.34 | 6.2 | 7.8 |
| impedance | 1 | 560 | 1.60 | 6.2 | 7.9 |
| impedance | 4 | 738 | 2.63 | 6.2 | 9.0 |
| impedance | 8 | 848 | 1.31 | 6.2 | 7.7 |

## Contact force on the approach

Trials with 2 or 3 cameras that executed a pick. `touched` is the share with more than 0.5 N on the robot; the force columns are over those only. Simulated forces without sensor noise.

| pose error | controller | approaches | touched | median peak N | 90th percentile N |
|---|---|---|---|---|---|
| 0 mm | servo | 742 | 2% | 37 | 291 |
| 0 mm | impedance | 742 | 3% | 31 | 82 |
| 5 mm | servo | 752 | 2% | 25 | 189 |
| 5 mm | impedance | 752 | 9% | 29 | 61 |
| 10 mm | servo | 740 | 13% | 63 | 133 |
| 10 mm | impedance | 740 | 18% | 38 | 67 |

## Success by object

Each object alone, dropped from a height, at the reference condition. 95% Wilson intervals.

| object | n | success | perception_miss | no_grasp | no_ik | planning_failure | collision | slip | drop |
|---|---|---|---|---|---|---|---|---|---|
| 004_sugar_box | 50 | 18% [10, 31] | 0 | 39 | 0 | 0 | 2 | 0 | 0 |
| 005_tomato_soup_can | 50 | 48% [35, 61] | 0 | 14 | 0 | 12 | 0 | 0 | 0 |
| 006_mustard_bottle | 50 | 16% [8, 29] | 0 | 39 | 0 | 2 | 1 | 0 | 0 |
| 008_pudding_box | 50 | 18% [10, 31] | 0 | 40 | 0 | 0 | 1 | 0 | 0 |
| 009_gelatin_box (held out) | 50 | 16% [8, 29] | 0 | 40 | 0 | 0 | 0 | 2 | 0 |
| 010_potted_meat_can (held out) | 50 | 18% [10, 31] | 0 | 35 | 0 | 1 | 1 | 4 | 0 |
| 011_banana | 50 | 42% [29, 56] | 0 | 28 | 0 | 0 | 1 | 0 | 0 |
| 012_strawberry (held out) | 50 | 98% [90, 100] | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| 014_lemon | 50 | 96% [87, 99] | 0 | 0 | 0 | 1 | 1 | 0 | 0 |
| 016_pear | 50 | 72% [58, 83] | 0 | 6 | 0 | 8 | 0 | 0 | 0 |
| 018_plum | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 040_large_marker | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 043_phillips_screwdriver (held out) | 50 | 32% [21, 46] | 0 | 34 | 0 | 0 | 0 | 0 | 0 |
| 056_tennis_ball (held out) | 50 | 90% [79, 96] | 0 | 0 | 0 | 5 | 0 | 0 | 0 |
| 061_foam_brick | 50 | 66% [52, 78] | 0 | 13 | 0 | 0 | 2 | 2 | 0 |

## What collision checking costs

The reference condition without the collision check (`straight`, not part of the grid), on the same scenes. The last column counts scenes only one of the two solved: unchecked / checked.

| objects | straight, unchecked | rrt_connect, checked | won only by |
|---|---|---|---|
| 1 | 62% [48, 74] | 62% [48, 74] | 0 / 0 |
| 4 | 88% [76, 94] | 76% [63, 86] | 6 / 0 |
| 8 | 92% [81, 97] | 84% [71, 92] | 4 / 0 |

## Every cell

95% Wilson intervals; failure columns count trials.

| clutter (objects) | cameras | depth noise | grasp-pose error | planner | controller | n | success | perception_miss | no_grasp | no_ik | planning_failure | collision | slip | drop |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 1 | off | 0 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | off | 0 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | off | 0 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | off | 0 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | off | 5 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | off | 5 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | off | 5 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | off | 5 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | off | 10 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | off | 10 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | off | 10 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | off | 10 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | D435-like | 0 mm | ompl | impedance | 50 | 0% [0, 7] | 2 | 48 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | D435-like | 0 mm | ompl | servo | 50 | 0% [0, 7] | 2 | 48 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | D435-like | 0 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 2 | 48 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | D435-like | 0 mm | rrt_connect | servo | 50 | 0% [0, 7] | 2 | 48 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | D435-like | 5 mm | ompl | impedance | 50 | 0% [0, 7] | 2 | 48 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | D435-like | 5 mm | ompl | servo | 50 | 0% [0, 7] | 2 | 48 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | D435-like | 5 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 2 | 48 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | D435-like | 5 mm | rrt_connect | servo | 50 | 0% [0, 7] | 2 | 48 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | D435-like | 10 mm | ompl | impedance | 50 | 0% [0, 7] | 2 | 48 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | D435-like | 10 mm | ompl | servo | 50 | 0% [0, 7] | 2 | 48 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | D435-like | 10 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 2 | 48 | 0 | 0 | 0 | 0 | 0 |
| 1 | 1 | D435-like | 10 mm | rrt_connect | servo | 50 | 0% [0, 7] | 2 | 48 | 0 | 0 | 0 | 0 | 0 |
| 1 | 2 | off | 0 mm | ompl | impedance | 50 | 30% [19, 44] | 0 | 30 | 0 | 5 | 0 | 0 | 0 |
| 1 | 2 | off | 0 mm | ompl | servo | 50 | 30% [19, 44] | 0 | 30 | 0 | 5 | 0 | 0 | 0 |
| 1 | 2 | off | 0 mm | rrt_connect | impedance | 50 | 30% [19, 44] | 0 | 30 | 0 | 5 | 0 | 0 | 0 |
| 1 | 2 | off | 0 mm | rrt_connect | servo | 50 | 30% [19, 44] | 0 | 30 | 0 | 5 | 0 | 0 | 0 |
| 1 | 2 | off | 5 mm | ompl | impedance | 50 | 36% [24, 50] | 0 | 30 | 0 | 2 | 0 | 0 | 0 |
| 1 | 2 | off | 5 mm | ompl | servo | 50 | 36% [24, 50] | 0 | 30 | 0 | 2 | 0 | 0 | 0 |
| 1 | 2 | off | 5 mm | rrt_connect | impedance | 50 | 36% [24, 50] | 0 | 30 | 0 | 2 | 0 | 0 | 0 |
| 1 | 2 | off | 5 mm | rrt_connect | servo | 50 | 36% [24, 50] | 0 | 30 | 0 | 2 | 0 | 0 | 0 |
| 1 | 2 | off | 10 mm | ompl | impedance | 50 | 32% [21, 46] | 0 | 30 | 0 | 4 | 0 | 0 | 0 |
| 1 | 2 | off | 10 mm | ompl | servo | 50 | 32% [21, 46] | 0 | 30 | 0 | 4 | 0 | 0 | 0 |
| 1 | 2 | off | 10 mm | rrt_connect | impedance | 50 | 32% [21, 46] | 0 | 30 | 0 | 4 | 0 | 0 | 0 |
| 1 | 2 | off | 10 mm | rrt_connect | servo | 50 | 32% [21, 46] | 0 | 30 | 0 | 4 | 0 | 0 | 0 |
| 1 | 2 | D435-like | 0 mm | ompl | impedance | 50 | 30% [19, 44] | 0 | 33 | 0 | 2 | 0 | 0 | 0 |
| 1 | 2 | D435-like | 0 mm | ompl | servo | 50 | 30% [19, 44] | 0 | 33 | 0 | 2 | 0 | 0 | 0 |
| 1 | 2 | D435-like | 0 mm | rrt_connect | impedance | 50 | 30% [19, 44] | 0 | 33 | 0 | 2 | 0 | 0 | 0 |
| 1 | 2 | D435-like | 0 mm | rrt_connect | servo | 50 | 30% [19, 44] | 0 | 33 | 0 | 2 | 0 | 0 | 0 |
| 1 | 2 | D435-like | 5 mm | ompl | impedance | 50 | 30% [19, 44] | 0 | 33 | 0 | 2 | 0 | 0 | 0 |
| 1 | 2 | D435-like | 5 mm | ompl | servo | 50 | 30% [19, 44] | 0 | 33 | 0 | 2 | 0 | 0 | 0 |
| 1 | 2 | D435-like | 5 mm | rrt_connect | impedance | 50 | 30% [19, 44] | 0 | 33 | 0 | 2 | 0 | 0 | 0 |
| 1 | 2 | D435-like | 5 mm | rrt_connect | servo | 50 | 30% [19, 44] | 0 | 33 | 0 | 2 | 0 | 0 | 0 |
| 1 | 2 | D435-like | 10 mm | ompl | impedance | 50 | 32% [21, 46] | 0 | 33 | 0 | 1 | 0 | 0 | 0 |
| 1 | 2 | D435-like | 10 mm | ompl | servo | 50 | 32% [21, 46] | 0 | 33 | 0 | 1 | 0 | 0 | 0 |
| 1 | 2 | D435-like | 10 mm | rrt_connect | impedance | 50 | 32% [21, 46] | 0 | 33 | 0 | 1 | 0 | 0 | 0 |
| 1 | 2 | D435-like | 10 mm | rrt_connect | servo | 50 | 32% [21, 46] | 0 | 33 | 0 | 1 | 0 | 0 | 0 |
| 1 | 3 | off | 0 mm | ompl | impedance | 50 | 62% [48, 74] | 0 | 17 | 0 | 0 | 0 | 2 | 0 |
| 1 | 3 | off | 0 mm | ompl | servo | 50 | 64% [50, 76] | 0 | 17 | 0 | 0 | 0 | 1 | 0 |
| 1 | 3 | off | 0 mm | rrt_connect | impedance | 50 | 62% [48, 74] | 0 | 17 | 0 | 0 | 0 | 2 | 0 |
| 1 | 3 | off | 0 mm | rrt_connect | servo | 50 | 64% [50, 76] | 0 | 17 | 0 | 0 | 0 | 1 | 0 |
| 1 | 3 | off | 5 mm | ompl | impedance | 50 | 62% [48, 74] | 0 | 17 | 0 | 0 | 0 | 2 | 0 |
| 1 | 3 | off | 5 mm | ompl | servo | 50 | 62% [48, 74] | 0 | 17 | 0 | 0 | 0 | 2 | 0 |
| 1 | 3 | off | 5 mm | rrt_connect | impedance | 50 | 62% [48, 74] | 0 | 17 | 0 | 0 | 0 | 2 | 0 |
| 1 | 3 | off | 5 mm | rrt_connect | servo | 50 | 62% [48, 74] | 0 | 17 | 0 | 0 | 0 | 2 | 0 |
| 1 | 3 | off | 10 mm | ompl | impedance | 50 | 62% [48, 74] | 0 | 17 | 0 | 0 | 0 | 2 | 0 |
| 1 | 3 | off | 10 mm | ompl | servo | 50 | 62% [48, 74] | 0 | 17 | 0 | 0 | 0 | 2 | 0 |
| 1 | 3 | off | 10 mm | rrt_connect | impedance | 50 | 62% [48, 74] | 0 | 17 | 0 | 0 | 0 | 2 | 0 |
| 1 | 3 | off | 10 mm | rrt_connect | servo | 50 | 62% [48, 74] | 0 | 17 | 0 | 0 | 0 | 2 | 0 |
| 1 | 3 | D435-like | 0 mm | ompl | impedance | 50 | 62% [48, 74] | 0 | 18 | 0 | 0 | 0 | 1 | 0 |
| 1 | 3 | D435-like | 0 mm | ompl | servo | 50 | 62% [48, 74] | 0 | 18 | 0 | 0 | 0 | 1 | 0 |
| 1 | 3 | D435-like | 0 mm | rrt_connect | impedance | 50 | 62% [48, 74] | 0 | 18 | 0 | 0 | 0 | 1 | 0 |
| 1 | 3 | D435-like | 0 mm | rrt_connect | servo | 50 | 62% [48, 74] | 0 | 18 | 0 | 0 | 0 | 1 | 0 |
| 1 | 3 | D435-like | 5 mm | ompl | impedance | 50 | 62% [48, 74] | 0 | 18 | 0 | 0 | 0 | 1 | 0 |
| 1 | 3 | D435-like | 5 mm | ompl | servo | 50 | 62% [48, 74] | 0 | 18 | 0 | 0 | 0 | 1 | 0 |
| 1 | 3 | D435-like | 5 mm | rrt_connect | impedance | 50 | 62% [48, 74] | 0 | 18 | 0 | 0 | 0 | 1 | 0 |
| 1 | 3 | D435-like | 5 mm | rrt_connect | servo | 50 | 62% [48, 74] | 0 | 18 | 0 | 0 | 0 | 1 | 0 |
| 1 | 3 | D435-like | 10 mm | ompl | impedance | 50 | 60% [46, 72] | 0 | 18 | 0 | 1 | 0 | 1 | 0 |
| 1 | 3 | D435-like | 10 mm | ompl | servo | 50 | 60% [46, 72] | 0 | 18 | 0 | 1 | 0 | 1 | 0 |
| 1 | 3 | D435-like | 10 mm | rrt_connect | impedance | 50 | 60% [46, 72] | 0 | 18 | 0 | 1 | 0 | 1 | 0 |
| 1 | 3 | D435-like | 10 mm | rrt_connect | servo | 50 | 60% [46, 72] | 0 | 18 | 0 | 1 | 0 | 1 | 0 |
| 4 | 1 | off | 0 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | off | 0 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | off | 0 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | off | 0 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | off | 5 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | off | 5 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | off | 5 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | off | 5 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | off | 10 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | off | 10 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | off | 10 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | off | 10 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | D435-like | 0 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | D435-like | 0 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | D435-like | 0 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | D435-like | 0 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | D435-like | 5 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | D435-like | 5 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | D435-like | 5 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | D435-like | 5 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | D435-like | 10 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | D435-like | 10 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | D435-like | 10 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 1 | D435-like | 10 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 4 | 2 | off | 0 mm | ompl | impedance | 50 | 48% [35, 61] | 0 | 22 | 0 | 2 | 2 | 0 | 0 |
| 4 | 2 | off | 0 mm | ompl | servo | 50 | 48% [35, 61] | 0 | 22 | 0 | 2 | 2 | 0 | 0 |
| 4 | 2 | off | 0 mm | rrt_connect | impedance | 50 | 48% [35, 61] | 0 | 22 | 0 | 2 | 2 | 0 | 0 |
| 4 | 2 | off | 0 mm | rrt_connect | servo | 50 | 48% [35, 61] | 0 | 22 | 0 | 2 | 2 | 0 | 0 |
| 4 | 2 | off | 5 mm | ompl | impedance | 50 | 48% [35, 61] | 0 | 22 | 0 | 2 | 2 | 0 | 0 |
| 4 | 2 | off | 5 mm | ompl | servo | 50 | 48% [35, 61] | 0 | 22 | 0 | 2 | 2 | 0 | 0 |
| 4 | 2 | off | 5 mm | rrt_connect | impedance | 50 | 48% [35, 61] | 0 | 22 | 0 | 2 | 2 | 0 | 0 |
| 4 | 2 | off | 5 mm | rrt_connect | servo | 50 | 48% [35, 61] | 0 | 22 | 0 | 2 | 2 | 0 | 0 |
| 4 | 2 | off | 10 mm | ompl | impedance | 50 | 50% [37, 63] | 0 | 22 | 0 | 2 | 1 | 0 | 0 |
| 4 | 2 | off | 10 mm | ompl | servo | 50 | 50% [37, 63] | 0 | 22 | 0 | 2 | 1 | 0 | 0 |
| 4 | 2 | off | 10 mm | rrt_connect | impedance | 50 | 50% [37, 63] | 0 | 22 | 0 | 2 | 1 | 0 | 0 |
| 4 | 2 | off | 10 mm | rrt_connect | servo | 50 | 50% [37, 63] | 0 | 22 | 0 | 2 | 1 | 0 | 0 |
| 4 | 2 | D435-like | 0 mm | ompl | impedance | 50 | 38% [26, 52] | 0 | 24 | 0 | 5 | 2 | 0 | 0 |
| 4 | 2 | D435-like | 0 mm | ompl | servo | 50 | 38% [26, 52] | 0 | 24 | 0 | 5 | 2 | 0 | 0 |
| 4 | 2 | D435-like | 0 mm | rrt_connect | impedance | 50 | 38% [26, 52] | 0 | 24 | 0 | 5 | 2 | 0 | 0 |
| 4 | 2 | D435-like | 0 mm | rrt_connect | servo | 50 | 38% [26, 52] | 0 | 24 | 0 | 5 | 2 | 0 | 0 |
| 4 | 2 | D435-like | 5 mm | ompl | impedance | 50 | 40% [28, 54] | 0 | 24 | 0 | 3 | 2 | 1 | 0 |
| 4 | 2 | D435-like | 5 mm | ompl | servo | 50 | 40% [28, 54] | 0 | 24 | 0 | 3 | 2 | 1 | 0 |
| 4 | 2 | D435-like | 5 mm | rrt_connect | impedance | 50 | 40% [28, 54] | 0 | 24 | 0 | 3 | 2 | 1 | 0 |
| 4 | 2 | D435-like | 5 mm | rrt_connect | servo | 50 | 40% [28, 54] | 0 | 24 | 0 | 3 | 2 | 1 | 0 |
| 4 | 2 | D435-like | 10 mm | ompl | impedance | 50 | 36% [24, 50] | 0 | 24 | 0 | 5 | 2 | 1 | 0 |
| 4 | 2 | D435-like | 10 mm | ompl | servo | 50 | 36% [24, 50] | 0 | 24 | 0 | 5 | 2 | 1 | 0 |
| 4 | 2 | D435-like | 10 mm | rrt_connect | impedance | 50 | 36% [24, 50] | 0 | 24 | 0 | 5 | 2 | 1 | 0 |
| 4 | 2 | D435-like | 10 mm | rrt_connect | servo | 50 | 36% [24, 50] | 0 | 24 | 0 | 5 | 2 | 1 | 0 |
| 4 | 3 | off | 0 mm | ompl | impedance | 50 | 84% [71, 92] | 0 | 2 | 0 | 5 | 1 | 0 | 0 |
| 4 | 3 | off | 0 mm | ompl | servo | 50 | 84% [71, 92] | 0 | 2 | 0 | 5 | 1 | 0 | 0 |
| 4 | 3 | off | 0 mm | rrt_connect | impedance | 50 | 84% [71, 92] | 0 | 2 | 0 | 5 | 1 | 0 | 0 |
| 4 | 3 | off | 0 mm | rrt_connect | servo | 50 | 84% [71, 92] | 0 | 2 | 0 | 5 | 1 | 0 | 0 |
| 4 | 3 | off | 5 mm | ompl | impedance | 50 | 82% [69, 90] | 0 | 2 | 0 | 6 | 1 | 0 | 0 |
| 4 | 3 | off | 5 mm | ompl | servo | 50 | 80% [67, 89] | 0 | 2 | 0 | 6 | 1 | 1 | 0 |
| 4 | 3 | off | 5 mm | rrt_connect | impedance | 50 | 82% [69, 90] | 0 | 2 | 0 | 6 | 1 | 0 | 0 |
| 4 | 3 | off | 5 mm | rrt_connect | servo | 50 | 80% [67, 89] | 0 | 2 | 0 | 6 | 1 | 1 | 0 |
| 4 | 3 | off | 10 mm | ompl | impedance | 50 | 80% [67, 89] | 0 | 2 | 0 | 6 | 1 | 1 | 0 |
| 4 | 3 | off | 10 mm | ompl | servo | 50 | 80% [67, 89] | 0 | 2 | 0 | 6 | 1 | 1 | 0 |
| 4 | 3 | off | 10 mm | rrt_connect | impedance | 50 | 80% [67, 89] | 0 | 2 | 0 | 6 | 1 | 1 | 0 |
| 4 | 3 | off | 10 mm | rrt_connect | servo | 50 | 80% [67, 89] | 0 | 2 | 0 | 6 | 1 | 1 | 0 |
| 4 | 3 | D435-like | 0 mm | ompl | impedance | 50 | 76% [63, 86] | 0 | 6 | 0 | 6 | 0 | 0 | 0 |
| 4 | 3 | D435-like | 0 mm | ompl | servo | 50 | 76% [63, 86] | 0 | 6 | 0 | 6 | 0 | 0 | 0 |
| 4 | 3 | D435-like | 0 mm | rrt_connect | impedance | 50 | 76% [63, 86] | 0 | 6 | 0 | 6 | 0 | 0 | 0 |
| 4 | 3 | D435-like | 0 mm | rrt_connect | servo | 50 | 76% [63, 86] | 0 | 6 | 0 | 6 | 0 | 0 | 0 |
| 4 | 3 | D435-like | 5 mm | ompl | impedance | 50 | 78% [65, 87] | 0 | 6 | 0 | 5 | 0 | 0 | 0 |
| 4 | 3 | D435-like | 5 mm | ompl | servo | 50 | 78% [65, 87] | 0 | 6 | 0 | 5 | 0 | 0 | 0 |
| 4 | 3 | D435-like | 5 mm | rrt_connect | impedance | 50 | 78% [65, 87] | 0 | 6 | 0 | 5 | 0 | 0 | 0 |
| 4 | 3 | D435-like | 5 mm | rrt_connect | servo | 50 | 78% [65, 87] | 0 | 6 | 0 | 5 | 0 | 0 | 0 |
| 4 | 3 | D435-like | 10 mm | ompl | impedance | 50 | 78% [65, 87] | 0 | 6 | 0 | 4 | 0 | 1 | 0 |
| 4 | 3 | D435-like | 10 mm | ompl | servo | 50 | 78% [65, 87] | 0 | 6 | 0 | 4 | 0 | 1 | 0 |
| 4 | 3 | D435-like | 10 mm | rrt_connect | impedance | 50 | 78% [65, 87] | 0 | 6 | 0 | 4 | 0 | 1 | 0 |
| 4 | 3 | D435-like | 10 mm | rrt_connect | servo | 50 | 78% [65, 87] | 0 | 6 | 0 | 4 | 0 | 1 | 0 |
| 8 | 1 | off | 0 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | off | 0 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | off | 0 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | off | 0 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | off | 5 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | off | 5 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | off | 5 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | off | 5 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | off | 10 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | off | 10 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | off | 10 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | off | 10 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | D435-like | 0 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | D435-like | 0 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | D435-like | 0 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | D435-like | 0 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | D435-like | 5 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | D435-like | 5 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | D435-like | 5 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | D435-like | 5 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | D435-like | 10 mm | ompl | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | D435-like | 10 mm | ompl | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | D435-like | 10 mm | rrt_connect | impedance | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 1 | D435-like | 10 mm | rrt_connect | servo | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0 |
| 8 | 2 | off | 0 mm | ompl | impedance | 50 | 60% [46, 72] | 0 | 10 | 1 | 8 | 1 | 0 | 0 |
| 8 | 2 | off | 0 mm | ompl | servo | 50 | 60% [46, 72] | 0 | 10 | 1 | 8 | 1 | 0 | 0 |
| 8 | 2 | off | 0 mm | rrt_connect | impedance | 50 | 60% [46, 72] | 0 | 10 | 1 | 8 | 1 | 0 | 0 |
| 8 | 2 | off | 0 mm | rrt_connect | servo | 50 | 60% [46, 72] | 0 | 10 | 1 | 8 | 1 | 0 | 0 |
| 8 | 2 | off | 5 mm | ompl | impedance | 50 | 60% [46, 72] | 0 | 10 | 1 | 8 | 1 | 0 | 0 |
| 8 | 2 | off | 5 mm | ompl | servo | 50 | 60% [46, 72] | 0 | 10 | 1 | 8 | 1 | 0 | 0 |
| 8 | 2 | off | 5 mm | rrt_connect | impedance | 50 | 60% [46, 72] | 0 | 10 | 1 | 8 | 1 | 0 | 0 |
| 8 | 2 | off | 5 mm | rrt_connect | servo | 50 | 60% [46, 72] | 0 | 10 | 1 | 8 | 1 | 0 | 0 |
| 8 | 2 | off | 10 mm | ompl | impedance | 50 | 60% [46, 72] | 0 | 10 | 2 | 7 | 1 | 0 | 0 |
| 8 | 2 | off | 10 mm | ompl | servo | 50 | 60% [46, 72] | 0 | 10 | 2 | 7 | 1 | 0 | 0 |
| 8 | 2 | off | 10 mm | rrt_connect | impedance | 50 | 60% [46, 72] | 0 | 10 | 2 | 7 | 1 | 0 | 0 |
| 8 | 2 | off | 10 mm | rrt_connect | servo | 50 | 60% [46, 72] | 0 | 10 | 2 | 7 | 1 | 0 | 0 |
| 8 | 2 | D435-like | 0 mm | ompl | impedance | 50 | 48% [35, 61] | 0 | 17 | 1 | 7 | 1 | 0 | 0 |
| 8 | 2 | D435-like | 0 mm | ompl | servo | 50 | 48% [35, 61] | 0 | 17 | 1 | 7 | 1 | 0 | 0 |
| 8 | 2 | D435-like | 0 mm | rrt_connect | impedance | 50 | 48% [35, 61] | 0 | 17 | 1 | 7 | 1 | 0 | 0 |
| 8 | 2 | D435-like | 0 mm | rrt_connect | servo | 50 | 48% [35, 61] | 0 | 17 | 1 | 7 | 1 | 0 | 0 |
| 8 | 2 | D435-like | 5 mm | ompl | impedance | 50 | 48% [35, 61] | 0 | 17 | 1 | 7 | 1 | 0 | 0 |
| 8 | 2 | D435-like | 5 mm | ompl | servo | 50 | 48% [35, 61] | 0 | 17 | 1 | 7 | 1 | 0 | 0 |
| 8 | 2 | D435-like | 5 mm | rrt_connect | impedance | 50 | 48% [35, 61] | 0 | 17 | 1 | 7 | 1 | 0 | 0 |
| 8 | 2 | D435-like | 5 mm | rrt_connect | servo | 50 | 48% [35, 61] | 0 | 17 | 1 | 7 | 1 | 0 | 0 |
| 8 | 2 | D435-like | 10 mm | ompl | impedance | 50 | 44% [31, 58] | 0 | 17 | 1 | 9 | 1 | 0 | 0 |
| 8 | 2 | D435-like | 10 mm | ompl | servo | 50 | 44% [31, 58] | 0 | 17 | 1 | 9 | 1 | 0 | 0 |
| 8 | 2 | D435-like | 10 mm | rrt_connect | impedance | 50 | 44% [31, 58] | 0 | 17 | 1 | 9 | 1 | 0 | 0 |
| 8 | 2 | D435-like | 10 mm | rrt_connect | servo | 50 | 44% [31, 58] | 0 | 17 | 1 | 9 | 1 | 0 | 0 |
| 8 | 3 | off | 0 mm | ompl | impedance | 50 | 94% [84, 98] | 0 | 0 | 1 | 1 | 1 | 0 | 0 |
| 8 | 3 | off | 0 mm | ompl | servo | 50 | 94% [84, 98] | 0 | 0 | 1 | 1 | 1 | 0 | 0 |
| 8 | 3 | off | 0 mm | rrt_connect | impedance | 50 | 94% [84, 98] | 0 | 0 | 1 | 1 | 1 | 0 | 0 |
| 8 | 3 | off | 0 mm | rrt_connect | servo | 50 | 94% [84, 98] | 0 | 0 | 1 | 1 | 1 | 0 | 0 |
| 8 | 3 | off | 5 mm | ompl | impedance | 50 | 94% [84, 98] | 0 | 0 | 1 | 1 | 1 | 0 | 0 |
| 8 | 3 | off | 5 mm | ompl | servo | 50 | 94% [84, 98] | 0 | 0 | 1 | 1 | 1 | 0 | 0 |
| 8 | 3 | off | 5 mm | rrt_connect | impedance | 50 | 94% [84, 98] | 0 | 0 | 1 | 1 | 1 | 0 | 0 |
| 8 | 3 | off | 5 mm | rrt_connect | servo | 50 | 94% [84, 98] | 0 | 0 | 1 | 1 | 1 | 0 | 0 |
| 8 | 3 | off | 10 mm | ompl | impedance | 50 | 94% [84, 98] | 0 | 0 | 1 | 1 | 1 | 0 | 0 |
| 8 | 3 | off | 10 mm | ompl | servo | 50 | 92% [81, 97] | 0 | 0 | 1 | 1 | 2 | 0 | 0 |
| 8 | 3 | off | 10 mm | rrt_connect | impedance | 50 | 94% [84, 98] | 0 | 0 | 1 | 1 | 1 | 0 | 0 |
| 8 | 3 | off | 10 mm | rrt_connect | servo | 50 | 92% [81, 97] | 0 | 0 | 1 | 1 | 2 | 0 | 0 |
| 8 | 3 | D435-like | 0 mm | ompl | impedance | 50 | 82% [69, 90] | 0 | 2 | 0 | 4 | 2 | 1 | 0 |
| 8 | 3 | D435-like | 0 mm | ompl | servo | 50 | 84% [71, 92] | 0 | 2 | 0 | 4 | 2 | 0 | 0 |
| 8 | 3 | D435-like | 0 mm | rrt_connect | impedance | 50 | 82% [69, 90] | 0 | 2 | 0 | 4 | 2 | 1 | 0 |
| 8 | 3 | D435-like | 0 mm | rrt_connect | servo | 50 | 84% [71, 92] | 0 | 2 | 0 | 4 | 2 | 0 | 0 |
| 8 | 3 | D435-like | 5 mm | ompl | impedance | 50 | 82% [69, 90] | 0 | 2 | 0 | 4 | 2 | 1 | 0 |
| 8 | 3 | D435-like | 5 mm | ompl | servo | 50 | 84% [71, 92] | 0 | 2 | 0 | 4 | 2 | 0 | 0 |
| 8 | 3 | D435-like | 5 mm | rrt_connect | impedance | 50 | 82% [69, 90] | 0 | 2 | 0 | 4 | 2 | 1 | 0 |
| 8 | 3 | D435-like | 5 mm | rrt_connect | servo | 50 | 84% [71, 92] | 0 | 2 | 0 | 4 | 2 | 0 | 0 |
| 8 | 3 | D435-like | 10 mm | ompl | impedance | 50 | 82% [69, 90] | 0 | 2 | 0 | 5 | 2 | 0 | 0 |
| 8 | 3 | D435-like | 10 mm | ompl | servo | 50 | 80% [67, 89] | 0 | 2 | 0 | 5 | 2 | 1 | 0 |
| 8 | 3 | D435-like | 10 mm | rrt_connect | impedance | 50 | 82% [69, 90] | 0 | 2 | 0 | 5 | 2 | 0 | 0 |
| 8 | 3 | D435-like | 10 mm | rrt_connect | servo | 50 | 80% [67, 89] | 0 | 2 | 0 | 5 | 2 | 1 | 0 |
