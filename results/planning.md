# Milestone 3: collision-checked motion planning

500 trials from `results/planning.csv`. Seeds are paired across cells.

## Success by condition

Success rate with 95% Wilson interval. Failure columns count trials.

| objects from | layout | segmenter | objects | cameras | depth noise | pose noise | planner | n | success | perception_miss | no_grasp | no_ik | planning_failure | collision | slip | drop | median s/trial |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| primitive | pile | convex | 8 | 3 | D435-like | 0 mm | ompl | 50 | 84% [71, 92] | 0 | 0 | 1 | 6 | 1 | 0 | 0 | 3.7 |
| primitive | pile | convex | 8 | 3 | D435-like | 0 mm | rrt | 50 | 84% [71, 92] | 0 | 0 | 1 | 6 | 1 | 0 | 0 | 3.6 |
| primitive | pile | convex | 8 | 3 | D435-like | 0 mm | rrt_connect | 50 | 84% [71, 92] | 0 | 0 | 1 | 6 | 1 | 0 | 0 | 3.6 |
| primitive | pile | convex | 8 | 3 | D435-like | 0 mm | straight | 50 | 96% [87, 99] | 0 | 0 | 1 | 0 | 1 | 0 | 0 | 3.2 |
| primitive | pile | convex | 8 | 3 | D435-like | 0 mm | straight_checked | 50 | 84% [71, 92] | 0 | 0 | 1 | 6 | 1 | 0 | 0 | 3.8 |
| primitive | pillars | euclidean | 3 | 3 | D435-like | 0 mm | ompl | 50 | 62% [48, 74] | 0 | 0 | 0 | 17 | 2 | 0 | 0 | 7.7 |
| primitive | pillars | euclidean | 3 | 3 | D435-like | 0 mm | rrt | 50 | 60% [46, 72] | 0 | 0 | 0 | 17 | 3 | 0 | 0 | 7.9 |
| primitive | pillars | euclidean | 3 | 3 | D435-like | 0 mm | rrt_connect | 50 | 62% [48, 74] | 0 | 0 | 0 | 17 | 2 | 0 | 0 | 7.7 |
| primitive | pillars | euclidean | 3 | 3 | D435-like | 0 mm | straight | 50 | 52% [39, 65] | 0 | 0 | 0 | 0 | 24 | 0 | 0 | 6.8 |
| primitive | pillars | euclidean | 3 | 3 | D435-like | 0 mm | straight_checked | 50 | 58% [44, 71] | 0 | 0 | 0 | 20 | 1 | 0 | 0 | 8.4 |

## Segmentation quality

Scored with ground-truth labels on the points above the table. An object counts as correctly segmented when its best-matching segment has IoU >= 0.5. A merged segment holds >= 30% of each of two or more objects; a split object has >= 20% of its points in each of two segments.

| objects from | layout | segmenter | objects | cameras | depth noise | visible objects | correctly segmented | merged segments | split objects | mean IoU |
|---|---|---|---|---|---|---|---|---|---|---|
| primitive | pile | convex | 8 | 3 | D435-like | 2000 | 89% [88, 91] | 30 | 90 | 0.77 |
| primitive | pillars | euclidean | 3 | 3 | D435-like | 1250 | 99% [99, 100] | 10 | 0 | 0.99 |

## Planning cost

Medians over trials that reached the execution stage (planner other than `straight` only). `t_plan` is collision checking plus planning for the whole grasp search; checks counts configurations tested; path is the joint-space length of home to pregrasp in radians (after shortcut smoothing). Rejected grasps had IK solutions but no collision-free posture or path.

| layout | objects | planner | n | t_plan (s) | checks | path (rad) | grasps rejected per trial |
|---|---|---|---|---|---|---|---|
| pile | 8 | ompl | 43/50 | 0.03 | 70 | 1.66 | 2.92 |
| pile | 8 | rrt | 43/50 | 0.02 | 47 | 1.66 | 2.92 |
| pile | 8 | rrt_connect | 43/50 | 0.02 | 47 | 1.66 | 2.92 |
| pile | 8 | straight_checked | 43/50 | 0.02 | 46 | nan | 2.92 |
| pillars | 3 | ompl | 33/50 | 0.07 | 91 | 1.81 | 11.04 |
| pillars | 3 | rrt | 33/50 | 0.05 | 68 | 1.81 | 11.16 |
| pillars | 3 | rrt_connect | 33/50 | 0.04 | 68 | 1.81 | 11.04 |
| pillars | 3 | straight_checked | 30/50 | 0.04 | 44 | nan | 11.90 |
