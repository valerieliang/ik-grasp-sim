# Milestone 2: YCB objects

600 trials from `results/ycb.csv`. Seeds are paired across clutter cells.

## Success by condition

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

## Segmentation quality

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

## Single-object success by object and camera count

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
