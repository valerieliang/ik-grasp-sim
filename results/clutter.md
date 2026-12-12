# Milestone 2: clutter, piles and segmentation

400 trials from `results/clutter.csv`. Seeds are paired across cells.

## Success by condition

Success rate with 95% Wilson interval. Failure columns count trials.

| objects from | layout | segmenter | objects | cameras | depth noise | pose noise | n | success | perception_miss | no_grasp | no_ik | collision | slip | drop | median s/trial |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| primitive | pile | convex | 4 | 3 | D435-like | 0 mm | 50 | 98% [90, 100] | 0 | 1 | 0 | 0 | 0 | 0 | 2.4 |
| primitive | pile | convex | 8 | 3 | D435-like | 0 mm | 50 | 98% [90, 100] | 0 | 1 | 0 | 0 | 0 | 0 | 2.9 |
| primitive | pile | euclidean | 4 | 3 | D435-like | 0 mm | 50 | 92% [81, 97] | 0 | 3 | 0 | 0 | 1 | 0 | 2.0 |
| primitive | pile | euclidean | 8 | 3 | D435-like | 0 mm | 50 | 94% [84, 98] | 0 | 1 | 2 | 0 | 0 | 0 | 2.1 |
| primitive | spread | convex | 4 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 4.2 |
| primitive | spread | convex | 8 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 5.6 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 5.3 |
| primitive | spread | euclidean | 8 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 7.7 |

## Segmentation quality

Scored with ground-truth labels on the points above the table. An object counts as correctly segmented when its best-matching segment has IoU >= 0.5. A merged segment holds >= 30% of each of two or more objects; a split object has >= 20% of its points in each of two segments.

| objects from | layout | segmenter | objects | cameras | depth noise | visible objects | correctly segmented | merged segments | split objects | mean IoU |
|---|---|---|---|---|---|---|---|---|---|---|
| primitive | pile | convex | 4 | 3 | D435-like | 200 | 94% [89, 96] | 1 | 9 | 0.79 |
| primitive | pile | convex | 8 | 3 | D435-like | 399 | 86% [82, 89] | 6 | 22 | 0.76 |
| primitive | pile | euclidean | 4 | 3 | D435-like | 200 | 24% [19, 30] | 51 | 0 | 0.42 |
| primitive | pile | euclidean | 8 | 3 | D435-like | 399 | 15% [12, 19] | 59 | 1 | 0.28 |
| primitive | spread | convex | 4 | 3 | D435-like | 200 | 100% [97, 100] | 0 | 2 | 0.86 |
| primitive | spread | convex | 8 | 3 | D435-like | 400 | 99% [98, 100] | 0 | 0 | 0.86 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 200 | 100% [98, 100] | 0 | 0 | 1.00 |
| primitive | spread | euclidean | 8 | 3 | D435-like | 400 | 98% [96, 99] | 7 | 0 | 0.98 |
