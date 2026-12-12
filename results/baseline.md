# Milestone 1 baseline: open-loop picks, joint position servo

600 trials from `results/baseline.csv`. Seeds are paired across cells.

## Success by condition

Success rate with 95% Wilson interval. Failure columns count trials.

| objects from | layout | segmenter | objects | cameras | depth noise | pose noise | n | success | perception_miss | no_grasp | no_ik | collision | slip | drop | median s/trial |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| primitive | spread | euclidean | 1 | 1 | off | 0 mm | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0.6 |
| primitive | spread | euclidean | 1 | 1 | D435-like | 0 mm | 50 | 2% [0, 10] | 0 | 49 | 0 | 0 | 0 | 0 | 0.6 |
| primitive | spread | euclidean | 1 | 2 | off | 0 mm | 50 | 90% [79, 96] | 0 | 5 | 0 | 0 | 0 | 0 | 1.3 |
| primitive | spread | euclidean | 1 | 2 | D435-like | 0 mm | 50 | 82% [69, 90] | 0 | 9 | 0 | 0 | 0 | 0 | 1.1 |
| primitive | spread | euclidean | 1 | 3 | off | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 2.2 |
| primitive | spread | euclidean | 1 | 3 | D435-like | 0 mm | 50 | 92% [81, 97] | 0 | 3 | 1 | 0 | 0 | 0 | 2.0 |
| primitive | spread | euclidean | 4 | 1 | off | 0 mm | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0.6 |
| primitive | spread | euclidean | 4 | 1 | D435-like | 0 mm | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0.7 |
| primitive | spread | euclidean | 4 | 2 | off | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 2.7 |
| primitive | spread | euclidean | 4 | 2 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 2.2 |
| primitive | spread | euclidean | 4 | 3 | off | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 6.4 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 5.1 |

## Segmentation quality

Scored with ground-truth labels on the points above the table. An object counts as correctly segmented when its best-matching segment has IoU >= 0.5. A merged segment holds >= 30% of each of two or more objects; a split object has >= 20% of its points in each of two segments.

| objects from | layout | segmenter | objects | cameras | depth noise | visible objects | correctly segmented | merged segments | split objects | mean IoU |
|---|---|---|---|---|---|---|---|---|---|---|
| primitive | spread | euclidean | 1 | 1 | off | 50 | 100% [93, 100] | 0 | 0 | 1.00 |
| primitive | spread | euclidean | 1 | 1 | D435-like | 50 | 100% [93, 100] | 0 | 0 | 1.00 |
| primitive | spread | euclidean | 1 | 2 | off | 50 | 100% [93, 100] | 0 | 0 | 1.00 |
| primitive | spread | euclidean | 1 | 2 | D435-like | 50 | 100% [93, 100] | 0 | 0 | 1.00 |
| primitive | spread | euclidean | 1 | 3 | off | 50 | 100% [93, 100] | 0 | 0 | 1.00 |
| primitive | spread | euclidean | 1 | 3 | D435-like | 50 | 100% [93, 100] | 0 | 0 | 1.00 |
| primitive | spread | euclidean | 4 | 1 | off | 200 | 100% [98, 100] | 0 | 0 | 1.00 |
| primitive | spread | euclidean | 4 | 1 | D435-like | 198 | 100% [98, 100] | 0 | 0 | 1.00 |
| primitive | spread | euclidean | 4 | 2 | off | 200 | 100% [98, 100] | 0 | 0 | 1.00 |
| primitive | spread | euclidean | 4 | 2 | D435-like | 200 | 100% [98, 100] | 0 | 0 | 1.00 |
| primitive | spread | euclidean | 4 | 3 | off | 200 | 100% [98, 100] | 0 | 0 | 1.00 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 200 | 100% [98, 100] | 0 | 0 | 1.00 |

## Single-object success by object and camera count

Pooled over depth-noise settings. Objects are attributed by ground truth.

| object | 1 cam | 2 cam | 3 cam |
|---|---|---|---|
| ball | 0% [0, 15] (n=22) | 100% [85, 100] (n=22) | 100% [85, 100] (n=22) |
| bottle | 8% [1, 35] (n=12) | 100% [76, 100] (n=12) | 100% [76, 100] (n=12) |
| can | 0% [0, 19] (n=16) | 100% [81, 100] (n=16) | 100% [81, 100] (n=16) |
| cube | 0% [0, 16] (n=20) | 90% [70, 97] (n=20) | 100% [84, 100] (n=20) |
| flat_box | 0% [0, 32] (n=8) | 25% [7, 59] (n=8) | 100% [68, 100] (n=8) |
| tall_box | 0% [0, 39] (n=6) | 67% [30, 90] (n=6) | 100% [61, 100] (n=6) |
| tuna_can | 0% [0, 19] (n=16) | 75% [51, 90] (n=16) | 75% [51, 90] (n=16) |
