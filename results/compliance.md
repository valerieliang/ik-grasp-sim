# Milestone 4: impedance control under grasp pose error

3200 trials from `results/compliance.csv`. Seeds are paired across cells.

## Success by condition

Success rate with 95% Wilson interval. Failure columns count trials.

| objects from | layout | segmenter | objects | cameras | depth noise | pose noise | planner | n | success | perception_miss | no_grasp | no_ik | planning_failure | collision | slip | drop | median s/trial |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| primitive | pile | convex | 8 | 3 | D435-like | 0 mm | straight | 100 | 94% [88, 97] | 0 | 2 | 0 | 0 | 4 | 0 | 0 | 3.8 |
| primitive | pile | convex | 8 | 3 | D435-like | 0 mm | straight + impedance | 100 | 93% [86, 97] | 0 | 2 | 0 | 0 | 5 | 0 | 0 | 4.2 |
| primitive | pile | convex | 8 | 3 | D435-like | 0 mm | straight + impedance + stop 20 N | 100 | 93% [86, 97] | 0 | 2 | 0 | 0 | 5 | 0 | 0 | 4.1 |
| primitive | pile | convex | 8 | 3 | D435-like | 0 mm | straight + stop 20 N | 100 | 93% [86, 97] | 0 | 2 | 0 | 0 | 5 | 0 | 0 | 3.8 |
| primitive | pile | convex | 8 | 3 | D435-like | 5 mm | straight | 100 | 93% [86, 97] | 0 | 2 | 0 | 0 | 5 | 0 | 0 | 3.7 |
| primitive | pile | convex | 8 | 3 | D435-like | 5 mm | straight + impedance | 100 | 94% [88, 97] | 0 | 2 | 0 | 0 | 4 | 0 | 0 | 4.7 |
| primitive | pile | convex | 8 | 3 | D435-like | 5 mm | straight + impedance + stop 20 N | 100 | 92% [85, 96] | 0 | 2 | 0 | 0 | 5 | 1 | 0 | 4.2 |
| primitive | pile | convex | 8 | 3 | D435-like | 5 mm | straight + stop 20 N | 100 | 93% [86, 97] | 0 | 2 | 0 | 0 | 5 | 0 | 0 | 3.7 |
| primitive | pile | convex | 8 | 3 | D435-like | 10 mm | straight | 100 | 90% [83, 94] | 0 | 2 | 0 | 0 | 7 | 1 | 0 | 4.1 |
| primitive | pile | convex | 8 | 3 | D435-like | 10 mm | straight + impedance | 100 | 92% [85, 96] | 0 | 2 | 0 | 0 | 3 | 3 | 0 | 4.4 |
| primitive | pile | convex | 8 | 3 | D435-like | 10 mm | straight + impedance + stop 20 N | 100 | 84% [76, 90] | 0 | 2 | 0 | 0 | 3 | 8 | 3 | 4.4 |
| primitive | pile | convex | 8 | 3 | D435-like | 10 mm | straight + stop 20 N | 100 | 89% [81, 94] | 0 | 2 | 0 | 0 | 3 | 6 | 0 | 4.1 |
| primitive | pile | convex | 8 | 3 | D435-like | 20 mm | straight | 100 | 70% [60, 78] | 0 | 2 | 0 | 0 | 17 | 11 | 0 | 4.2 |
| primitive | pile | convex | 8 | 3 | D435-like | 20 mm | straight + impedance | 100 | 75% [66, 82] | 0 | 2 | 0 | 0 | 7 | 16 | 0 | 4.6 |
| primitive | pile | convex | 8 | 3 | D435-like | 20 mm | straight + impedance + stop 20 N | 100 | 51% [41, 61] | 0 | 2 | 0 | 0 | 9 | 36 | 2 | 4.3 |
| primitive | pile | convex | 8 | 3 | D435-like | 20 mm | straight + stop 20 N | 100 | 51% [41, 61] | 0 | 2 | 0 | 0 | 8 | 37 | 2 | 4.1 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 0 mm | straight | 100 | 100% [96, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 7.0 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 0 mm | straight + impedance | 100 | 100% [96, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 7.8 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 0 mm | straight + impedance + stop 20 N | 100 | 100% [96, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 7.4 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 0 mm | straight + stop 20 N | 100 | 100% [96, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 6.9 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 5 mm | straight | 100 | 100% [96, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 6.7 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 5 mm | straight + impedance | 100 | 100% [96, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 7.4 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 5 mm | straight + impedance + stop 20 N | 100 | 100% [96, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 7.2 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 5 mm | straight + stop 20 N | 100 | 100% [96, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 6.9 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 10 mm | straight | 100 | 99% [95, 100] | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 6.8 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 10 mm | straight + impedance | 100 | 98% [93, 99] | 0 | 0 | 0 | 0 | 1 | 1 | 0 | 7.8 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 10 mm | straight + impedance + stop 20 N | 100 | 95% [89, 98] | 0 | 0 | 0 | 0 | 0 | 5 | 0 | 7.3 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 10 mm | straight + stop 20 N | 100 | 97% [92, 99] | 0 | 0 | 0 | 0 | 0 | 3 | 0 | 7.0 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 20 mm | straight | 100 | 74% [65, 82] | 0 | 0 | 0 | 0 | 9 | 17 | 0 | 6.6 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 20 mm | straight + impedance | 100 | 79% [70, 86] | 0 | 0 | 0 | 0 | 2 | 19 | 0 | 7.5 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 20 mm | straight + impedance + stop 20 N | 100 | 56% [46, 65] | 0 | 0 | 0 | 0 | 0 | 44 | 0 | 6.8 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 20 mm | straight + stop 20 N | 100 | 55% [45, 64] | 0 | 0 | 0 | 0 | 0 | 45 | 0 | 6.8 |

## Segmentation quality

Scored with ground-truth labels on the points above the table. An object counts as correctly segmented when its best-matching segment has IoU >= 0.5. A merged segment holds >= 30% of each of two or more objects; a split object has >= 20% of its points in each of two segments.

| objects from | layout | segmenter | objects | cameras | depth noise | visible objects | correctly segmented | merged segments | split objects | mean IoU |
|---|---|---|---|---|---|---|---|---|---|---|
| primitive | pile | convex | 8 | 3 | D435-like | 12720 | 89% [88, 89] | 208 | 672 | 0.76 |
| primitive | spread | euclidean | 4 | 3 | D435-like | 6400 | 99% [99, 99] | 48 | 0 | 0.99 |

## Contact on the approach and paired comparison

`touched` counts approaches with more than 0.5 N on the robot; the force columns are over those trials only. `stopped` counts approaches ended by the force stop. `won / lost` compares with the plain servo on the same seeds: trials this variant got right and the servo did not, and the reverse, with the exact two-sided sign test.

| layout | pose error | variant | success | touched | median peak N | 90th percentile N | stopped | won / lost | p |
|---|---|---|---|---|---|---|---|---|---|
| spread | 0 mm | servo | 100% | 0/100 | - | - | 0 | - | - |
| spread | 0 mm | servo + stop | 100% | 0/100 | - | - | 0 | 0 / 0 | 1 |
| spread | 0 mm | impedance | 100% | 0/100 | - | - | 0 | 0 / 0 | 1 |
| spread | 0 mm | impedance + stop | 100% | 0/100 | - | - | 0 | 0 / 0 | 1 |
| spread | 5 mm | servo | 100% | 0/100 | - | - | 0 | - | - |
| spread | 5 mm | servo + stop | 100% | 0/100 | - | - | 0 | 0 / 0 | 1 |
| spread | 5 mm | impedance | 100% | 2/100 | 15 | 26 | 0 | 0 / 0 | 1 |
| spread | 5 mm | impedance + stop | 100% | 2/100 | 15 | 26 | 1 | 0 / 0 | 1 |
| spread | 10 mm | servo | 99% | 9/100 | 83 | 229 | 0 | - | - |
| spread | 10 mm | servo + stop | 97% | 9/100 | 71 | 146 | 6 | 0 / 2 | 0.5 |
| spread | 10 mm | impedance | 98% | 10/100 | 66 | 159 | 0 | 1 / 2 | 1 |
| spread | 10 mm | impedance + stop | 95% | 10/100 | 66 | 159 | 6 | 1 / 5 | 0.22 |
| spread | 20 mm | servo | 74% | 50/100 | 254 | 421 | 0 | - | - |
| spread | 20 mm | servo + stop | 55% | 50/100 | 108 | 153 | 48 | 0 / 19 | 3.8e-06 |
| spread | 20 mm | impedance | 79% | 54/100 | 110 | 164 | 0 | 9 / 4 | 0.27 |
| spread | 20 mm | impedance + stop | 56% | 54/100 | 87 | 158 | 42 | 1 / 19 | 4e-05 |
| pile | 0 mm | servo | 94% | 5/100 | 146 | 297 | 0 | - | - |
| pile | 0 mm | servo + stop | 93% | 5/100 | 35 | 97 | 4 | 0 / 1 | 1 |
| pile | 0 mm | impedance | 93% | 7/100 | 47 | 96 | 0 | 0 / 1 | 1 |
| pile | 0 mm | impedance + stop | 93% | 7/100 | 36 | 75 | 5 | 0 / 1 | 1 |
| pile | 5 mm | servo | 93% | 10/100 | 62 | 187 | 0 | - | - |
| pile | 5 mm | servo + stop | 93% | 10/100 | 26 | 67 | 7 | 1 / 1 | 1 |
| pile | 5 mm | impedance | 94% | 22/100 | 21 | 91 | 0 | 1 / 0 | 1 |
| pile | 5 mm | impedance + stop | 92% | 22/100 | 21 | 60 | 9 | 1 / 2 | 1 |
| pile | 10 mm | servo | 90% | 30/100 | 72 | 331 | 0 | - | - |
| pile | 10 mm | servo + stop | 89% | 30/100 | 38 | 101 | 23 | 2 / 3 | 1 |
| pile | 10 mm | impedance | 92% | 38/100 | 40 | 74 | 0 | 4 / 2 | 0.69 |
| pile | 10 mm | impedance + stop | 84% | 38/100 | 40 | 72 | 23 | 3 / 9 | 0.15 |
| pile | 20 mm | servo | 70% | 57/100 | 156 | 347 | 0 | - | - |
| pile | 20 mm | servo + stop | 51% | 57/100 | 51 | 112 | 52 | 1 / 20 | 2.1e-05 |
| pile | 20 mm | impedance | 75% | 63/100 | 55 | 101 | 0 | 10 / 5 | 0.3 |
| pile | 20 mm | impedance + stop | 51% | 63/100 | 51 | 100 | 49 | 2 / 21 | 6.6e-05 |
