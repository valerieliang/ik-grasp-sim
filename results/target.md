# Pick this object

900 trials from `results/target.csv`. Seeds are paired across cells.

## Success by condition

`any` is the grid's task (any object counts). `this` asks for one object; success needs that object. Wilson 95% intervals; failure columns count trials.

| objects | segmenter | task | query sigma | grasp radius | n | success | wrong_object | perception_miss | no_grasp | no_ik | planning_failure | collision | slip | drop | goal segmented | nearest cluster is goal |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 4 | convex | any | - | - | 50 | 70% [56, 81] | 0 | 0 | 7 | 0 | 7 | 1 | 0 | 0 | - | - |
| 4 | euclidean | any | - | - | 50 | 82% [69, 90] | 0 | 0 | 7 | 0 | 0 | 1 | 1 | 0 | - | - |
| 4 | convex | this | 10 mm | 40 mm | 50 | 26% [16, 40] | 0 | 0 | 31 | 0 | 5 | 1 | 0 | 0 | 43/50 | 46/50 |
| 4 | euclidean | this | 10 mm | 40 mm | 50 | 32% [21, 46] | 3 | 0 | 28 | 1 | 1 | 1 | 0 | 0 | 16/50 | 23/50 |
| 4 | oracle | this | 10 mm | 40 mm | 50 | 34% [22, 48] | 1 | 0 | 26 | 0 | 4 | 1 | 1 | 0 | 50/50 | 46/50 |
| 4 | convex | this | 30 mm | 40 mm | 50 | 14% [7, 26] | 1 | 0 | 36 | 0 | 5 | 1 | 0 | 0 | 43/50 | 36/50 |
| 4 | convex | this | 10 mm | none | 50 | 30% [19, 44] | 0 | 0 | 29 | 0 | 5 | 1 | 0 | 0 | 43/50 | 46/50 |
| 4 | euclidean | this | 10 mm | none | 50 | 32% [21, 46] | 19 | 0 | 13 | 0 | 0 | 1 | 1 | 0 | 16/50 | 23/50 |
| 4 | oracle | this | 10 mm | none | 50 | 34% [22, 48] | 2 | 0 | 25 | 0 | 4 | 1 | 1 | 0 | 50/50 | 46/50 |
| 8 | convex | any | - | - | 50 | 80% [67, 89] | 0 | 0 | 3 | 3 | 2 | 1 | 1 | 0 | - | - |
| 8 | euclidean | any | - | - | 50 | 80% [67, 89] | 0 | 0 | 4 | 2 | 0 | 2 | 2 | 0 | - | - |
| 8 | convex | this | 10 mm | 40 mm | 50 | 16% [8, 29] | 2 | 0 | 38 | 0 | 1 | 0 | 1 | 0 | 40/50 | 37/50 |
| 8 | euclidean | this | 10 mm | 40 mm | 50 | 16% [8, 29] | 3 | 0 | 35 | 0 | 0 | 0 | 3 | 1 | 11/50 | 16/50 |
| 8 | oracle | this | 10 mm | 40 mm | 50 | 16% [8, 29] | 3 | 0 | 35 | 1 | 2 | 0 | 1 | 0 | 50/50 | 38/50 |
| 8 | convex | this | 30 mm | 40 mm | 50 | 6% [2, 16] | 3 | 0 | 39 | 1 | 3 | 0 | 1 | 0 | 40/50 | 28/50 |
| 8 | convex | this | 10 mm | none | 50 | 16% [8, 29] | 3 | 0 | 36 | 0 | 2 | 0 | 1 | 0 | 40/50 | 37/50 |
| 8 | euclidean | this | 10 mm | none | 50 | 12% [6, 24] | 22 | 0 | 13 | 3 | 0 | 1 | 4 | 1 | 11/50 | 16/50 |
| 8 | oracle | this | 10 mm | none | 50 | 16% [8, 29] | 5 | 0 | 33 | 0 | 3 | 0 | 1 | 0 | 50/50 | 38/50 |
