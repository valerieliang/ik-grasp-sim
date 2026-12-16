# Retrieve a requested object

300 runs from `results/retrieve.csv`. Seeds are paired across cells.

## Retrieval by number of blockers the robot may move

Success is lifting the requested object, with 95% Wilson intervals. A run that moved k other objects counts from the column that allows k; one that got the object while picking a blocker counts from k + 1.

| objects | segmenter | n | move at most 0 | move at most 1 | move at most 2 | no limit | mean moved when retrieved | runs losing an object off the table |
|---|---|---|---|---|---|---|---|---|
| 4 | convex | 50 | 28% [17, 42] | 34% [22, 48] | 40% [28, 54] | 42% [29, 56] | 0.3 | 0 |
| 4 | euclidean | 50 | 34% [22, 48] | 40% [28, 54] | 46% [33, 60] | 48% [35, 61] | 0.4 | 1 |
| 4 | oracle | 50 | 36% [24, 50] | 42% [29, 56] | 46% [33, 60] | 50% [37, 63] | 0.4 | 0 |
| 8 | convex | 50 | 16% [8, 29] | 20% [11, 33] | 24% [14, 37] | 28% [17, 42] | 0.8 | 0 |
| 8 | euclidean | 50 | 20% [11, 33] | 26% [16, 40] | 28% [17, 42] | 30% [19, 44] | 0.5 | 1 |
| 8 | oracle | 50 | 18% [10, 31] | 30% [19, 44] | 38% [26, 52] | 42% [29, 56] | 0.8 | 0 |

## Why runs ended without the object

- nothing to move: 173
- no_grasp: 7
