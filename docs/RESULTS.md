# Detailed results, milestones 1 and 2

Full tables behind the README. Milestone 3 and 4 tables are in
[DESIGN.md](DESIGN.md); the milestone 5 grid is in [../results/grid.md](../results/grid.md).

## Milestone 1 results

From `scripts/run_baseline.py --trials 50`: 600 trials, about 5 minutes on 4
workers, with no crashed trials.

### Success by condition

Success rate with 95% Wilson interval. Failure columns count trials.

| objects | cameras | depth noise | pose noise | n | success | perception_miss | no_grasp | no_ik | collision | slip | drop | median s/trial |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 1 | off | 0 mm | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0.5 |
| 1 | 1 | D435-like | 0 mm | 50 | 2% [0, 10] | 0 | 49 | 0 | 0 | 0 | 0 | 0.6 |
| 1 | 2 | off | 0 mm | 50 | 90% [79, 96] | 0 | 5 | 0 | 0 | 0 | 0 | 1.2 |
| 1 | 2 | D435-like | 0 mm | 50 | 82% [69, 90] | 0 | 9 | 0 | 0 | 0 | 0 | 1.2 |
| 1 | 3 | off | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 2.2 |
| 1 | 3 | D435-like | 0 mm | 50 | 92% [81, 97] | 0 | 3 | 1 | 0 | 0 | 0 | 1.8 |
| 4 | 1 | off | 0 mm | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0.5 |
| 4 | 1 | D435-like | 0 mm | 50 | 0% [0, 7] | 0 | 50 | 0 | 0 | 0 | 0 | 0.6 |
| 4 | 2 | off | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 2.5 |
| 4 | 2 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 2.2 |
| 4 | 3 | off | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 6.1 |
| 4 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 5.0 |

### Single-object success by object and camera count

Pooled over depth-noise settings. Object counts are uneven because objects
are drawn at random per seed.

| object | 1 cam | 2 cam | 3 cam |
|---|---|---|---|
| ball | 0% [0, 15] (n=22) | 100% [85, 100] (n=22) | 100% [85, 100] (n=22) |
| bottle | 8% [1, 35] (n=12) | 100% [76, 100] (n=12) | 100% [76, 100] (n=12) |
| can | 0% [0, 19] (n=16) | 100% [81, 100] (n=16) | 100% [81, 100] (n=16) |
| cube | 0% [0, 16] (n=20) | 90% [70, 97] (n=20) | 100% [84, 100] (n=20) |
| flat_box | 0% [0, 32] (n=8) | 25% [7, 59] (n=8) | 100% [68, 100] (n=8) |
| tall_box | 0% [0, 39] (n=6) | 67% [30, 90] (n=6) | 100% [61, 100] (n=6) |
| tuna_can | 0% [0, 19] (n=16) | 75% [51, 90] (n=16) | 75% [51, 90] (n=16) |

### What the baseline shows

- **One camera fails, for the expected reason.** One success in 200
  single-view trials. Every other single-view trial ends in `no_grasp`: from
  one side the back faces are never seen, so the antipodal sampler finds no
  opposing contact. The one success (a bottle, with depth noise on) probably
  came from noisy normals forming a spurious pair, not a real grasp signal.
  Perception itself is fine with one view (no `perception_miss` at all), so
  the fix belongs in grasp synthesis (shape completion, symmetry priors) or a
  second view.
- **Two views recover most of it, and three close the gap.** Single objects
  succeed 86% of the time with two views and 96% with three (pooled over
  noise). The remaining two-view misses are on box faces and the tuna can.
- **Depth noise costs about 8 points with one object** (90 → 82% at two
  views, 100 → 92% at three), all through `no_grasp`: noisy normals push
  contacts out of the friction cone.
- **The tuna can (7 cm across) is at the hand's limit.** The sampler caps the
  width at 7 cm to leave pad clearance, so it fails 25% of the time even with
  three views. That failure is geometric, not perceptual.
- **The 4-object scenes are not harder yet, so their 100% doesn't show
  robustness to clutter.** The task is "pick any object", and with four
  candidates the planner picks the easiest one. Objects are also placed at
  least 12 mm apart, so segmentation never merges them. Milestone 2's
  touching piles are where clutter should start to hurt.
- **Execution never failed once a plan existed:** no `collision`, `slip` or
  `drop`. Two reasons: the grasp sampler already rejects any approach whose
  hand sweep touches the cloud, and the position servo tracks almost exactly
  in simulation. The controller and pose-noise ablations (milestone 4) need
  pose noise or contact-rich scenes to show any difference.

## Milestone 2 results: piles and segmentation

From `scripts/run_clutter.py --trials 50`: 400 trials, about 7 minutes on 4
workers. Spread vs pile, Euclidean vs convex segmentation, 4 vs 8 objects; 3
cameras and depth noise throughout. Seeds 1000 to 1049: the convex segmenter
was tuned on piles from seeds 0 to 11, so these are held out. Two trials hit a
scene-generation bug (8 objects that would not fit apart); after the fix they
were rerun, and both succeeded.

### Success by condition

| layout | segmenter | objects | cameras | depth noise | pose noise | n | success | perception_miss | no_grasp | no_ik | collision | slip | drop | median s/trial |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| pile | convex | 4 | 3 | D435-like | 0 mm | 50 | 98% [90, 100] | 0 | 1 | 0 | 0 | 0 | 0 | 2.4 |
| pile | convex | 8 | 3 | D435-like | 0 mm | 50 | 98% [90, 100] | 0 | 1 | 0 | 0 | 0 | 0 | 2.9 |
| pile | euclidean | 4 | 3 | D435-like | 0 mm | 50 | 92% [81, 97] | 0 | 3 | 0 | 0 | 1 | 0 | 2.0 |
| pile | euclidean | 8 | 3 | D435-like | 0 mm | 50 | 94% [84, 98] | 0 | 1 | 2 | 0 | 0 | 0 | 2.1 |
| spread | convex | 4 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 4.2 |
| spread | convex | 8 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 5.6 |
| spread | euclidean | 4 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 5.3 |
| spread | euclidean | 8 | 3 | D435-like | 0 mm | 50 | 100% [93, 100] | 0 | 0 | 0 | 0 | 0 | 0 | 7.7 |

### Segmentation quality

Scored with ground-truth labels on the points above the table. An object is
correctly segmented when its best-matching segment has IoU ≥ 0.5. A merged
segment holds ≥ 30% of each of two or more objects; a split object has ≥ 20%
of its points in each of two segments.

| layout | segmenter | objects | cameras | depth noise | visible objects | correctly segmented | merged segments | split objects | mean IoU |
|---|---|---|---|---|---|---|---|---|---|
| pile | convex | 4 | 3 | D435-like | 200 | 94% [89, 96] | 1 | 9 | 0.79 |
| pile | convex | 8 | 3 | D435-like | 399 | 86% [82, 89] | 6 | 22 | 0.76 |
| pile | euclidean | 4 | 3 | D435-like | 200 | 24% [19, 30] | 51 | 0 | 0.42 |
| pile | euclidean | 8 | 3 | D435-like | 399 | 15% [12, 19] | 59 | 1 | 0.28 |
| spread | convex | 4 | 3 | D435-like | 200 | 100% [97, 100] | 0 | 2 | 0.86 |
| spread | convex | 8 | 3 | D435-like | 400 | 99% [98, 100] | 0 | 0 | 0.86 |
| spread | euclidean | 4 | 3 | D435-like | 200 | 100% [98, 100] | 0 | 0 | 1.00 |
| spread | euclidean | 8 | 3 | D435-like | 400 | 98% [96, 99] | 7 | 0 | 0.98 |

### What milestone 2 shows so far

- **Euclidean clustering fails on piles, as expected.** Touching objects
  join into one cluster: only 15 to 24% of objects get their own segment.
- **Convex segmentation fixes most of it.** 86 to 94% of objects in piles are
  correctly segmented, and merged segments drop from 51 and 59 to 1 and 6.
  The cost is some over-splitting (9 and 22 split objects). On spread scenes
  it does no harm (99 to 100% correct).
- **Better segmentation barely changes pick success, and that is a limit of
  the task, not a win for clutter.** Piles with Euclidean clustering still
  succeed 92 to 94% of the time, against 98% with convex. The task is "pick
  any object": inside a merged blob the antipodal sampler usually still finds
  a pair on a single object, and the hand's collision check uses the whole
  cloud, so it doesn't need to know where one object ends. Merging only
  shows up as `no_grasp` when no pair in the blob is usable (3 of the 4
  Euclidean failures with 4 objects). A **"pick this object"** task would
  test segmentation properly; that is the natural next experiment.
- **Both convex failures are geometric, not perceptual:** `no_grasp` with 4/4
  and 7/8 objects correctly segmented.
- **Piles still produce almost no execution failures** (one `slip` in 400
  trials): open-loop picks off the top of a pile work as well as from a
  spread layout.
- **Known limit:** two objects whose visible faces are flush and coplanar
  (equal boxes side by side) look like one smooth surface and stay merged.

## Milestone 2 results: YCB objects

From `scripts/run_ycb.py`: 600 trials, seeds 2000 and up (clear of the
segmenter's tuning seeds), 3 cameras and D435-like noise throughout. Each of
the 15 objects alone for 20 scenes, plus 4-object spread scenes and 4- and
8-object piles drawn from all 15, 50 scenes per cell with the same seeds
across cells.

### Success by condition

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

### Segmentation quality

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

### Single-object success by object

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

### What the YCB runs show

- **Real shapes are harder than primitives.** Spread scenes with 4 objects
  succeed 90% of the time, against 100% for primitives, and single objects
  70% (n = 300). The failures are `no_grasp` (75 trials) and `slip` (13).
- **Failure is concentrated in thin and awkward objects.** The marker (0%),
  screwdriver (15%) and potted meat can (20%) account for most
  `no_grasp` trials; the fruit and the tennis ball are at 100%. The marker
  is 19 mm high lying down and the screwdriver 36 mm, and in the failed
  trials the sampler found zero candidates. I did not isolate which check
  rejects them; a thin object lying flat leaves little room for the fingers
  and the hand against the table, which is the likely cause.
- **Segmentation gaps carry over.** In piles, convex segmentation gets 83 to
  86% of objects right against 15 to 35% for Euclidean. Spread objects are
  95% with convex, against 98 to 100% on primitives and 100% for Euclidean:
  curved scans (the banana, the pear) sometimes get cut in two.
- **Pick success does not separate the segmenters here either.** Piles: 74%
  (convex) vs 76% (Euclidean) with 4 objects, 88% vs 86% with 8. The
  intervals overlap completely, and this is still a "pick any object" task.
  With 8 objects there is more to choose from, which is probably why that
  pile does better than the 4-object one.
- **The seen / held-out split is not difficulty-matched.** The held-out
  objects average 59% single-object success against 76% for the seen ones,
  because the potted meat can and the screwdriver landed in the held-out set.
  Any later comparison on held-out objects has to account for that.
- **Not checked:** the mass and inertia are estimates, so slips on heavier
  scans (the potted meat can had 5) may partly reflect the mass guess.
