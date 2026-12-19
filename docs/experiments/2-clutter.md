# 2. Clutter: piles, segmentation and real objects

[README](../../README.md) · [all experiments](README.md)


Objects dropped into a heap touch and hide each other, so one cluster can hold
several objects. Convex segmentation cuts where a surface bends inward, the
crease between two objects.

| Euclidean clustering | Convex segmentation |
|---|---|
| ![pile, euclidean: merged blob](../media/pile_euclidean_merged.gif) | ![pile, convex: split at creases](../media/pile_convex_split.gif) |
| Touching objects merge into one blob and no grasp is found. | The same pile, cut at inward creases: the robot picks one object. |

| 8 YCB objects in a pile | Clearing the table |
|---|---|
| ![YCB pile](../media/ycb_pile_8.gif) | ![clearing the table](../media/clear_table_3.gif) |
| Scanned YCB objects (15 meshes, convex pieces from CoACD for collisions); the robot lifts the pudding box. | Three objects picked one after another, sensing the scene again after each. |

- Euclidean clustering gets 15 to 35% of objects in piles right; convex gets
  83 to 94%, at the cost of some over-split curved objects.
- **Pick success does not separate the segmenters** (74% against 76% with 4
  YCB objects), because the task is "pick any object". Asking for one object
  is below.
- Real shapes are harder than primitives: 4-object spread scenes succeed 90%
  against 100%, and single YCB objects 70%. The marker (0%), screwdriver
  (15%) and potted meat can (20%) account for most `no_grasp` trials.

Rebuilding the YCB data (not in the repository) takes about 15 minutes:
`python -I scripts/prepare_ycb.py`. Tables: [docs/RESULTS.md](../RESULTS.md).

## Picking a chosen object

Here the robot is asked for one object, identified by a location with a 1 cm
error (a stand-in for a detector or a click). It considers only grasps on the
segment nearest that location, within 4 cm of it, and only that object counts.
If it can plan no pick for it, it may move other objects to the bin and look
again. YCB piles, 50 runs per cell, seeds and requested objects paired:

| Segmentation | 4 objects: first try | 4 objects: with clearing | 8 objects: first try | 8 objects: with clearing |
|---|---|---|---|---|
| Euclidean | 32% | 48% | 16% | 30% |
| Convex | 26% | 42% | 16% | 28% |
| Ground truth (upper bound) | 34% | 50% | 16% | 42% |

- **Segmentation is not the bottleneck.** Even ground truth gets only 34% and
  16% on the first try, and the intervals overlap.
- **Over half of the missing grasps are the object itself.** With ground-truth
  segmentation, 61 of 100 requested objects had no candidate grasp. Removing
  every other object, without moving the requested one, gave 27 of them a
  grasp; the other 34, mostly flat boxes and the marker, still had none.
- **Poor segmentation picks the wrong thing.** If any grasp on the selected
  segment is allowed, Euclidean clustering lifts the wrong object 19 and 22
  times in 50 (4 and 8 objects), convex 0 and 3 times.
- **Clearing stalls on ungraspable piles.** 173 of 180 failed runs ended with
  no pick plannable for anything left. Getting further needs a way to move what
  cannot be grasped, such as pushing, or better grasps for flat boxes.
- **Caveats:** the location is horizontal only, so a stacked object can be
  mistaken for the one below; it is re-read from the simulator on each look; a
  requested object lifted while clearing counts, though nothing recognises it.

Tables: [results/target.md](../../results/target.md) and
[results/retrieve.md](../../results/retrieve.md). Reproduce with
`scripts/run_target.py`, `scripts/run_retrieve.py` and
`scripts/diagnose_target.py` (the missing-grasp counts).
