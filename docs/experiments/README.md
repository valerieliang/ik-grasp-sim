# Experiments

[README](../../README.md)

Each page is one experiment: the setup, the table, what it means and where it
breaks. The tables behind them are in [results/](../../results), and every page
names the script that reproduces it.

| Page | Question | Headline |
|---|---|---|
| [1. Seeing](1-seeing.md) | How many cameras does a grasp sampler need? | One camera picks 0% of the time, two 43%, three 76% |
| [2. Clutter](2-clutter.md) | Does better segmentation help in piles? Can it fetch a chosen object? | It recovers 83 to 94% of objects, but pick success barely moves; a chosen object is 16 to 34% on the first try |
| [3. Moving](3-planning.md) | What does collision-checked planning buy? | Fewer collisions, not more successes; from-scratch RRT-Connect matches OMPL |
| [4. Touching](4-compliance.md) | Does impedance control help? | Median peak force halves at a 20 mm grasp error, success unchanged |
| [5. Full evaluation](5-full-evaluation.md) | Which factor matters, and how do picks fail? | 11,700 trials: cameras dominate, most failures happen before the arm moves |
| [6. Learned policy](6-learned-policy.md) | Can ACT, trained on the classical stack's demos, match it? | Yes one object at a time (538 vs 499 of 900), no in piles (23 vs 81 of 100) |

Design notes for the pipeline itself are in [../DESIGN.md](../DESIGN.md) and
detailed tables for milestones 1 and 2 in [../RESULTS.md](../RESULTS.md).
