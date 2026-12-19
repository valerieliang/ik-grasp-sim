# 3. Moving: collision-checked motion planning

[README](../../README.md) · [all experiments](README.md)


The planner sees only what the cameras saw, so each link becomes spheres
checked against the fused cloud with a margin (15 mm in free space, 4 mm on
the final approach). RRT-Connect was written from scratch and compared with
OMPL's on the same checker. On the `pillars` layout (two wide blocks between
the robot and three objects):

| layout | straight | straight_checked | rrt | rrt_connect | ompl |
|---|---|---|---|---|---|
| pillars, 3 objects | 52% [39, 65] | 58% [44, 71] | 60% [46, 72] | 62% [48, 74] | 62% [48, 74] |
| pile, 8 objects | 96% [87, 99] | 84% [71, 92] | 84% [71, 92] | 84% [71, 92] | 84% [71, 92] |

- Checking turns most collisions into refusals rather than successes: behind
  the pillars `collision` falls from 24 to 2 in 50, but 17 trials end in
  `planning_failure` instead.
- The from-scratch RRT-Connect matches OMPL on success, rejected grasps and
  path length.
- In piles the checker hurts (96% to 84%): 4 mm clearance rejects approaches
  between touching objects that in fact succeed, and scenery taller than the
  30 cm camera crop is invisible to it.

OMPL has no Windows wheel, so it runs in Linux or WSL
(`pip install -r requirements.txt ompl`, then `python -I scripts/run_planning.py --trials 50`).
Full findings: [docs/DESIGN.md](../DESIGN.md#milestone-3-collision-checked-motion).
