# Design notes, milestones 1 to 4

What each milestone built, and what its experiment found. The story is in the
[README](../README.md); the full grid is milestone 5 there.

## Milestone 1: what is built

| Stage | Implementation | File |
|---|---|---|
| Robot | Panda arm and hand in MJCF. Joint origins and limits from Franka's URDF; capsule and box collision geometry; 8 cm hand with a force-limited (80 N) position-controlled gripper | [robot.py](../ik_grasp_sim/robot.py) |
| Scene | Table, 7 primitive objects sized like household items (cube, tall box, flat box, can, bottle, tuna can, ball), random non-overlapping layouts, up to three 640x480 cameras (58° vertical FOV) | [scene.py](../ik_grasp_sim/scene.py) |
| Sensing | Rendered depth with a D435-like noise model: axial sigma = z² · 0.08 px / (f · 50 mm), dropout at depth edges and at random, 1 mm quantisation; back-projection to a world-frame cloud | [camera.py](../ik_grasp_sim/camera.py) |
| Perception | Multi-view fusion, workspace crop, 4 mm voxel grid, PCA normals oriented to the viewing camera, RANSAC table plane, Euclidean clustering (12 mm) | [perception.py](../ik_grasp_sim/perception.py) |
| Grasp synthesis | Antipodal pairs inside a μ = 0.5 friction cone on the partial cloud; approach tilts up to 60° from vertical; open hand and its 10 cm approach checked against the cloud and the table plane; scored on closing-region points, antipodality, verticality and centring | [grasp.py](../ik_grasp_sim/grasp.py) |
| IK | Damped least squares (λ = 0.03) with an active set for joint limits and random restarts; tries both hand yaws | [ik.py](../ik_grasp_sim/ik.py) |
| Execution | Open loop: min-jerk joint moves to pregrasp, a 10 cm straight-line approach, close, 12 cm straight lift, 1 s hold. Arm links are checked against the table only | [pick.py](../ik_grasp_sim/pick.py) |
| Evaluation | Paired seeds across conditions, success with 95% Wilson intervals, one failure label per trial | [experiment.py](../ik_grasp_sim/experiment.py) |

Two simplifications, both planned for later milestones:

- Primitive objects in milestone 1 (milestone 2 added YCB meshes), and a
  hand-built Panda model instead of the MuJoCo Menagerie one.
- No collision-aware motion planning. Arm links can hit objects on the way
  in; those trials are labelled `collision` (milestone 3).

**Success** means an object rose at least 8 cm and was still between both
pads after a 1 s hold. **Failure labels**: `perception_miss` (no cluster),
`no_grasp` (no collision-free antipodal grasp), `no_ik` (no IK solution for
pregrasp, approach and lift among the top 25 grasps), `collision` (unplanned
contact, or the target pushed more than 1.5 cm before closing, then failure),
`slip` (never secured, or lost while lifting) and `drop` (lost during the hold).

## Milestone 2: piles, segmentation and YCB objects

| Part | Implementation | File |
|---|---|---|
| Piled clutter | `layout="pile"`: objects dropped one at a time onto a growing heap in random orientations, so they touch, lean on and hide each other. Velocity damping while the pile forms stands in for dropping into a bin, and is removed before the robot acts. The scene waits until nothing is moving before the cameras capture it | [scene.py](../ik_grasp_sim/scene.py) |
| Convex segmentation | `segmenter="convex"`: region growing over adjacent 4 mm voxels, joining points where the surface is smooth (normals within 8°) or bends outward, and cutting where it bends inward, the crease where objects touch. Includes LCCP's sanity check for steps that run along a crease | [perception.py](../ik_grasp_sim/perception.py) |
| Segmentation metrics | Per trial, scored with ground-truth labels: objects correctly segmented (IoU ≥ 0.5), merged segments, split objects, mean IoU | [perception.py](../ik_grasp_sim/perception.py) |
| Physics | Round objects get 3 mm rolling resistance, so a can on its side doesn't roll off the table. Rerunning the milestone 1 baseline afterwards changed none of its 600 outcomes | [scene.py](../ik_grasp_sim/scene.py) |

| YCB objects | 15 scanned objects from the [YCB set](https://ycb-benchmarks.s3.amazonaws.com/index.html) (`google_16k` meshes, 109 MB of downloads). The cameras see the real scan; collisions use up to 16 convex pieces per object from [CoACD](https://github.com/SarahWeiii/CoACD). Mass is estimated (400 kg/m³ of hull volume, clamped to 0.05 to 0.5 kg) because the scans carry none, and the centre of mass is taken from the mesh. Objects start in their stable resting poses on the table. Ten objects are "seen" and five are held out for the learned-policy comparison | [prepare_ycb.py](../scripts/prepare_ycb.py), [scene.py](../ik_grasp_sim/scene.py) |

The YCB data is not in the repository (`data/` is gitignored). Rebuild it with
`python -I scripts/prepare_ycb.py` (about 15 minutes, mostly convex
decomposition). Without it, the YCB tests skip and the primitive experiments
run as before.

## Milestone 3: collision-checked motion

| Part | Implementation | File |
|---|---|---|
| Collision checker | Each arm link becomes a set of spheres (capsules along their axis, boxes in cells). A configuration is free when every sphere is farther than its radius plus a margin from every point of the fused cloud. The planner sees only what the cameras saw, so the margin (15 mm in free space, 4 mm for the final approach) has to cover surfaces nobody observed. The table is checked as a plane | [planning.py](../ik_grasp_sim/planning.py) |
| RRT-Connect | Written from scratch, with random shortcut smoothing; a single-tree `rrt` is the ablation | [planning.py](../ik_grasp_sim/planning.py) |
| Collision-aware grasp choice | For each candidate grasp the straight approach and lift are checked against every object except the one being grasped. A grasp that fails is retried with up to 8 other IK postures (random seeds) before being rejected | [pick.py](../ik_grasp_sim/pick.py) |
| New outcome | `planning_failure`: IK solutions existed, but each was rejected by the collision check or had no free-space path | [pick.py](../ik_grasp_sim/pick.py) |
| `pillars` layout | Two wide blocks (14 x 14 x 28 cm, too wide for the hand) stand between the robot and 3 objects | [scene.py](../ik_grasp_sim/scene.py) |
| OMPL | OMPL's RRTConnect (2.x bindings, tested with 2.0.3) on the same checker, with the same 0.35 rad step and the same shortcut smoothing, as a reference for the from-scratch planner. There is no Windows wheel, so it runs on Linux or WSL and is skipped elsewhere | [planning.py](../ik_grasp_sim/planning.py) |

`TrialConfig.planner` picks the behaviour: `straight` (milestone 1, the default,
so earlier results are unchanged), `straight_checked` (same motion, but
grasps whose motion hits the cloud are rejected), `rrt`, `rrt_connect` and
`ompl`. Results are in [results/planning.md](../results/planning.md). To reproduce
them, including OMPL, run this in Linux or WSL:

```bash
pip install -r requirements.txt ompl
python -I scripts/run_planning.py --trials 50
```

Without OMPL the script runs the other four planners. Planning stops on a time
limit and OMPL draws its own random numbers, so results can differ by a few
trials between runs and platforms.

### What the experiment found (50 paired trials per cell)

| layout | straight | straight_checked | rrt | rrt_connect | ompl |
|---|---|---|---|---|---|
| pillars, 3 objects | 52% [39, 65] | 58% [44, 71] | 60% [46, 72] | 62% [48, 74] | 62% [48, 74] |
| pile, 8 objects | 96% [87, 99] | 84% [71, 92] | 84% [71, 92] | 84% [71, 92] | 84% [71, 92] |

- **Checking turns most collisions into refusals, not successes.** Behind the
  pillars, the straight motion collides 24 times in 50. With `rrt_connect` that
  falls to 2, but 17 trials end in `planning_failure` instead. The success gain
  is within the confidence intervals.
- **Free-space search rarely mattered.** The straight joint-space line from home
  to the pregrasp was seldom blocked, so the sampled planners add only a few
  points over the checked straight line. Most failures come from the final
  approach and the arm posture, which is why trying other IK postures helps.
- **The from-scratch RRT-Connect matches OMPL** on success, grasps rejected and
  median path length (1.66 rad in piles, 1.81 rad behind pillars).
- **In piles the checker hurts** (96% to 84%). With 4 mm clearance around fingers
  that must reach between touching objects, it rejects approaches that in fact
  succeed. The cloud is also partial, so it is conservative in some places and
  blind in others. The cameras crop at 30 cm, so scenery taller than that is
  invisible to the checker (a taller version of the pillars confirmed this: the
  checker called paths free and the arm hit the pillars).
- Planning is cheap: a median of under 0.1 s per trial.

Next steps this points to: a tuned or learned clearance per link instead of one
margin, a second look from the wrist camera, and an obstacle that actually
blocks the home-to-pregrasp motion to exercise the planners.

## Milestone 4: torque control and impedance

| Part | Implementation | File |
|---|---|---|
| Torque control | The seven arm servos become torque motors with the Franka torque limits, after the scene has settled, so both controllers start from identical scenes. Free-space motion uses a stiff joint-space computed-torque tracker | [control.py](../ik_grasp_sim/control.py) |
| Cartesian impedance | From the approach onwards the hand behaves like a damped spring: 100 N/m sideways, 1000 N/m along the approach, 10 Nm/rad in rotation, with a weak posture spring in the null space | [control.py](../ik_grasp_sim/control.py) |
| Force stop | The approach ends when the net contact force on the robot passes a threshold for 3 steps; the hand closes where it is | [pick.py](../ik_grasp_sim/pick.py) |

`TrialConfig.controller` is `servo` (the default, so earlier results are
unchanged) or `impedance`, and `TrialConfig.force_stop` is a threshold in
newtons (0 = off). The stiffness was chosen on seeds 100 to 159; stiffness that
was equal in every direction did worse there. Results are in
[results/compliance.md](../results/compliance.md):

```powershell
.venv\Scripts\python scripts\run_compliance.py --trials 100
```

### What the experiment found (100 paired trials per cell)

Success, and the median peak contact force over the approaches that touched
something, when the grasp is offset sideways by 20 mm:

| layout | servo | servo + 20 N stop | impedance | impedance + 20 N stop |
|---|---|---|---|---|
| spread, 4 objects | 74%, 254 N | 55%, 108 N | 79%, 110 N | 56%, 87 N |
| pile, 8 objects | 70%, 156 N | 51%, 51 N | 75%, 55 N | 51%, 51 N |

- **Impedance lowers impact forces without costing success.** At 20 mm its
  median peak is less than half the servo's. It succeeds a little more often
  (9 won / 4 lost spread, 10 / 5 in piles), but that difference is not
  significant (p = 0.27 and 0.30).
- **Up to 10 mm, the controller hardly matters for success**, which stays at
  90% or more for both without the force stop.
- **The force stop hurts.** At 20 mm it loses about 20 points under either
  controller (p < 0.0001). A finger that lands on top of an object trips it,
  and closing right there grabs nothing. Using it would need a reaction such as
  lifting, shifting and trying again.
- **The forces are still high** for light objects. They are impact spikes
  against stiff simulated contacts, read from the simulator without sensor
  noise, so compare them between columns rather than with a real arm. They
  cover the approach only, not the fingers snapping shut.
