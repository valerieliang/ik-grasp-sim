# Proposal: RGB-D pick-and-place with a simulated Franka Panda

Status: milestone 1 is built and tested (see README.md). This document
proposes the full simulated project and lists the physical arm as a stretch.

## 1. Question and claim

Question: how reliably can a fully classical pipeline (depth perception,
antipodal grasp sampling, IK, sampling-based planning, impedance control)
pick household objects from clutter in simulation, where does it fail, and
how does it compare with a policy learned from its own demonstrations?

The claim the portfolio entry makes: a from-scratch, well-evaluated
sensing-to-action stack with honest success rates and a failure taxonomy.
Grasping is the scoring task; the skills shown are 3D perception, contact
reasoning, planning and compliant control.

## 2. Scope (in simulation only)

Platform: MuJoCo, Menagerie Franka Panda, 640x480 RGB-D cameras (D435-like
noise model), a table, and YCB objects. No ROS needed; an optional ROS 2
wrapper is listed under extras.

| Stage | Built from scratch | Baseline or reference |
|---|---|---|
| Segmentation | RANSAC plane, clustering, normal region growing | SAM 2 mask lifted to 3D (ablation) |
| Grasp synthesis | Antipodal sampler on the partial cloud | GPD-style closing-region scorer |
| IK | Damped least squares with active-set limits | MuJoCo/mink QP IK cross-check |
| Planning | RRT-Connect, shortcut smoothing, TOPP-RA | OMPL RRTConnect (and MoveIt 2 if wanted) |
| Control | Cartesian impedance + force-stop on contact | Position servo (milestone 1) |

## 3. Experimental design

- Objects: about 15 YCB items that fit the 8 cm hand (cans, boxes, bottles,
  fruit, tools), split into 10 seen and 5 held-out for the learned policy.
- Clutter levels: 1, 4 and 8 objects; milestone 2 adds dropped piles that
  touch and occlude.
- Factors: camera count (1, 2, 3 views), depth noise (off, D435-like),
  planner (RRT-Connect vs OMPL), controller (servo vs impedance),
  grasp-pose noise (0, 5 mm, 10 mm).
- Metric: grasp success (lifted 8 cm and held 1 s with both fingers in
  contact), reported per object and per clutter level with 95% Wilson
  intervals. At least 50 trials per cell, paired seeds across conditions.
- Failure taxonomy per trial: perception miss, no grasp, no IK, planning
  failure, collision on approach, slip, drop. Secondary metrics: planning
  time, path length, time to pick.
- Ablations that should carry a story: success vs camera count (milestone 1
  already shows 1 view fails), impedance vs servo under pose noise, RRT-Connect
  vs OMPL on planning time.

## 4. Milestones and rough time

1. Done: scene, perception, sampler, IK, open-loop picks, baseline table.
2. YCB meshes, piled clutter, normal-based region growing. About 1 week.
3. RRT-Connect, OMPL baseline, collision-checked free-space motion. About 1 week.
4. Torque control and Cartesian impedance, force-stop approach. About 1 week.
5. Full evaluation grid, failure figures, write-up. About 1 week.
6. Stretch A (simulated): demos from the classical stack, ACT or diffusion
   policy via LeRobot, same-seed comparison. About 2 weeks.

Total for the core project: about 4 weeks of part-time work from here.

## 5. Risks and mitigations

- YCB collision geometry is slow or unstable in MuJoCo: use convex
  decomposition (CoACD) and a fixed object subset.
- Clustering fails on piles: fall back to region growing, report it as a
  finding, keep the SAM 2 variant as an ablation.
- Single-view grasping stays at 0%: try symmetry completion or a wrist view;
  report the negative result if neither works.
- Impedance control is unstable at contact: lower gains, add damping, use a
  simulated force threshold before closing.

## 6. Deliverables

Repo with one command per experiment, results CSVs, the results table, a
failure-taxonomy figure, a short clip of a successful and a failed pick, and
a project page entry tagged "Manipulation" and "Perception".

## 7. Stretch B: physical arm (after the simulated project is finished)

Not part of the core scope and not needed for the portfolio claim.

- Hardware: an SO-101 leader and follower pair (open-source LeRobot arm,
  roughly a few hundred dollars assembled; verify current prices) and one
  fixed depth or RGB camera. Buy assembled, since there is no 3D printer.
- What it can do: teleoperate with the leader arm, record demos, train ACT or
  diffusion policy with LeRobot, and run it on real objects. This is the
  natural real-hardware companion to Stretch A.
- What it cannot do: the classical stack as written. The arm has position-only
  hobby servos (no impedance control or force sensing), 5 joints plus a
  gripper (top-down grasps only) and a small gripper and payload. Porting
  the pipeline would mean a new IK, a new hand model and a hand-eye
  calibration, so treat it as a separate learning-from-demonstration
  project.
- Decision point: after milestone 5, choose whether the hardware adds
  enough over the simulated comparison to justify the cost and setup time.
