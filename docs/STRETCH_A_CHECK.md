# Stretch A, step 1: the one-object check

Status: all 5 steps are done (`requirements-learn.txt`, 50 demos from seeds
20000 to 20049, 10 of 10 replays succeeded, 5 of 5 on the overfit check, 38 of 50
on the test scenes). The result is a pass: see step 5.

## Question

Can ACT, trained on demos from the classical stack, pick one object in this
simulation at all? A yes opens the full comparison of stretch A (see
[PROPOSAL.md](PROPOSAL.md)). A no, found now, costs a few days and not two weeks.

## Setup

| Item | Choice |
|---|---|
| Object | `018_plum`, alone, dropped (`layout="pile"`), 100% success for the classical stack |
| Demos | successful trials only: 3 cameras, depth noise on, RRT-Connect, position servo |
| Demo count | 50, then 100 if the first run falls short |
| Demo seeds | 20000 upwards, so they never overlap the test scenes |
| Test scenes | seeds 7000 to 7049, the ones the grid uses |
| Observation | the 3 fixed cameras as RGB at 320x240, 7 joint angles, finger width |
| Action | 7 commanded joint angles and the gripper command |
| Rate | 20 Hz (every 25 physics steps of 2 ms) |
| Success | the grid's rule: lifted 8 cm and held 1 s with both pads touching |

The policy gets no depth. It sees less than the classical stack does, and the
write-up should say so.

The plum keeps the random colour the scene gives it, so the policy has to find it
in any colour. The classical stack finds objects from depth and is not affected.
If the check fails, colour is one possible reason.

## Steps

Each step ends in a check. Do not go on until it passes.

### 1. Environment

A second virtualenv, `.venv-learn`, on Python 3.12 (already installed). LeRobot
needs 3.12 or newer, and keeping it apart leaves `.venv` as it is.

- `pip install "lerobot[training]" -r requirements.txt`
- Install the CUDA build of PyTorch from the PyTorch index if the default one is
  CPU-only.
- Save images as PNG (`use_videos=False`), which avoids setting up ffmpeg.

**Check:** `torch.cuda.is_available()` is true and the existing tests pass in the
new environment. If LeRobot gives trouble on Windows, move to a 3.12 venv in WSL,
after confirming that MuJoCo renders there.

### 2. Record demos

`ik_grasp_sim/demos.py` and `scripts/record_demos.py`. No change to `pick.py`
should be needed: `TrialHooks.on_plan` hands over the scene before the arm moves,
and `on_step` runs after every physics step. Under the position servo,
`data.ctrl` already holds the commanded joints and gripper.

Record into plain `.npz` files first, one per episode, with the scene seed. A
small second script turns them into a `LeRobotDataset` (`create`, `add_frame`
with a `task` string, `save_episode`, `finalize`). This keeps LeRobot out of the
simulator code.

**Check:** replay 10 recorded action sequences in fresh scenes with the same
seeds, interpolating linearly between the 20 Hz actions. At least 9 must
succeed. If they do not, the recording or the rate is wrong, and training on it
would only hide that.

### 3. Look at how consistent the demos are

A plum is round, and the sampler draws random antipodal pairs, so the gripper's
yaw is probably close to random from one demo to the next. A policy then sees
similar images with different right answers.

**Check:** plot the grasp yaw and tilt of the 50 demos. If yaw is spread widely,
add a demo-only option that prefers one closing direction, then confirm the
classical success rate on the test scenes does not drop. Use the same option for
the classical side of the comparison.

**Result** (`results/demo_grasps.png`, from `scripts/plot_demo_grasps.py`):

| | no preference | with preference |
|---|---|---|
| closing direction spread, std | 28° | 15° |
| demos within 10° of one direction | not aimed | 43 of 50 |
| demos turned the other way round | 3 | 0 |
| median tilt | 3° | 4° |
| classical stack on the 50 test seeds | 50 | 50 |

The preference (`TrialConfig.closing_yaw`, -90°, world -y) tries up to 12 grasps
within 10° of that direction, then falls back to the normal order. Without the
fallback, seed 7016 failed to plan (49 of 50). The other 7 demos used the
fallback. The evaluation on the test seeds must set the same preference.

### 4. Overfit a tiny set

Train on 5 demos and run the policy on those same 5 scenes.

`ik_grasp_sim/policy.py` runs the loop: render, ask the policy, interpolate to
2 ms steps, stop after 12 s of simulated time, then apply the success rule. It
should drive `ServoArm` directly. `Executor.move` adds min-jerk timing to each
segment, which would make the motion stop and start at 20 Hz.

**Check:** at least 4 of 5. A failure here points to a bug (normalisation, camera
order, action offset), not to too little data.

**Result:** 5 of 5, each still held at the end of the 12 s. ACT with default
settings, 20,000 steps (about 33 minutes), final L1 loss 0.028. A success is the
grid's condition held for 1 s at any time within the 12 s. The default ACT runs
100 actions (5 s) before it looks at the cameras again.

### 5. Train and test

Train ACT with its default settings (ResNet-18, batch 8), Hub upload and online
logging off. Save checkpoints and test at about 30k and 100k steps. Confirm the
flag for a local dataset with `lerobot-train --help`.

`scripts/eval_policy.py` writes `results/policy_check.csv`, one row per trial,
with 95% Wilson intervals, next to the classical stack on the same 50 seeds.

**Result** (`results/policy_check.csv`, `results/policy_check.md`): ACT with default
settings, trained on the 50 demos for 100,000 steps (3 h 3 min, final L1 loss
0.021), tested on seeds 7000 to 7049 with the same rule as step 4.

| | successes of 50 | 95% Wilson | still held at the end |
|---|---|---|---|
| ACT, 30,000 steps | 38 | 63 to 86% | 32 |
| ACT, 100,000 steps | 37 | 60 to 84% | 31 |
| classical stack, same seeds, same closing preference | 50 | 93 to 100% | |

Both checkpoints are above the 30 of 50 line, so the decision is to go on. The
two checkpoints are not distinguishable (one trial apart), so more training
did not help. The policy fails on about a quarter of the scenes: in the 30k run 8
of 12 failures never lifted the plum (5 never touched it, 3 touched without
lifting) and 4 lifted it 9 to 14 cm without holding it for a full second. Eight
seeds fail in both runs (7013, 7020, 7022, 7025, 7029, 7045, 7048, 7049), which points at scenes the policy handles badly and
not at luck. Success counts the grid's hold at any time in the 12 s, so 6 of the
38 and 6 of the 37 dropped the plum again before the end.

Caveats: the policy sees only RGB, the classical stack sees depth; the plum
stays at one object, one layout and a preferred closing direction; 50 trials
leave an interval of about 23 points; the classical 50 of 50 uses test scenes
that were also used to choose the 12-grasp fallback (see step 3).

## Decision

| Successes of 50 on the test scenes | Next |
|---|---|
| 30 or more | Go on to the full stretch A: more objects, then clutter |
| 15 to 29 | Try, one at a time: 100 demos, a wrist camera, the yaw preference. Stop after about 2 more days |
| under 15 | Stop, write down what failed, and reconsider |

These thresholds are a judgement, set in advance so the result cannot move them.
A wrist camera would be a fourth view that the classical stack does not have, so
a result that uses it needs that caveat.

## Effort

About 2 to 4 days part time, most of it in steps 1, 2 and 4. This is an estimate:
training time on the laptop's RTX 5070 Ti (12 GB) is not yet measured.

## Not in this check

Several objects, clutter, held-out objects, diffusion policy, and any change to
the milestone 5 results.
