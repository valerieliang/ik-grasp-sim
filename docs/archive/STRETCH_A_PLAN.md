# Stretch A: the full comparison

Status: step 1 below is done (tests pass, and the plum demos for seeds 20000 to
20009 re-record identically). Before it, the one-object check passed, see
[STRETCH_A_CHECK.md](STRETCH_A_CHECK.md).

## Question

How close does ACT, trained on demos from the classical stack, get to that stack
as the number of object types grows, and then in clutter?

The task is **pick any object**: lifting whichever object counts. The policy
needs no target input. "Pick this object" is left for later.

## Setup

Unchanged from the one-object check unless listed: 3 RGB cameras at 320x240,
joint angles and finger width, joint commands at 20 Hz, ACT with default
settings, and the grid's success rule (lifted 8 cm, held 1 s, both pads).

| Item | Choice |
|---|---|
| Objects | the 10 seen YCB objects without the marker, which the classical stack never picks (0 of 20), so it cannot demonstrate it |
| Held out | the 5 held-out YCB objects, for testing only |
| Layout | `pile` |
| Demos | successful classical trials only, seeds 20000 upwards, a separate folder per stage |
| Development scenes | seeds 7000 to 7049: choose checkpoints and settings here |
| Final scenes | seeds 8000 to 8099: run once per stage, after every choice is made |
| Baseline | the classical stack on the same seeds, with the same demo preferences |

The one-object check chose its fallback on its own test scenes. Separate final
scenes avoid that here, and 100 of them give an interval of about 20 points
instead of 23 to 25 with 50.

The policy sees RGB only and the classical stack sees depth, and every write-up
should say so. Objects also get a random colour in each scene, so the policy has
to recognise them by shape.

## Steps

Each step ends in a check. Do not go on until it passes.

### 1. Make the scripts handle more than one object

`record_demos.py`, `make_lerobot_dataset.py` and `eval_policy.py` assume one
named object. Add an object set and an object count, and record which objects
each scene held. `eval_policy.py` also writes why each rollout failed: never
touched, touched but not lifted, or lifted and not held.

**Check:** the existing tests pass, and with the plum options the scripts
reproduce the recorded demos for seeds 20000 to 20009.

### 2. One object per scene, 9 types

First run the classical stack alone on the development scenes, per object. Then
look at its grasp yaw and tilt per object, as in step 3 of the check. The fixed
closing direction suited a round plum; for long objects such as the banana the
natural direction turns with the object, so a fixed preference may make the
demos less consistent. Keep it only where it helps.

Record 50 demos per object (450 in total), train for 100,000 steps, and test.

**Check:** replay succeeds on at least 9 of 10 demos, and ACT passes the
threshold below.

**Result: passed.** The fixed closing direction was kept for the lemon and plum
only (`results/stretch_a_classical.md`, from
`scripts/check_demo_preference.py`); all 18 demo sets replayed 10 of 10. On the
development scenes ACT at 100,000 steps had 261 successes to the classical
stack's 242 (30,000 steps: 223), so it went to the final scenes:

| Final scenes, 9 objects x 100 | successes | 95% Wilson |
|---|---|---|
| ACT, 100,000 steps | 538 of 900 | 57 to 63% |
| classical stack | 499 of 900 | 52 to 59% |

- The classical stack planned a grasp in 514 scenes and succeeded in 499 of
  them; ACT succeeded in 422 of the same 514.
- In the other 386 the arm never moved. ACT succeeded in 116 of those.
- ACT is not mainly winning by retrying: 511 of its 538 successes came within
  7 s, at a median of 5.8 s.

Per object: `results/stretch_a_stage2_final.md`. Many of these scenes are much
harder for the classical stack than the upright, spread-out scenes of
milestone 2, because each object lands in a random orientation.

### 3. Four objects in a pile

The new problem is which object to pick. If similar scenes lead to different
choices in the demos, the policy gets conflicting examples.

Before recording, count how often the classical stack picks the highest object.
Add a demo-only option that tries grasps on the highest object first, then falls
back to the normal order, like `closing_yaw`.

**Check:** the preference lowers classical success on the development scenes by
no more than 5 points.

Then record 500 demos, train, and test.

**Check:** ACT passes the threshold below.

**Result: ACT does not carry over to piles.**

- **Highest first** (`scripts/check_pick_order.py`, `results/stretch_a_pick_order.md`):
  on the development scenes the classical stack picked the highest object in 20
  of 44 picks, and 27 of 44 with the option. Success went from 43 to 42 of 50, so
  the 5-point limit held. The highest object is sometimes one the hand cannot
  grasp, so the demos cannot all follow it.
- **Demos:** 500 from seeds 20000 upwards (682 trials), no closing preference,
  10 of 10 replays succeeded.
- **Training:** the same settings as step 2, 100,000 steps, final loss 0.042
  (0.038 for step 2).

| Four-object piles | development, 50 | final, 100 |
|---|---|---|
| classical stack | 42 | 81 (72 to 87%) |
| ACT, 30,000 steps | 9 | |
| ACT, 100,000 steps | 10 | 23 (16 to 32%) |

The ratio is 24% on the development scenes and 28% on the final ones, under the
30% line, so the decision above says to stop here: the final scenes were run
once, and step 4 was skipped.

What failed on the final scenes: of ACT's 77 failures, 53 never had an object
between both pads, 21 touched one without lifting it, and 3 lifted one and did
not hold it. On the same scenes the classical stack succeeded in 62 where ACT
failed and ACT in 4 where the classical stack failed. These are counts only; they
do not say why. Untested ideas: more demos, longer training, a wrist camera, or
a policy that is told which object to pick.

### 4. Held-out objects

Test the policies from steps 2 and 3, without retraining, on the held-out
objects. There is no threshold: a low number is a result. The screwdriver and
potted meat can are also hard for the classical stack, so report per object.

**Result** (final seeds 8000 to 8099, no retraining, 100 scenes each; the
decision table skipped this step, and it was run afterwards on request):

| Held-out objects, one per scene | ACT (step 2 policy) | classical |
|---|---|---|
| 043_phillips_screwdriver | 90 | 26 |
| 009_gelatin_box | 27 | 16 |
| 010_potted_meat_can | 35 | 33 |
| 012_strawberry | 91 | 95 |
| 056_tennis_ball | 94 | 92 |
| all five | 337 of 500 (63 to 71%) | 262 of 500 (48 to 57%) |

| Four-object piles of held-out objects | successes | 95% Wilson |
|---|---|---|
| ACT (step 3 policy) | 24 of 100 | 17 to 33% |
| classical stack | 75 of 100 | 66 to 82% |

- With one object per scene, ACT picks unseen objects as well as seen ones: 67%
  against 60% on the 9 seen types. Most of the gap to the classical stack is
  the screwdriver, which the classical stack's grasp sampler rarely handles
  (it found no grasp in 217 of the 500 scenes). Without the
  screwdriver, ACT has 247 of 400 and the classical stack 236 of 400.
- In piles ACT is no better on unseen objects than on seen ones (24 against 23
  of 100), and still far below the classical stack.
- Both policies were trained on the same 9 object types; the 5 held-out ones
  were never in a demo.

### 5. Write up

Add the tables to `results/` and a section to the README: ACT against the
classical stack by stage and object, with 95% Wilson intervals and failure
counts.

## Decision

The classical stack is well below 100% on several of these objects, so the
threshold is ACT's successes as a share of the classical successes on the same
development scenes.

| ACT / classical | Next |
|---|---|
| 60% or more | Run the final scenes and go on to the next step |
| 30% to 60% | Try, one at a time: twice the demos, twice the training steps, a wrist camera. Stop after about 2 more days |
| under 30% | Run the final scenes, write down what failed, and skip to step 5 |

These are judgements, set before any result. A wrist camera is a fourth view the
classical stack does not have, so a result that uses it needs that caveat.

## Cost

- Training: 100,000 steps took 3 h 3 min for the plum, on the laptop's RTX
  5070 Ti. In that check 30,000 steps did as well as 100,000, so also save and
  test a 30,000-step checkpoint.
- Time: the proposal puts stretch A at about 2 weeks part time.

## Not included

"Pick this object", 8-object piles, diffusion policy, depth as a policy input,
and any change to the milestone 5 results.
