# 6. Stretch A: a learned policy

[README](../../README.md) · [all experiments](README.md)


Can ACT (action chunking transformer, via LeRobot), trained on demos from the
classical stack, pick one object in this simulation at all? The plan, steps
and decision thresholds are in [docs/STRETCH_A_CHECK.md](../archive/STRETCH_A_CHECK.md).

**Setup.** One object (`018_plum`, dropped alone), 50 demos from successful
classical-stack trials (seeds 20000 to 20049, never overlapping the test
scenes). The policy sees the three fixed cameras as RGB at 320x240, the 7 joint
angles and the finger width, and outputs joint targets and a gripper command at
20 Hz. It gets **no depth**, so it sees less than the classical stack does.
ACT ran with default settings (ResNet-18, batch 8). Success uses the grid's
rule at any time within 12 s.

**Making the demos consistent.** A plum is round, so the sampler's grasp yaw
was close to random from demo to demo, which gives a policy similar images with
different right answers. A demo-only closing-direction preference
(`TrialConfig.closing_yaw`, off by default so the grid is unchanged) cut the
spread from 28° to 15°, with 43 of 50 demos within 10° of one direction, and
the classical stack still succeeds 50 of 50.

![grasp yaw and tilt of the 50 demos, with and without the preference](../../results/demo_grasps.png)

Other checks: replaying 10 recorded action sequences in fresh scenes (10 of 10
succeeded) and overfitting 5 demos (5 of 5).

**Result** on test seeds 7000 to 7049 ([results/policy_check.md](../../results/policy_check.md)):

| Method | Successes of 50 | 95% Wilson interval | Still held at the end |
|---|---|---|---|
| ACT, 30,000 steps | 38 | 63 to 86% | 32 |
| ACT, 100,000 steps | 37 | 60 to 84% | 31 |
| Classical stack, same seeds and closing preference | 50 | 93 to 100% | |

Both checkpoints clear the pre-set bar of 30 of 50, so the decision is to go on
to the full comparison (more objects, then clutter).

- **More training did not help.** The two checkpoints are one trial apart.
- **Failures are scene-specific.** Eight seeds fail in both runs (7013, 7020,
  7022, 7025, 7029, 7045, 7048, 7049). In the 30k run, 8 of 12 failures never
  lifted the plum (5 never touched it) and 4 lifted it 9 to 14 cm without
  holding it for a second.
- **Some successes do not last:** 6 of the 38 and 6 of the 37 dropped the plum
  again before the 12 s ended.
- **Caveats:** RGB only against the classical stack's depth; one object, one
  layout and a preferred closing direction; 50 trials leave an interval of
  about 23 points; the classical 50 of 50 uses test scenes that also informed
  the 12-grasp fallback.

Reproduce it in a separate Python 3.12 environment (LeRobot needs 3.12):

```powershell
py -3.12 -m venv .venv-learn
.venv-learn\Scripts\python -m pip install -r requirements-learn.txt
```

Scripts: `scripts/record_demos.py` (demos), `scripts/make_lerobot_dataset.py`
(dataset), `scripts/plot_demo_grasps.py` (yaw check) and
`scripts/eval_policy.py` (the table above).

## The full comparison: nine objects, then piles

The one-object check passed, so the comparison went on in two stages (plan and
pre-set thresholds in [docs/STRETCH_A_PLAN.md](../archive/STRETCH_A_PLAN.md)). Both
use the same ACT settings and the same task, picking up any object. Policies
were chosen on development scenes (seeds 7000 to 7049) and run once on fresh
final scenes (seeds 8000 to 8099). Every demo comes from a successful classical
trial. The policy sees RGB only; the classical stack sees depth.

**Nine objects, one per scene.** The seen YCB objects except the marker, which
the classical stack never picks (0 of 20) and so cannot demonstrate. Each is
dropped in a random orientation, so the scenes are harder for the classical
stack than the upright, spread-out ones of milestone 2. 450 demos (50 per
object), 100,000 steps (2 h 50 min), 100 final scenes per object
([results/stretch_a_stage2_final.md](../../results/stretch_a_stage2_final.md)):

| Object | ACT | Classical |
|---|---|---|
| 018_plum | 94 | 99 |
| 014_lemon | 91 | 97 |
| 011_banana | 86 | 48 |
| 016_pear | 84 | 71 |
| 005_tomato_soup_can | 59 | 49 |
| 061_foam_brick | 57 | 73 |
| 006_mustard_bottle | 33 | 34 |
| 008_pudding_box | 19 | 13 |
| 004_sugar_box | 15 | 15 |
| **All nine, of 900** | **538 (57 to 63%)** | **499 (52 to 59%)** |

- **The total hides who is better where.** In the 514 scenes where the
  classical stack planned a grasp it succeeded in 499 (97%), and ACT in 422
  (82%). In the other 386 the arm never moved (no grasp or no plan), and ACT
  succeeded in 116 of them.
- **ACT is not winning by retrying.** 511 of its 538 successes came within 7 s,
  at a median of 5.8 s.
- **The fixed closing direction helped only the round objects.** The plum and
  lemon keep it; for the other seven it barely narrowed the spread of the
  demos ([results/stretch_a_classical.md](../../results/stretch_a_classical.md)).

**Four objects in a pile.** Four objects drawn from the same nine and dropped
together. Which object to pick is the new problem, so the demos try the highest
segment first (`TrialConfig.prefer_highest`, demo-only, off by default). That
raised the share of picks on the highest object from 20 to 27 of 44 and cost the
classical stack one scene in 50. 500 demos (682 trials), 100,000 steps.

| Final scenes (100) | Successes | 95% Wilson interval |
|---|---|---|
| Classical stack | 81 | 72 to 87% |
| ACT, 100,000 steps | 23 | 16 to 32% |

ACT is under the pre-set line (30% of the classical stack's successes) on both
the development scenes (10 of 50 against 42) and the final ones. Of its 77
failures, 53 never had an object between both pads, 21 touched one without
lifting it, and 3 lifted one without holding it. The classical stack succeeded
in 62 scenes where ACT failed, and ACT in 4 where the classical stack failed.
These are counts, not causes: more demos, longer training, a wrist camera or a
policy told which object to pick are untested.

**Objects never in a demo.** The five held-out YCB objects, run once with no
retraining ([results/stretch_a_heldout_single.md](../../results/stretch_a_heldout_single.md),
[results/stretch_a_heldout_pile.md](../../results/stretch_a_heldout_pile.md)):

| Held-out object, alone, 100 scenes | ACT | Classical |
|---|---|---|
| 043_phillips_screwdriver | 90 | 26 |
| 009_gelatin_box | 27 | 16 |
| 010_potted_meat_can | 35 | 33 |
| 012_strawberry | 91 | 95 |
| 056_tennis_ball | 94 | 92 |
| **All five, of 500** | **337 (63 to 71%)** | **262 (48 to 57%)** |

- **One object at a time, ACT does as well on unseen objects as on seen ones**
  (67% against 60%). Most of the gap to the classical stack is the
  screwdriver; without it the totals are 247 and 236 of 400.
- **In piles of held-out objects it does no better than on seen ones:** 24 of
  100 against 75 for the classical stack.

**Caveats.** RGB against depth; the classical stack refuses a scene it cannot
plan for, while ACT always moves; both policies saw only these nine objects;
intervals are about 6 points wide at 900 trials and 15 at 100, and a policy was
trained once per stage, so a different training seed could move a result. The
nine-object result needs the first caveat most: the classical stack's 55% here
is a property of these scenes (random orientations), not of the pipeline.

```powershell
.venv-learn\Scripts\python scripts\eval_policy.py CHECKPOINT --object-set ycb_demo --n-objects 4 --prefer-highest --closing-yaw none --seeds 8000:8100 --classical
```

`scripts/check_demo_preference.py` and `scripts/check_pick_order.py` make the
two baseline tables above; `record_demos.py` takes `--object` (several names, one
folder each) or `--object-set` with `--n-objects`.
