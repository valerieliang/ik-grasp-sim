# 4. Touching: torque control and impedance

[README](../../README.md) · [all experiments](README.md)


From the approach onwards the hand behaves like a damped spring (100 N/m
sideways, 1000 N/m along the approach). A force stop ends the approach when
contact force passes a threshold. With a 20 mm grasp offset, success and
median peak contact force:

| layout | servo | servo + 20 N stop | impedance | impedance + 20 N stop |
|---|---|---|---|---|
| spread, 4 objects | 74%, 254 N | 55%, 108 N | 79%, 110 N | 56%, 87 N |
| pile, 8 objects | 70%, 156 N | 51%, 51 N | 75%, 55 N | 51%, 51 N |

Impedance lowers impact forces without costing success. The force stop hurts
(about 20 points): a finger landing on top of an object trips it, and closing
there grabs nothing. Forces are simulator impact spikes with no sensor noise,
so compare columns rather than reading them against a real arm.

| Grasp executed 1 cm off: slip | 2 cm off: the hand bumps the ball first |
|---|---|
| ![pose error: slip](../media/pose_error_slip.gif) | ![pose error: collision](../media/pose_error_collision.gif) |
| A can, grasped off-centre, slips out. | A ball is pushed away before the fingers close. |
