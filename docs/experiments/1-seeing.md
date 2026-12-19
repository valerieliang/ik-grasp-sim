# 1. Seeing: why one camera is not enough

[README](../../README.md) · [all experiments](README.md)


| One camera | Three cameras |
|---|---|
| ![one camera: no grasp](../media/single_view_no_grasp.gif) | ![three cameras: pick](../media/clutter_success.gif) |
| Same scene, one camera: the back faces are never seen, so the sampler finds no opposing contacts (`no_grasp`). | Three cameras: the cloud covers both sides and the pick succeeds. |

| Flat box, two cameras | Flat box, three cameras |
|---|---|
| ![flat box, 2 cameras](../media/flat_box_2_cameras.gif) | ![flat box, 3 cameras](../media/flat_box_3_cameras.gif) |
| No antipodal pair is visible. | The third view finds the far side. |

In the 600-trial baseline, single objects succeed 86% of the time with two
views and 96% with three; one view succeeds once in 200 trials. Depth noise
costs about 8 points, all through `no_grasp`, because noisy normals push
contacts out of the friction cone. Execution never failed once a plan
existed. Tables: [docs/RESULTS.md](../RESULTS.md).
