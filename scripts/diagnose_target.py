"""Why does a requested object get no grasp? The object itself, or its neighbours?

For each run_target.py scene (ground-truth segmentation), names the first grasp
filter that leaves the requested object without a candidate, then parks every
other object, without moving the requested one, and looks again. Prints counts
and writes results/target_diagnosis.csv.

    python scripts/diagnose_target.py
"""

import csv
import os
import sys
from collections import Counter
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from ik_grasp_sim import grasp as G  # noqa: E402
from ik_grasp_sim.camera import Cameras, DepthNoise, backproject
from ik_grasp_sim.perception import Cloud, perceive
from ik_grasp_sim.pick import _cluster_object, _park
from ik_grasp_sim.scene import CAMERAS, make_scene

def look(sc, seed):
    rng = np.random.default_rng(seed + 1_000_003)
    cams = Cameras(sc); noise = DepthNoise(enabled=True)
    parts = [backproject(cams.capture(c.name, noise, rng), stride=2) for c in CAMERAS[:3]]
    cams.close()
    raw = Cloud(*[np.concatenate([p[i] for p in parts]) for i in range(3)])
    return perceive(raw, rng, segmenter="oracle"), rng

def funnel(sc, perc, rng, goal):
    """The first filter that leaves the goal without a candidate ("ok" if it has grasps)."""
    cl = [c for c in perc.clusters if _cluster_object(sc, c.label) == goal]
    if not cl: return "not seen"
    cl = cl[0]
    full = perc.full.points; tree = cKDTree(full); plane = perc.plane
    pairs = G._antipodal_pairs(cl, cKDTree(cl.points), rng, 200)
    if not pairs: return "no antipodal pair"
    n_table = n_close = n_coll = 0
    for p1, p2, y, _ in pairs:
        mid = 0.5 * (p1 + p2); down = np.array([0, 0, -1.0]); a0 = down - (down @ y) * y
        if np.linalg.norm(a0) < 0.3: continue
        a0 /= np.linalg.norm(a0)
        near = full[tree.query_ball_point(mid, G.COLLISION_RADIUS)]
        for tilt in (0, 20, -20, 40, -40, 60, -60):
            z = G._rot_about(y, np.deg2rad(tilt)) @ a0
            if z[2] > -0.3: continue
            rot = np.column_stack([np.cross(y, z), y, z])
            for depth in (0.0, 0.01):
                c = mid + depth * z
                if G.hand_min_height(c, rot, plane) < 0.004: continue
                n_table += 1
                loc = (cl.points - c) @ rot
                m = (np.abs(loc[:, 0]) < G.PAD_HALF[0]) & (np.abs(loc[:, 1]) < G.FINGER_MAX) & (np.abs(loc[:, 2]) < G.PAD_HALF[2])
                if m.sum() < G.CLOSING_MIN_POINTS: continue
                n_close += 1
                if G.hand_collides((near - c) @ rot): continue
                return "ok"
    if not n_table: return "hand would hit table"
    if not n_close: return "too few points between pads"
    return "hand collides with cloud"

rows = []
for n in (4, 8):
    for seed in range(7000, 7050):
        sc = make_scene(n, seed, layout="pile", object_set="ycb")
        goal = int(np.random.default_rng(seed + 555).integers(len(sc.objects)))
        perc, rng = look(sc, seed)
        pile = funnel(sc, perc, rng, goal)
        for i in range(len(sc.objects)):
            if i != goal: _park(sc, i)
        perc, rng = look(sc, seed)
        alone = funnel(sc, perc, rng, goal)
        rows.append((n, seed, sc.objects[goal].name, pile, alone))
    r = [x for x in rows if x[0] == n]
    print(f"--- {n} objects")
    print("in pile:", Counter(x[3] for x in r).most_common())
    bad = [x for x in r if x[3] != "ok"]
    print("failed in pile, same pose alone:", Counter((x[3], x[4]) for x in bad).most_common())
    print("fixed by removing neighbours, by object:", Counter(x[2] for x in bad if x[4] == "ok").most_common())
    print("still failing alone, by object:", Counter(x[2] for x in bad if x[4] != "ok").most_common())
with open("results/target_diagnosis.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(["objects", "seed", "goal", "in_pile", "alone_same_pose"]); w.writerows(rows)
