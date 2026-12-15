"""Stretch A, step 3: how consistent are the demos' grasps?

    python -I scripts/plot_demo_grasps.py "no preference=DIR" "closing preference=DIR"

One row per demo directory: the closing direction of the hand and the tilt of
the approach, both at the moment the gripper starts to close. The default is one
row for data/demos/018_plum. Writes results/demo_grasps.png.

The closing direction is signed, because two opposite directions need wrist
angles half a turn apart. Its spread is quoted with opposite directions folded
together, so a few flipped grasps do not dominate it.
"""

import argparse
import glob
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")

SURFACE, INK, INK_2, GRID, AXIS, BAR = "#ffffff", "#191919", "#666666", "#e7e7e7", "#c2c2c2", "#257de0"


def grasp_angles(directory: str) -> tuple[np.ndarray, np.ndarray]:
    """(closing yaw from world x, tilt from straight down) of each demo, degrees."""
    paths = sorted(glob.glob(os.path.join(directory, "demo_?????.npz")))
    if not paths:
        sys.exit(f"no demos in {directory}")
    yaw, tilt = [], []
    for p in paths:
        with np.load(p) as demo:
            rot = demo["grasp_rot"]
        yaw.append(np.degrees(np.arctan2(rot[1, 1], rot[0, 1])))
        tilt.append(np.degrees(np.arccos(np.clip(-rot[2, 2], -1, 1))))
    return np.array(yaw), np.array(tilt)


def folded_std(yaw: np.ndarray) -> float:
    """Standard deviation with opposite closing directions counted as one."""
    z = np.exp(2j * np.radians(yaw))
    off = np.angle(z * np.conj(z.mean())) / 2
    return float(np.degrees(np.sqrt(np.mean(off**2))))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sets", nargs="*", help="label=directory")
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "demo_grasps.png"))
    args = ap.parse_args()
    sets = args.sets or [f"demos={os.path.join(ROOT, 'data', 'demos', '018_plum')}"]
    rows = [(label, *grasp_angles(d)) for label, d in (s.split("=", 1) for s in sets)]

    scale = 2
    W, row_h, top = 960, 190, 56
    H = top + row_h * len(rows) + 30
    img = Image.new("RGB", (W * scale, H * scale), SURFACE)
    d = ImageDraw.Draw(img)

    def text(x, y, s, size=13, fill=INK, anchor="lm"):
        d.text((x * scale, y * scale), s, font=ImageFont.load_default(size=size * scale), fill=fill, anchor=anchor)

    def rect(x0, y0, x1, y1, fill, round_top=False):
        box = [x0 * scale, y0 * scale, x1 * scale, y1 * scale]
        if round_top and y1 - y0 > 4:
            d.rounded_rectangle(box, radius=4 * scale, fill=fill, corners=(True, True, False, False))
        else:
            d.rectangle(box, fill=fill)

    def histogram(x, y, w, h, values, edges, peak, ticks, xlabel):
        counts = np.histogram(values, bins=edges)[0]
        for n in (0, peak // 2, peak):
            gy = y + h - h * n / peak
            rect(x, gy, x + w, gy + 0.5, AXIS if n == 0 else GRID)
            text(x - 8, gy, str(n), 11, INK_2, "rm")
        step = w / len(counts)
        for i, n in enumerate(counts):
            if n:
                rect(x + i * step + 1, y + h - h * n / peak, x + (i + 1) * step - 1, y + h, BAR, round_top=True)
        for t in ticks:
            text(x + w * (t - edges[0]) / (edges[-1] - edges[0]), y + h + 13, f"{t}°", 11, INK_2, "mm")
        if xlabel:
            text(x + w / 2, y + h + 30, xlabel, 12, INK_2, "mm")

    text(20, 22, "Grasp direction across the demos", 20)
    yaw_edges, tilt_edges = np.linspace(-180, 180, 37), np.linspace(0, 45, 10)
    peaks = [int(np.histogram(r[i], bins=e)[0].max())
             for i, e in ((1, yaw_edges), (2, tilt_edges)) for r in rows]
    peak = 10 * int(np.ceil(max(peaks) / 10))
    for k, (label, yaw, tilt) in enumerate(rows):
        y = top + k * row_h
        last = k == len(rows) - 1
        text(20, y + 8, f"{label}: {len(yaw)} demos, closing direction spread {folded_std(yaw):.0f}° (std), "
                        f"median tilt {np.median(tilt):.0f}°", 13)
        histogram(54, y + 32, 560, 108, yaw, yaw_edges, peak, range(-180, 181, 90),
                  "closing direction from world x" if last else "")
        histogram(680, y + 32, 250, 108, tilt, tilt_edges, peak, range(0, 46, 15),
                  "tilt from straight down" if last else "")

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    img.save(args.out)
    print(f"wrote {os.path.relpath(args.out, ROOT)}")
    for label, yaw, tilt in rows:
        print(f"{label}: closing spread {folded_std(yaw):.1f} deg, tilt median {np.median(tilt):.1f} max {tilt.max():.1f}")


if __name__ == "__main__":
    main()
