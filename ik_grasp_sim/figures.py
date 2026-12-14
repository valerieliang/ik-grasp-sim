"""The failure-taxonomy figure: how trials failed, for each level of each factor.

Drawn with Pillow (already a dependency) as horizontal stacked bars.
"""

from collections import Counter

from PIL import Image, ImageDraw, ImageFont

from .evaluation import FACTORS, FAILURES, factor_rows

# One fixed hue per failure label, in an order checked for colour-blind
# separation between neighbours.
COLOURS = dict(zip(FAILURES, ("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2")))
NAMES = {"perception_miss": "perception miss", "no_grasp": "no grasp", "no_ik": "no IK",
         "planning_failure": "planning failure", "collision": "collision on approach",
         "slip": "slip", "drop": "drop"}
SURFACE, INK, INK_2, GRID, AXIS = "#ffffff", "#191919", "#666666", "#e7e7e7", "#c2c2c2"


def failure_shares(rows) -> list[tuple[str, list[tuple[str, int, dict]]]]:
    """[(factor, [(level, trials, {failure: share of trials})])] over the grid rows."""
    grid = [r for r in rows if r["block"] == "grid"]
    out = []
    for factor, label, levels, fmt in FACTORS:
        pool = factor_rows(grid, factor)
        bars = []
        for level in levels:
            rs = [r for r in pool if r[factor] == level]
            if rs:
                c = Counter(r["outcome"] for r in rs)
                bars.append((fmt(level), len(rs), {o: c[o] / len(rs) for o in FAILURES}))
        out.append((label, bars))
    return out


def failure_figure(rows, path: str, scale: int = 2):
    groups = failure_shares(rows)
    totals = Counter(r["outcome"] for r in rows if r["block"] == "grid")
    W, left, right = 960, 170, 70
    bar, gap, head = 18, 8, 28
    top = 104
    H = top + sum(head + len(b) * (bar + gap) for _, b in groups) + 40
    img = Image.new("RGB", (W * scale, H * scale), SURFACE)
    d = ImageDraw.Draw(img)

    def font(size):
        return ImageFont.load_default(size=size * scale)

    def text(x, y, s, size=13, fill=INK, anchor="lm"):
        d.text((x * scale, y * scale), s, font=font(size), fill=fill, anchor=anchor)

    def rect(x0, y0, x1, y1, fill, round_right=False):
        box = [x0 * scale, y0 * scale, x1 * scale, y1 * scale]
        if round_right and x1 - x0 > 4:
            d.rounded_rectangle(box, radius=4 * scale, fill=fill, corners=(False, True, True, False))
        else:
            d.rectangle(box, fill=fill)

    text(20, 24, "How picks fail", 20)
    text(20, 48, "Share of trials ending in each failure, pooled over the grid. The camera rows use every cell; "
                 "the other rows use the 2- and 3-camera cells.", 12, INK_2)

    # Legend, wrapping onto a second line.
    x, y = 20, 76
    for o in FAILURES:
        label = NAMES[o] + (" (none)" if totals[o] == 0 else "")
        w = d.textlength(label, font=font(12)) / scale
        if x + 18 + w > W - 20:
            x, y = 20, y + 20
        rect(x, y - 6, x + 12, y + 6, COLOURS[o])
        text(x + 18, y, label, 12, INK_2)
        x += 18 + w + 22

    plot_w = W - left - right
    y_end = H - 34
    for tick in range(0, 101, 20):
        tx = left + plot_w * tick / 100
        rect(tx, top, tx + 1, y_end, AXIS if tick == 0 else GRID)
        text(tx, y_end + 14, f"{tick}%", 11, INK_2, "mm")

    y = top
    for label, bars in groups:
        text(20, y + head / 2 + 2, label.capitalize(), 13)
        y += head
        for level, _, shares in bars:
            text(left - 10, y + bar / 2, level, 12, INK_2, "rm")
            x = left + 1
            present = [o for o in FAILURES if shares[o] * plot_w >= 0.5]
            for o in present:
                w = shares[o] * plot_w
                last = o == present[-1]
                # A 2 px surface gap separates neighbouring segments.
                rect(x, y, x + max(w - (0 if last else 2), 1), y + bar, COLOURS[o], round_right=last)
                x += w
            text(x + 8, y + bar / 2, f"{100 * sum(shares.values()):.0f}%", 12, INK)
            y += bar + gap
    img.save(path)
