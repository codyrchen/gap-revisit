"""Animated example: a normal clean, then the revisit pass going back for the
floor that was missed. Writes figures/revisit.gif.

    python make_animation.py [--seed N]

For clarity the animation runs the revisit once, after the whole home
(revisit='end'); the benchmark's default also revisits each room before
leaving it.
"""
import argparse
from dataclasses import replace

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter

from sim.config import CELL_M, Params
from sim.geometry import Space
from sim.planner import Run
from sim.world import generate

BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
INK, MUTED = "#191919", "#666666"
WALL, UNREACH, CLEANED = (0.25, 0.25, 0.25), (0.86, 0.86, 0.86), (0.80, 0.89, 0.98)

ap = argparse.ArgumentParser()
ap.add_argument("--seed", type=int, default=0)
a = ap.parse_args()

w = generate(a.seed)
final = Space(w.occ("final"), w.dock)
r = Run(w, params=replace(Params(), tau=0.05), revisit="end")

# Record the true coverage after every stroke.
snaps = []
orig = Run.stroke


def stroke(self, h, y, x, n, kind, careful=False):
    out = orig(self, h, y, x, n, kind, careful)
    snaps.append((kind, self.covered.copy(), self.pos))
    return out


Run.stroke = stroke
m = r.go()
Run.stroke = orig

main = [s for s in snaps if s[0] != "revisit"]
rev = [s for s in snaps if s[0] == "revisit"]
end_main = main[-1][1]
missed_after_main = final.cleanable & ~end_main
cm2 = lambda mask: mask.sum() * CELL_M ** 2 * 1e4

# Frames: the main clean sped up, a pause on what it missed, then every
# revisit stroke, then a pause on the result.
frames = [("main", s, 0) for s in main[:: max(1, len(main) // 36)]] + [("main", main[-1], 0)]
frames += [("missed", main[-1], 0)] * 10
frames += [("revisit", s, j + 1) for j, s in enumerate(rev)]
frames += [("done", rev[-1] if rev else main[-1], len(rev))] * 16

rev_lines = [p[:4] for p in r.path if p[4] == "revisit"]
assert len(rev_lines) == len(rev), (len(rev_lines), len(rev))
base = np.ones(w.static.shape + (3,))
base[(~final.occ) & ~final.cleanable] = UNREACH
base[final.occ] = WALL
fig, ax = plt.subplots(figsize=(6.4, 5.2), dpi=80)
fig.subplots_adjust(left=0.02, right=0.98, top=0.88, bottom=0.07)


def draw(i):
    stage, (kind, cov, pos), shown = frames[i]
    ax.clear()
    img = base.copy()
    img[final.cleanable & cov] = CLEANED
    if stage != "main":
        img[final.cleanable & ~cov] = matplotlib.colors.to_rgb(ORANGE)
    ax.imshow(img, interpolation="nearest")
    for y0, x0, y1, x1 in rev_lines[:shown]:
        ax.plot([x0, x1], [y0, y1], color=BLUE, lw=2, solid_capstyle="round")
    ax.plot(pos[1], pos[0], "o", color=INK, ms=6)
    ax.plot(w.dock[1], w.dock[0], marker="^", color=AQUA, ms=8)
    left = cm2(final.cleanable & ~cov)
    title = {"main": "1. Normal clean",
             "missed": f"2. Missed: {cm2(missed_after_main):,.0f} cm² (orange)",
             "revisit": "3. Going back for the missed floor",
             "done": f"Done: {left:,.0f} cm² left" + (", on one charge" if not m["over_one_charge"] else "")}[stage]
    ax.set_title(title, loc="left", fontsize=12, fontweight="bold", color=INK)
    ax.text(0, -0.035, f"One simulated home, {final.cleanable.sum() * CELL_M ** 2:.0f} m² cleanable",
            transform=ax.transAxes, fontsize=8.5, color=MUTED, va="top")
    ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(False)


anim = FuncAnimation(fig, draw, frames=len(frames))
anim.save("figures/revisit.gif", writer=PillowWriter(fps=8))
print(f"{len(frames)} frames; missed {cm2(missed_after_main):,.0f} -> {cm2(final.cleanable & ~rev[-1][1]):,.0f} cm2; "
      f"{len(rev)} revisit strokes; coverage {m['coverage'] * 100:.2f}%")
