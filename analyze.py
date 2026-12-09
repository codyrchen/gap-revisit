"""Turn results/*.csv into results/summary.md and figures/*.png.

    python analyze.py
"""
import collections
import csv
from dataclasses import replace

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from sim.config import CELL_M, TIME_CAL, VW_EFFICIENCY_M2_PER_MIN, Params
from sim.geometry import Space
from sim.planner import Run
from sim.world import generate

BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": GRID, "axes.labelcolor": MUTED,
                     "xtick.color": MUTED, "ytick.color": MUTED, "text.color": INK,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "figure.dpi": 150, "savefig.bbox": "tight"})
NUM = lambda r: {k: float(v) for k, v in r.items() if k not in ("study", "setting", "variant")}


def load(path):
    out = collections.defaultdict(dict)
    for r in csv.DictReader(open(path)):
        out[(r["setting"], r["variant"])][int(float(r["seed"]))] = NUM(r)
    return out


def boot(x, n=5000, seed=0):
    """Mean and 95% bootstrap interval over homes."""
    x = np.asarray(x, float)
    rng = np.random.default_rng(seed)
    m = x[rng.integers(0, len(x), (n, len(x)))].mean(axis=1)
    return x.mean(), np.percentile(m, 2.5), np.percentile(m, 97.5)


def main_table(d):
    base = d[("default", "baseline")]
    seeds = sorted(base)
    eff = np.mean([base[s]["cleanable_m2"] / (base[s]["time_s"] / 60) for s in seeds])
    cal = eff / VW_EFFICIENCY_M2_PER_MIN        # time scale so baseline = 0.52 m2/min
    assert abs(cal - TIME_CAL) < 0.03, f"TIME_CAL in config.py is stale: measured {cal:.3f}"
    rows, pts = [], {}
    for (setting, v), runs in d.items():
        cov = boot([runs[s]["coverage"] * 100 for s in seeds])
        edge = boot([runs[s]["edge_coverage"] * 100 for s in seeds])
        extra = boot([(runs[s]["time_s"] / base[s]["time_s"] - 1) * 100 for s in seeds])
        mins = np.mean([runs[s]["time_s"] for s in seeds]) / 60 * TIME_CAL
        over = np.mean([runs[s]["over_one_charge"] for s in seeds]) * 100
        missed = np.mean([runs[s]["missed_m2"] for s in seeds])
        hidden = np.mean([runs[s]["hidden_missed_m2"] for s in seeds])
        freed = 100 * sum(runs[s]["freed_covered_m2"] for s in seeds) / sum(runs[s]["freed_m2"] for s in seeds)
        pts[v] = dict(cov=cov, edge=edge, extra=extra, mins=mins, missed=missed, over=over, freed=freed)
        rows.append(f"| {v} | {cov[0]:.2f} ({cov[1]:.2f}-{cov[2]:.2f}) | {edge[0]:.1f} ({edge[1]:.1f}-{edge[2]:.1f}) "
                    f"| {missed:.2f} | {hidden:.2f} | {freed:.0f} | {extra[0]:+.1f} ({extra[1]:+.1f} to {extra[2]:+.1f}) | {mins:.0f} | {over:.0f} |")
    head = ("| Variant | Coverage % (95% CI) | Edge-zone coverage % | Missed m2 | Of which the robot thinks is clean, m2 "
            "| Freed floor cleaned % | Extra time % vs baseline | Calibrated min | Homes over one charge % |\n"
            "|---|---|---|---|---|---|---|---|---|\n")
    b = base
    notes = [
        f"Homes: {len(seeds)}. Cleanable floor per home: mean {np.mean([b[s]['cleanable_m2'] for s in seeds]):.1f} m2 "
        f"(range {min(b[s]['cleanable_m2'] for s in seeds):.1f}-{max(b[s]['cleanable_m2'] for s in seeds):.1f}).",
        f"Time calibration: nominal baseline efficiency {eff:.3f} m2/min; all times multiplied by {TIME_CAL} "
        f"so the baseline equals Vacuum Wars' measured {VW_EFFICIENCY_M2_PER_MIN} m2/min.",
        f"Baseline missed floor: {100 * sum(b[s]['missed_edge_m2'] for s in seeds) / sum(b[s]['missed_m2'] for s in seeds):.0f}% "
        "within 9 cm of a wall or furniture.",
    ]
    return head + "\n".join(rows) + "\n\n" + "\n".join("- " + n for n in notes) + "\n", pts


def sens_table(d):
    rows = []
    out = {}
    for setting in dict.fromkeys(k[0] for k in d):
        b, r = d[(setting, "baseline")], d[(setting, "revisit_tau0.05")]
        seeds = sorted(b)
        bc = np.mean([b[s]["coverage"] for s in seeds]) * 100
        rc = np.mean([r[s]["coverage"] for s in seeds]) * 100
        be = np.mean([b[s]["edge_coverage"] for s in seeds]) * 100
        re_ = np.mean([r[s]["edge_coverage"] for s in seeds]) * 100
        ex = np.mean([r[s]["time_s"] / b[s]["time_s"] - 1 for s in seeds]) * 100
        out[setting] = (bc, rc, be, re_, ex)
        rows.append(f"| {setting} | {bc:.2f} | {rc:.2f} | {be:.1f} | {re_:.1f} | {ex:+.1f} |")
    head = ("| Setting | Baseline coverage % | Revisit coverage % | Baseline edge % | Revisit edge % "
            "| Extra time % |\n|---|---|---|---|---|---|\n")
    return head + "\n".join(rows) + "\n", out


def fig_tradeoff(pts):
    taus = [0.2, 0.1, 0.05, 0.0]
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.2), sharex=True)
    for ax, key, title in zip(axes, ("cov", "edge"), ("All cleanable floor", "Within 9 cm of walls and furniture")):
        xs = [pts[f"revisit_tau{t:g}"]["extra"][0] for t in taus]
        ys = [pts[f"revisit_tau{t:g}"][key][0] for t in taus]
        ax.plot(xs, ys, "-o", color=BLUE, lw=2, ms=6, zorder=3)
        ax.annotate("τ=0.2", (xs[0], ys[0]), textcoords="offset points", xytext=(8, -5),
                    fontsize=8.5, color=MUTED, va="center")
        ax.annotate("Gap revisit\nτ = 0.1, 0.05, 0", (xs[-1], ys[-1]), textcoords="offset points",
                    xytext=(10, -2), fontsize=9, color=INK, va="center")
        b, r, i = pts["baseline"], pts["redo"], pts["ideal_tau0.05"]
        ax.plot([0], [b[key][0]], "s", color=MUTED, ms=8, zorder=4)
        ax.annotate("Baseline, no revisit", (0, b[key][0]), textcoords="offset points",
                    xytext=(10, 0), fontsize=9, va="center")
        ax.plot([r["extra"][0]], [r[key][0]], "D", color=ORANGE, ms=8, zorder=3)
        ax.annotate("Redo the\nwhole clean", (r["extra"][0], r[key][0]), textcoords="offset points",
                    xytext=(0, -12), ha="center", va="top", fontsize=9)
        ax.plot([i["extra"][0]], [i[key][0]], "o", ms=8, mfc="white", mec=BLUE, mew=2, zorder=3)
        ax.annotate("Same planner with\nperfect knowledge", (i["extra"][0], i[key][0]),
                    textcoords="offset points", xytext=(10, 0), fontsize=9, va="center")
        ax.set_xlim(-6, 112)
        ax.set_title(title, loc="left", fontsize=10, color=INK)
        ax.set_xlabel("Extra cleaning time vs baseline (%)")
        ax.grid(axis="y", color=GRID, lw=0.8)
        ax.set_axisbelow(True)
    axes[0].set_ylabel("Floor cleaned (%)")
    fig.suptitle("Gap revisit vs redoing the whole clean, planning from the robot's own imperfect maps",
                 x=0.01, ha="left", fontsize=12, fontweight="bold")
    fig.text(0.01, -0.03, "Simulated: mean of 100 generated homes. τ is the skip threshold "
             "(a gap is skipped when recovering it is slower than τ × the main-pass rate).",
             fontsize=8, color=MUTED)
    fig.savefig("figures/tradeoff.png")
    plt.close(fig)


def fig_home(seed=0):
    w = generate(seed)
    final = Space(w.occ("final"), w.dock)
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.6))
    for ax, rv, title in zip(axes, (False, "room"), ("Baseline: one pass, no revisit", "With gap revisit (τ=0.05)")):
        r = Run(w, params=replace(Params(), tau=0.05), revisit=rv)
        m = r.go()
        img = np.ones(w.static.shape + (3,))
        img[(~final.occ) & ~final.cleanable] = (0.86, 0.86, 0.86)
        img[final.occ] = (0.25, 0.25, 0.25)
        missed = final.cleanable & ~r.covered
        img[missed] = matplotlib.colors.to_rgb(ORANGE)
        ax.imshow(img, interpolation="nearest")
        for y0, x0, y1, x1, k in r.path:
            if k == "revisit":
                ax.plot([x0, x1], [y0, y1], color=BLUE, lw=1.6, solid_capstyle="round")
        for y0, y1, x0, x1, removed in w.temps:
            if removed:
                ax.add_patch(plt.Rectangle((x0 - .5, y0 - .5), x1 - x0, y1 - y0, fill=False,
                                           ec=MUTED, ls=(0, (3, 2)), lw=1))
        ax.plot(w.dock[1], w.dock[0], marker="^", color=AQUA, ms=8)
        ax.set_title(f"{title}\n{m['coverage'] * 100:.1f}% of cleanable floor, "
                     f"{m['missed_m2'] * 1e4:,.0f} cm² missed", loc="left", fontsize=10)
        ax.set_xticks([]); ax.set_yticks([])
        for s in ax.spines.values():
            s.set_visible(False)
    handles = [plt.Line2D([], [], marker="s", ls="", color=ORANGE, label="Missed floor"),
               plt.Line2D([], [], color=BLUE, lw=2, label="Revisit stroke"),
               plt.Line2D([], [], marker="s", ls="", color=(0.25, 0.25, 0.25), label="Wall or furniture"),
               plt.Line2D([], [], marker="s", ls="", color=(0.86, 0.86, 0.86), label="Floor the head cannot reach"),
               plt.Line2D([], [], marker="s", ls="", mfc="none", mec=MUTED, label="Clutter picked up mid-run"),
               plt.Line2D([], [], marker="^", ls="", color=AQUA, label="Dock")]
    fig.legend(handles=handles, loc="lower center", ncol=6, frameon=False, fontsize=8.5)
    fig.suptitle(f"One simulated home (seed {seed}, {final.cleanable.sum() * CELL_M ** 2:.0f} m² cleanable)",
                 x=0.01, ha="left", fontsize=12, fontweight="bold")
    fig.subplots_adjust(bottom=0.1, wspace=0.04)
    fig.savefig("figures/example_home.png")
    plt.close(fig)


def fig_sens(s):
    labels = {"noise_x0.5": "Miss rates ×0.5", "noise_x1": "Default", "noise_x1.5": "Miss rates ×1.5",
              "noise_x2": "Miss rates ×2", "turn_45dps": "Turn rate 45°/s", "turn_180dps": "Turn rate 180°/s",
              "pose_err_0": "No position error", "pose_err_0.4": "Position error ×2",
              "sense_1.5m": "Sees clutter change within 1.5 m", "sense_6m": "Sees clutter change within 6 m",
              "fov_180deg": "Cameras see 180° ahead", "fov_90deg": "Cameras see 90° ahead",
              "no_clutter": "No clutter moved mid-run"}
    labels = {"default": "Default", **{k: v for k, v in labels.items() if k != "noise_x1"}}
    keys = [k for k in labels if k in s][::-1]
    fig, ax = plt.subplots(figsize=(8.6, 5.2))
    for i, k in enumerate(keys):
        bc, rc, be, re_, ex = s[k]
        ax.plot([be, re_], [i, i], color=BLUE, lw=2, alpha=0.35, zorder=2)
        ax.plot(be, i, "o", ms=8, mfc="white", mec=BLUE, mew=2, zorder=3)
        ax.plot(re_, i, "o", ms=8, color=BLUE, zorder=3)
        ax.text(100.6, i, f"{ex:+.0f}% time", va="center", fontsize=8.5, color=MUTED)
    ax.set_yticks(range(len(keys)))
    ax.set_yticklabels([labels[k] for k in keys], color=INK)
    ax.set_xlim(min(v[2] for v in s.values()) - 3, 100.4)
    ax.set_xlabel("Edge-zone floor cleaned (%)")
    ax.grid(axis="x", color=GRID, lw=0.8); ax.set_axisbelow(True)
    ax.spines["left"].set_visible(False); ax.tick_params(axis="y", length=0)
    ax.plot([], [], "o", mfc="white", mec=BLUE, mew=2, label="Baseline")
    ax.plot([], [], "o", color=BLUE, label="With gap revisit (τ=0.05)")
    ax.legend(frameon=False, loc="lower left", bbox_to_anchor=(0, 1.0), ncol=2, fontsize=9)
    fig.suptitle("The gain holds when each assumption is moved", x=0.01, y=1.02, ha="left",
                 fontsize=12, fontweight="bold")
    fig.text(0.01, -0.02, "Simulated: mean of 40 generated homes per row.", fontsize=8, color=MUTED)
    fig.savefig("figures/sensitivity.png")
    plt.close(fig)


if __name__ == "__main__":
    import os
    os.makedirs("figures", exist_ok=True)
    t1, pts = main_table(load("results/main.csv"))
    out = "## Main benchmark\n\n" + t1
    fig_tradeoff(pts)
    fig_home()
    if os.path.exists("results/sensitivity.csv"):
        t2, s = sens_table(load("results/sensitivity.csv"))
        out += "\n## Sensitivity (default revisit, tau=0.05)\n\n" + t2
        fig_sens(s)
    open("results/summary.md", "w").write(out)
    print(out)
