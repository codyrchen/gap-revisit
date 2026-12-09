"""Run one simulated clean and write the missed-area report for it.

    python make_report.py --seed 0

Writes results/report_example.json and figures/report_example.png.
"""
import argparse
import json
from dataclasses import replace

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from sim.config import CELL_M, TIME_CAL, Params
from sim.planner import Run
from sim.report import build_report
from sim.world import generate

COLOURS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"]   # fixed order
LABEL = {"blocked_by_object": "Blocked by an object", "too_narrow": "Too narrow for the robot",
         "no_access": "No way in past furniture", "battery": "Out of battery",
         "queued": "Queued for next clean", "not_worth_time": "Too small to be worth the time"}

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--tau", type=float, default=0.1)
    a = ap.parse_args()
    w = generate(a.seed)
    p = replace(Params(), tau=a.tau)
    r = Run(w, params=p, revisit="room")
    r.go()
    # Everything below uses only what the robot has: stored map, today's map, its own record.
    report, grid = build_report(w.static, r.known_occ, r.believed, r.pos, w.dock, p, elapsed_s=r.time_s)
    report["summary"]["run_minutes"] = round(r.time_s / 60 * TIME_CAL)
    with open("results/report_example.json", "w") as f:
        json.dump(report, f, indent=2)

    img = np.ones(grid.shape + (3,))
    img[r.known_occ] = (0.25, 0.25, 0.25)
    for k, name in enumerate(report["reasons"], 1):
        img[grid == k] = matplotlib.colors.to_rgb(COLOURS[k - 1])
    fig, ax = plt.subplots(figsize=(8.5, 6.2), dpi=150)
    ax.imshow(img, interpolation="nearest")
    for it in report["patches"][:8]:                 # number the largest patches
        x, y = it["centre_m"][0] / CELL_M, it["centre_m"][1] / CELL_M
        ax.annotate(str(it["id"]), (x, y), ha="center", va="center", fontsize=8, fontweight="bold",
                    color="#191919", bbox=dict(boxstyle="circle,pad=0.25", fc="white", ec="#191919", lw=0.8))
    handles = [plt.Line2D([], [], marker="s", ls="", color=COLOURS[k], label=LABEL[n])
               for k, n in enumerate(report["reasons"])]
    handles += [plt.Line2D([], [], marker="s", ls="", color=(0.25, 0.25, 0.25), label="Wall or furniture")]
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.02), ncol=3, frameon=False, fontsize=8.5)
    s = report["summary"]
    ax.set_title(f"Missed-area report: {s['patches']} patches left, each with a reason\n",
                 loc="left", fontsize=11, fontweight="bold")
    ax.text(0, 1.01, f"Simulated home, seed {a.seed}. By the robot's own record it cleaned {s['cleaned_pct']}% of reachable floor. "
            "Numbers match the ids in results/report_example.json.",
            transform=ax.transAxes, fontsize=8, color="#666666")
    ax.set_xticks([]); ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_visible(False)
    fig.savefig("figures/report_example.png", bbox_inches="tight")
    print(json.dumps(report["summary"], indent=2))
    for it in report["patches"][:8]:
        print(it["id"], it["reason"], it["area_cm2"], "cm2 -", it["hint"])
