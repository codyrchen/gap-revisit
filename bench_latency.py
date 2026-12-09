"""How long does planning take? Python reference vs the C++ and Rust ports, on
real end-of-clean states, at 3 cm and at Matic's stated 1.5 cm map precision.

    python bench_latency.py [--homes N]

Run it on an idle machine. Writes results/latency.md.
"""
import argparse
import os
import platform
import tempfile
import time
from dataclasses import replace

import numpy as np

from sim.config import CELL_M, Params
from sim.geometry import Space
from sim.planner import Run
from sim.revisit import plan_revisit
from sim.world import generate
from tests import cpp_io, rust_io

ap = argparse.ArgumentParser()
ap.add_argument("--homes", type=int, default=20)
args = ap.parse_args()

P = replace(Params(), tau=0.05)
ports = {}
if cpp_io.build() is not None:
    ports["C++"] = cpp_io.run
if rust_io.build() is not None:
    ports["Rust"] = rust_io.run
py, meta = [], []
t3 = {k: [] for k in ports}
t15 = {k: [] for k in ports}
tmp = tempfile.mkdtemp()
path = os.path.join(tmp, "p.bin")
for seed in range(args.homes):
    w = generate(seed)
    r = Run(w)
    r.main_pass()                                    # state at the end of a clean
    t0 = time.perf_counter()
    sp = Space(r.known_occ, w.dock)                  # config space + reachability
    t1 = time.perf_counter()
    plan = plan_revisit(r.known_occ, r.believed, r.pos, w.dock, P, elapsed_s=r.time_s, space=sp)
    t2 = time.perf_counter()
    py.append(((t1 - t0) * 1e3, (t2 - t1) * 1e3))
    meta.append((w.static.size, sp.cleanable.sum() * CELL_M ** 2, len(plan)))
    for name, run in ports.items():
        cpp_io.write_problem(path, r.known_occ, r.believed, r.pos, w.dock, P, r.time_s)
        _, s_ms, p_ms = run(path, repeats=5)
        t3[name].append((s_ms, p_ms))
        res = cpp_io.write_fine_problem(path, r, w, P, lambda f: run(f, repeats=3))
        if res is not None:
            t15[name].append(res[1:])

row = lambda name, a, k: f"| {name} | {np.median(a[:, k]):.1f} ms | {a[:, k].max():.1f} ms |\n"
py, m = np.array(py), np.array(meta)
out = (f"Planner latency on {len(py)} end-of-clean states, one core, "
       f"{platform.processor() or platform.machine()}. C++ built with g++ -O2; Rust with cargo --release.\n\n"
       "| Step | Median | Worst |\n|---|---|---|\n"
       + row("Python, 3 cm grid: build config space", py, 0)
       + row("Python, 3 cm grid: plan revisit pass", py, 1))
for name in ports:
    a3, a15 = np.array(t3[name]), np.array(t15[name])
    out += (row(f"{name}, 3 cm grid: build config space", a3, 0)
            + row(f"{name}, 3 cm grid: plan revisit pass", a3, 1)
            + row(f"{name}, 1.5 cm grid ({len(a15)} homes): build config space", a15, 0)
            + row(f"{name}, 1.5 cm grid ({len(a15)} homes): plan revisit pass", a15, 1))
out += "\n"
for name in ports:
    out += (f"{name} vs Python, planning step, 3 cm: "
            f"{np.median(py[:, 1]) / np.median(np.array(t3[name])[:, 1]):.0f}x faster (median).\n")
out += (f"\nGrid: {m[:, 0].mean() / 1e3:.0f}k cells mean at 3 cm ({4 * m[:, 0].mean() / 1e3:.0f}k at 1.5 cm); "
        f"{m[:, 1].mean():.0f} m2 cleanable; {m[:, 2].mean():.0f} gaps planned per home.\n"
        "The 1.5 cm rows time the same homes upsampled 2x with the robot at 19 x 16 cells "
        "and a 7-cell head; they measure speed only, not plan quality.\n")
open("results/latency.md", "w").write(out)
print(out)
