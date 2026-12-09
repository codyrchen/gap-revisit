"""Benchmark every planner variant on the same set of homes.

    python run_benchmark.py            # 100 homes, all studies (~10 min, 2 cores)
    python run_benchmark.py --homes 20 # quick look

Writes results/main.csv and results/sensitivity.csv.
"""
import argparse
import csv
import os
from dataclasses import replace
from multiprocessing import Pool

from sim.config import Params
from sim.planner import Run
from sim.world import generate

TAUS = [0.0, 0.05, 0.1, 0.2]

# name -> (revisit mode, Params overrides)
VARIANTS = {"baseline": (False, {}),
            "redo": ("redo", {}),
            # version 1 of this project: perfect knowledge, no battery limit, area only
            "ideal_tau0.05": ("room", dict(tau=0.05, oracle=True, battery_aware=False, edge_weight=1.0)),
            # one change at a time from the default, to show what each costs or buys
            "no_edge_weight_tau0.05": ("room", dict(tau=0.05, edge_weight=1.0)),
            "no_battery_limit_tau0.05": ("room", dict(tau=0.05, battery_aware=False)),
            "no_clutter_recheck_tau0.05": ("room", dict(tau=0.05, recheck_clutter=False)),
            "perfect_knowledge_tau0.05": ("room", dict(tau=0.05, oracle=True))}
for t in TAUS:
    VARIANTS[f"revisit_tau{t:g}"] = ("room", dict(tau=t))

# sensitivity: each setting is run for baseline and for the default revisit
DEFAULT = "revisit_tau0.05"
SENS = {"default": {},
        "noise_x0.5": dict(noise_scale=0.5), "noise_x2": dict(noise_scale=2.0),
        "pose_err_0": dict(p_pose_err=0.0), "pose_err_0.4": dict(p_pose_err=0.4),
        "sense_1.5m": dict(sense_range_m=1.5), "sense_6m": dict(sense_range_m=6.0),
        "turn_45dps": dict(turn_dps=45.0), "turn_180dps": dict(turn_dps=180.0),
        "fov_180deg": dict(fov_deg=180.0), "fov_90deg": dict(fov_deg=90.0),
        "no_clutter": {}}


def one(job):
    study, setting, name, seed = job
    revisit, over = VARIANTS[name]
    p = replace(Params(), **{**SENS.get(setting, {}), **over})
    w = generate(seed, with_clutter=setting != "no_clutter")
    m = Run(w, params=p, revisit=revisit).go()
    m.update(study=study, setting=setting, variant=name)
    return m


def write(path, rows):
    keys = ["study", "setting", "variant"] + [k for k in rows[0] if k not in ("study", "setting", "variant")]
    with open(path, "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=keys)
        wr.writeheader()
        wr.writerows(rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--homes", type=int, default=100)
    ap.add_argument("--sens-homes", type=int, default=40)
    a = ap.parse_args()
    os.makedirs("results", exist_ok=True)
    main_jobs = [("main", "default", v, s) for s in range(a.homes) for v in VARIANTS]
    sens_jobs = [("sens", k, v, s) for s in range(a.sens_homes) for k in SENS
                 for v in ("baseline", DEFAULT)]
    with Pool() as pool:
        rows = pool.map(one, main_jobs, chunksize=4)
        write("results/main.csv", rows)
        rows = pool.map(one, sens_jobs, chunksize=4)
        write("results/sensitivity.csv", rows)
    print("done", len(main_jobs), len(sens_jobs))
