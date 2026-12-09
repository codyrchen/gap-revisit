"""Write planning problems for the C++ CLI and read its plans back."""
import os
import shutil
import struct
import subprocess

import numpy as np

from sim.config import BODY_LEN, CELL_M, HEAD_LEN, WIDTH
from sim.revisit import CREEP

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLI = os.path.join(ROOT, "cpp", "gap_revisit_cli")


def build():
    """Compile the CLI if a compiler is present. Returns its path or None."""
    if shutil.which("g++") is None:
        return None
    src = os.path.join(ROOT, "cpp", "cli.cpp")
    hdr = os.path.join(ROOT, "cpp", "gap_revisit.hpp")
    if not os.path.exists(CLI) or os.path.getmtime(CLI) < max(os.path.getmtime(src), os.path.getmtime(hdr)):
        subprocess.run(["g++", "-std=c++17", "-O2", "-o", CLI, src], check=True)
    return CLI


def write_problem(path, occ, covered, pos, dock, p, elapsed_s, scale=1):
    """scale=2 describes the same robot on a grid twice as fine (1.5 cm)."""
    H, W = occ.shape
    dims = (BODY_LEN, WIDTH, HEAD_LEN) if scale == 1 else (19, 16, 7)   # 28.5 x 24 cm, 10.5 cm head
    with open(path, "wb") as f:
        f.write(struct.pack("<ii", H, W))
        f.write(np.ascontiguousarray(occ, dtype=np.uint8).tobytes())
        f.write(np.ascontiguousarray(covered, dtype=np.uint8).tobytes())
        f.write(struct.pack("<iiii", *pos, *dock))
        f.write(struct.pack("<d", elapsed_s))
        f.write(struct.pack("<8d", CELL_M / scale, p.v_mps, p.turn_dps, p.stop_start_s,
                            p.careful_speed_factor, p.tau, p.edge_weight, p.runtime_s))
        f.write(struct.pack("<9i", *dims, CREEP * scale, p.min_gap_cells * scale * scale,
                            p.max_strokes_per_gap, 3 * scale, 14 * scale, int(p.battery_aware)))


def run(path, repeats=1):
    """Returns (plan, space_ms, plan_ms); plan mirrors sim.revisit.plan_revisit."""
    r = subprocess.run([CLI, path, str(repeats)], capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(r.stderr.strip())
    plan = []
    for line in r.stdout.splitlines():
        a = line.split()
        k = int(a[4])
        nums = list(map(int, a[5:5 + 4 * k]))
        plan.append(dict(action=a[0], area_cells=int(a[1]), edge_cells=int(a[2]), est_s=float(a[3]),
                         strokes=[tuple(nums[i:i + 4]) for i in range(0, 4 * k, 4)]))
    t = r.stderr.split()
    return plan, float(t[1]), float(t[3])


def write_fine_problem(path, run, world, p, runner):
    """Write the same end-of-clean state on a grid twice as fine (1.5 cm).

    Every cell becomes 2 x 2. The dock sits as close to a wall as the turning
    disc allows, and that disc is 2 cm larger at this resolution, so the dock is
    nudged away from the wall until `runner` (a CLI's run function) accepts it.
    Returns runner's result, or None if no nearby dock works.
    """
    up = lambda a: np.kron(a, np.ones((2, 2), dtype=bool))
    for off in [(k, j) for k in range(0, 13, 2) for j in (0, -6, 6)]:
        dock = (2 * world.dock[0] + off[0], 2 * world.dock[1] + off[1])
        write_problem(path, up(run.known_occ), up(run.believed), (2 * run.pos[0], 2 * run.pos[1]),
                      dock, p, run.time_s, scale=2)
        try:
            return runner(path)
        except RuntimeError:
            continue
    return None
