"""Build the Rust CLI and read its plans back.

Problems use the same binary layout as tests/cpp_io.py.
"""
import os
import shutil
import subprocess

from tests.cpp_io import write_problem

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(ROOT, "rust", "target", "release", "gap_revisit")


def build():
    """Compile the CLI if cargo is present. Returns its path or None."""
    if shutil.which("cargo") is None:
        return None
    manifest = os.path.join(ROOT, "rust", "Cargo.toml")
    subprocess.run(["cargo", "build", "--release", "--manifest-path", manifest], check=True)
    return BIN


def run(path, repeats=1):
    """Returns (plan, space_ms, plan_ms). The plan mirrors sim.revisit.plan_revisit."""
    r = subprocess.run([BIN, path, str(repeats)], capture_output=True, text=True)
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
