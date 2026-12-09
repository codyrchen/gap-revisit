"""The Rust planner must return exactly the plan the Python reference returns."""
from dataclasses import replace

import pytest

from sim.config import CELL_M, Params
from sim.planner import Run
from sim.revisit import plan_revisit
from sim.world import generate
from tests import rust_io

pytestmark = pytest.mark.skipif(rust_io.build() is None, reason="no Rust compiler")

CASES = [(seed, tau, batt) for seed in range(20) for tau, batt in ((0.05, True), (0.0, False), (0.2, True))]


@pytest.mark.parametrize("seed,tau,batt", CASES)
def test_identical_plans(tmp_path, seed, tau, batt):
    w = generate(seed)
    r = Run(w)
    r.main_pass()                                    # a real end-of-clean state
    p = replace(Params(), tau=tau, battery_aware=batt)
    ref = plan_revisit(r.known_occ, r.believed, r.pos, w.dock, p, elapsed_s=r.time_s)
    path = str(tmp_path / "problem.bin")
    rust_io.write_problem(path, r.known_occ, r.believed, r.pos, w.dock, p, r.time_s)
    got, _, _ = rust_io.run(path)
    assert len(got) == len(ref) > 0
    for a, b in zip(got, ref):
        assert a["action"] == b["action"]
        assert a["strokes"] == [tuple(s) for s in b["strokes"]]
        assert a["area_cells"] == round(b["area_cm2"] / (CELL_M ** 2 * 1e4))
        assert a["edge_cells"] == round(b["edge_cm2"] / (CELL_M ** 2 * 1e4))
        assert a["est_s"] == pytest.approx(b["est_s"], rel=1e-12)
