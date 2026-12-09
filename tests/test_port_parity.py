"""The Rust and C++ ports must return identical plans at 1.5 cm as well.

The Python reference only runs at 3 cm, so at Matic's stated 1.5 cm map
precision the two compiled ports are checked against each other.
"""
from dataclasses import replace

import pytest

from sim.config import Params
from sim.planner import Run
from sim.world import generate
from tests import cpp_io, rust_io

pytestmark = pytest.mark.skipif(cpp_io.build() is None or rust_io.build() is None,
                                reason="needs both g++ and cargo")


@pytest.mark.parametrize("seed", range(8))
@pytest.mark.parametrize("tau", [0.05, 0.2])
def test_identical_plans_at_1_5_cm(tmp_path, seed, tau):
    w = generate(seed)
    r = Run(w)
    r.main_pass()
    p = replace(Params(), tau=tau)
    path = str(tmp_path / "problem.bin")
    got = cpp_io.write_fine_problem(path, r, w, p, rust_io.run)
    if got is None:
        pytest.skip("no dock position with room to turn at 1.5 cm")
    ref, _, _ = cpp_io.run(path)          # same file the Rust CLI accepted
    rust_plan = got[0]
    assert len(rust_plan) == len(ref) > 0
    for a, b in zip(rust_plan, ref):
        assert a["action"] == b["action"]
        assert a["strokes"] == b["strokes"]
        assert (a["area_cells"], a["edge_cells"]) == (b["area_cells"], b["edge_cells"])
        assert a["est_s"] == pytest.approx(b["est_s"], rel=1e-12)
