"""Invariants the simulator must hold. Run: python -m pytest -q"""
import numpy as np
import pytest
from dataclasses import replace

from sim.config import BODY_LEN, CELL_M, HEAD_LEN, WIDTH, Params
from sim.geometry import (FWD, Space, body_offsets, footprint_offsets, geo_dist,
                          head_offsets, runs, stroke_box)
from sim.planner import Run
from sim.world import generate

SEEDS = [0, 3, 11]


@pytest.mark.parametrize("h", range(4))
def test_footprint_matches_published_size(h):
    body, head = body_offsets(h), head_offsets(h)
    assert len(body) == BODY_LEN * WIDTH and len(head) == HEAD_LEN * WIDTH
    assert not set(body) & set(head)
    # the head sits directly in front of the body, same width
    dy, dx = FWD[h]
    along = lambda o: o[0] * dy + o[1] * dx
    assert min(map(along, head)) == max(map(along, body)) + 1
    # published: body 27.9 x 23.9 cm, head 10.4 cm long; within one cell
    assert abs(BODY_LEN * CELL_M - 0.279) < CELL_M
    assert abs(WIDTH * CELL_M - 0.239) < CELL_M
    assert abs(HEAD_LEN * CELL_M - 0.104) < CELL_M


def test_stroke_box_is_union_of_head_boxes():
    for h in range(4):
        y, x, n = 50, 60, 7
        cells = set()
        for i in range(n + 1):
            cells |= {(y + i * FWD[h][0] + dy, x + i * FWD[h][1] + dx) for dy, dx in head_offsets(h)}
        y0, y1, x0, x1 = stroke_box(h, y, x, n)
        assert cells == {(a, b) for a in range(y0, y1 + 1) for b in range(x0, x1 + 1)}


def test_runs_roundtrip():
    m = np.zeros((6, 12), bool)
    m[2, 3:9] = True
    assert runs(m, 0) == [(2, 3, 5)] and runs(m, 2) == [(2, 8, 5)]
    assert runs(m.T, 1) == [(3, 2, 5)] and runs(m.T, 3) == [(8, 2, 5)]


def test_geo_dist_goes_around_walls():
    m = np.ones((9, 9), bool)
    m[1:8, 4] = False
    assert geo_dist(m, (4, 3), (4, 5)) == 10
    m[:, 4] = False
    assert geo_dist(m, (4, 3), (4, 5)) is None


@pytest.mark.parametrize("seed", SEEDS)
def test_world_is_deterministic_and_connected(seed):
    a, b = generate(seed), generate(seed)
    assert (a.static == b.static).all() and a.temps == b.temps and a.dock == b.dock
    sp = Space(a.occ("main"), a.dock)
    for i in range(1, a.n_rooms + 1):
        assert (sp.nav & (a.rooms == i)).any()


@pytest.mark.parametrize("seed", SEEDS)
def test_space_invariants(seed):
    w = generate(seed)
    sp = Space(w.occ("main"), w.dock)
    for h in range(4):
        assert not (sp.reach[h] & ~sp.valid[h]).any()
        # no reachable pose overlaps an obstacle
        ys, xs = np.nonzero(sp.reach[h])
        for dy, dx in footprint_offsets(h):
            assert not sp.occ[ys + dy, xs + dx].any()
    assert not (sp.cleanable & sp.occ).any()
    assert not (sp.turnable & ~sp.valid[0]).any()   # turning disc contains the footprint


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("revisit", [False, "end", "room"])
def test_run_invariants(seed, revisit):
    w = generate(seed)
    r = Run(w, params=replace(Params(), tau=0.0), revisit=revisit)
    m = r.go()
    # the head never cleans inside an obstacle that was there during the run
    assert not (r.covered & w.occ("main") & ~w.freed_mask()).any()
    # the robot's map is never more optimistic than reality
    assert not (r.true_occ & ~r.known_occ).any()
    assert 0.0 < m["coverage"] <= 1.0
    assert m["covered_m2"] + m["missed_m2"] == pytest.approx(m["cleanable_m2"])
    assert m["missed_edge_m2"] + m["missed_open_m2"] == pytest.approx(m["missed_m2"])
    parts = m["t_stroke"] + m["t_transit"] + m["t_turn"] + m["t_stopstart"]
    assert parts == pytest.approx(m["time_s"])
    assert r.pos == w.dock                           # it drove home
    assert m["unreachable_strokes"] == 0


@pytest.mark.parametrize("seed", SEEDS)
def test_revisit_never_loses_coverage_and_is_repeatable(seed):
    w = generate(seed)
    p = replace(Params(), tau=0.0, oracle=True, battery_aware=False)
    base = Run(w, params=p).go()
    rev = Run(w, params=p, revisit="end").go()
    again = Run(w, params=p, revisit="end").go()
    assert rev == again
    assert rev["coverage"] >= base["coverage"]
    assert rev["time_s"] >= base["time_s"]
    # 'end' revisit shares the main pass with the baseline exactly
    assert rev["time_s"] - rev["t_revisit"] <= base["time_s"] + 60


def test_no_noise_no_clutter_leaves_almost_nothing():
    w = generate(5, with_clutter=False)
    m = Run(w, params=replace(Params(), noise_scale=0.0)).go()
    assert m["coverage"] > 0.985


def test_higher_tau_skips_more():
    w = generate(2)
    lo = Run(w, params=replace(Params(), tau=0.0, oracle=True), revisit="end").go()
    hi = Run(w, params=replace(Params(), tau=0.5, oracle=True), revisit="end").go()
    assert hi["rv_cleaned"] <= lo["rv_cleaned"] and hi["time_s"] <= lo["time_s"]


@pytest.mark.parametrize("seed", SEEDS)
def test_oracle_has_no_hidden_gaps_and_sees_all_clutter(seed):
    m = Run(generate(seed), params=replace(Params(), oracle=True), revisit="room").go()
    assert m["hidden_missed_m2"] == 0 and m["clutter_never_seen"] == 0


@pytest.mark.parametrize("seed", range(12))
def test_battery_aware_revisit_never_adds_a_recharge(seed):
    w = generate(seed)
    base = Run(w).go()
    rev = Run(w, params=replace(Params(), tau=0.0), revisit="room").go()
    if not base["over_one_charge"]:
        assert not rev["over_one_charge"]


@pytest.mark.parametrize("seed", SEEDS)
def test_standalone_planner_matches_its_contract(seed):
    """plan_revisit needs only two grids, a pose and a dock."""
    from sim.revisit import plan_revisit
    from sim.geometry import stroke_box
    w = generate(seed)
    r = Run(w)
    r.main_pass()
    sp = Space(r.known_occ, w.dock)
    plan = plan_revisit(r.known_occ, r.believed, r.pos, w.dock,
                        replace(Params(), tau=0.0, battery_aware=False), elapsed_s=r.time_s)
    assert plan and {g["action"] for g in plan} <= {"clean", "skip", "no_battery", "unreachable"}
    left = sp.cleanable & ~r.believed
    before = left.sum()
    for g in plan:
        for h, y, x, n in g["strokes"]:
            assert sp.reach[h][y, x]                       # every stroke starts on a legal pose
            y0, y1, x0, x1 = stroke_box(h, y, x, n)
            assert not r.known_occ[y0:y1 + 1, x0:x1 + 1].any()   # the head never enters an obstacle
            if g["action"] == "clean":
                left[y0:y1 + 1, x0:x1 + 1] = False
    assert left.sum() < 0.25 * before                      # the plan covers most known gaps


@pytest.mark.parametrize("seed", SEEDS)
def test_report_is_consistent(seed):
    import json
    from sim.report import build_report
    w = generate(seed)
    p = replace(Params(), tau=0.1)
    r = Run(w, params=p, revisit="room")
    r.go()
    rep, grid = build_report(w.static, r.known_occ, r.believed, r.pos, w.dock, p, elapsed_s=r.time_s)
    json.dumps(rep)                                           # plain data an app can take
    codes = {"not_worth_time", "battery", "queued", "blocked_by_object", "too_narrow", "no_access"}
    assert rep["patches"] and {i["reason"] for i in rep["patches"]} <= codes
    assert [i["id"] for i in rep["patches"]] == list(range(1, len(rep["patches"]) + 1))
    areas = [i["area_cm2"] for i in rep["patches"]]
    assert areas == sorted(areas, reverse=True) and min(areas) > 0
    assert not (grid.astype(bool) & w.static).any()           # never reports a wall as missed floor
    for i in rep["patches"]:
        if i["reason"] == "too_narrow":
            assert i["width_cm"] < 24


def test_report_blames_objects_only_when_there_are_some():
    from sim.report import build_report
    w = generate(4, with_clutter=False)
    r = Run(w, revisit="room")
    r.go()
    rep, _ = build_report(w.static, r.known_occ, r.believed, r.pos, w.dock, elapsed_s=r.time_s)
    assert all(i["reason"] != "blocked_by_object" for i in rep["patches"])
