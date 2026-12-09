//! Native tests for the planner on small hand-built rooms.
//!
//! Parity with the Python reference is checked separately by
//! `tests/test_rust_parity.py`; these tests pin down behaviour that should
//! hold whatever the reference does.

use gap_revisit::{plan_revisit, Action, Params, Space};

const H: i32 = 60;
const W: i32 = 60;
const DOCK: (i32, i32) = (30, 30);

/// A 60 x 60 cell (1.8 m) room with a one-cell wall all round.
fn room() -> Vec<u8> {
    let mut occ = vec![0u8; (H * W) as usize];
    for y in 0..H {
        for x in 0..W {
            if y == 0 || x == 0 || y == H - 1 || x == W - 1 {
                occ[(y * W + x) as usize] = 1;
            }
        }
    }
    occ
}

/// Everything cleanable is covered except a `size` x `size` patch at (y0, x0).
fn covered_except(space: &Space, y0: i32, x0: i32, size: i32) -> Vec<u8> {
    let mut cov: Vec<u8> = space.cleanable.iter().map(|&c| u8::from(c != 0)).collect();
    for y in y0..y0 + size {
        for x in x0..x0 + size {
            cov[(y * W + x) as usize] = 0;
        }
    }
    cov
}

fn plan(occ: &[u8], cov: &[u8], p: &Params) -> Vec<gap_revisit::Gap> {
    plan_revisit(
        occ, cov, H, W, DOCK.0, DOCK.1, DOCK.0, DOCK.1, p, 600.0, -1.0, None,
    )
}

#[test]
fn nothing_missed_means_empty_plan() {
    let occ = room();
    let p = Params::default();
    let sp = Space::build(&occ, H, W, DOCK.0, DOCK.1, &p);
    assert!(sp.ok);
    let cov = covered_except(&sp, 0, 0, 0);
    assert!(plan(&occ, &cov, &p).is_empty());
}

#[test]
fn open_floor_gap_is_cleaned() {
    let occ = room();
    let p = Params {
        tau: 0.0,
        ..Params::default()
    };
    let sp = Space::build(&occ, H, W, DOCK.0, DOCK.1, &p);
    let cov = covered_except(&sp, 20, 20, 5);
    let gaps = plan(&occ, &cov, &p);
    assert_eq!(gaps.len(), 1);
    let g = &gaps[0];
    assert_eq!(g.action, Action::Clean);
    assert_eq!(g.area_cells, 25);
    assert!(!g.strokes.is_empty());
    assert!(g.est_s > 0.0);
    for s in &g.strokes {
        assert!((0..4).contains(&s.h) && s.n > 0);
    }
}

#[test]
fn patches_below_min_size_are_ignored() {
    let occ = room();
    let p = Params::default();
    let sp = Space::build(&occ, H, W, DOCK.0, DOCK.1, &p);
    let cov = covered_except(&sp, 20, 20, 2); // 4 cells, below min_gap_cells = 6
    assert!(plan(&occ, &cov, &p).is_empty());
}

#[test]
fn threshold_and_battery_decide_the_action() {
    let occ = room();
    let base = Params::default();
    let sp = Space::build(&occ, H, W, DOCK.0, DOCK.1, &base);
    let cov = covered_except(&sp, 20, 20, 5);

    let picky = Params {
        tau: 1e9,
        ..base.clone()
    };
    assert_eq!(plan(&occ, &cov, &picky)[0].action, Action::Skip);

    let flat = Params {
        tau: 0.0,
        runtime_s: 600.0,
        ..base.clone()
    };
    assert_eq!(plan(&occ, &cov, &flat)[0].action, Action::NoBattery);

    let no_limit = Params {
        battery_aware: false,
        ..flat
    };
    assert_eq!(plan(&occ, &cov, &no_limit)[0].action, Action::Clean);
}

#[test]
fn dock_without_turning_room_gives_no_plan() {
    let occ = room();
    let p = Params::default();
    let sp = Space::build(&occ, H, W, 1, 1, &p);
    assert!(!sp.ok);
    let cov = covered_except(&Space::build(&occ, H, W, DOCK.0, DOCK.1, &p), 20, 20, 5);
    let gaps = plan_revisit(
        &occ, &cov, H, W, DOCK.0, DOCK.1, 1, 1, &p, 600.0, -1.0, None,
    );
    assert!(gaps.is_empty());
}

#[test]
fn planning_is_deterministic() {
    let occ = room();
    let p = Params {
        tau: 0.0,
        ..Params::default()
    };
    let sp = Space::build(&occ, H, W, DOCK.0, DOCK.1, &p);
    let mut cov = covered_except(&sp, 20, 20, 5);
    for y in 40..43 {
        for x in 10..18 {
            cov[(y * W + x) as usize] = 0;
        }
    }
    let a = plan(&occ, &cov, &p);
    let b = plan(&occ, &cov, &p);
    assert_eq!(a.len(), 2);
    for (ga, gb) in a.iter().zip(&b) {
        assert_eq!(ga.action, gb.action);
        assert_eq!(ga.strokes, gb.strokes);
        assert_eq!(ga.est_s.to_bits(), gb.est_s.to_bits());
    }
}
