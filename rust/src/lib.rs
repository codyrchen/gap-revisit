//! Coverage-gap revisit planner.
//!
//! Rust port of the Python planner in `sim/revisit.py` and the geometry it
//! needs from `sim/geometry.py`. The header-only C++ port in
//! `cpp/gap_revisit.hpp` is the same algorithm. `tests/test_rust_parity.py`
//! checks this crate against the Python reference.
//!
//! Grids are row-major `[y * width + x]`. Headings: 0 = E, 1 = S, 2 = W,
//! 3 = N (y grows down).
//!
//! ```
//! use gap_revisit::{plan_revisit, Action, Params, Space};
//!
//! // A 1.8 m square room on a 3 cm grid, walled all round.
//! let (h, w) = (60, 60);
//! let occ: Vec<u8> = (0..h * w)
//!     .map(|i| u8::from(i / w == 0 || i % w == 0 || i / w == h - 1 || i % w == w - 1))
//!     .collect();
//! let params = Params { tau: 0.0, ..Params::default() };
//! let space = Space::build(&occ, h, w, 30, 30, &params);
//!
//! // The robot believes it cleaned everything except a 15 cm patch.
//! let mut covered = space.cleanable.clone();
//! for y in 20..25 {
//!     for x in 20..25 {
//!         covered[(y * w + x) as usize] = 0;
//!     }
//! }
//!
//! let plan = plan_revisit(&occ, &covered, h, w, 30, 30, 30, 30, &params, 600.0, -1.0, Some(&space));
//! assert_eq!(plan.len(), 1);
//! assert_eq!(plan[0].action, Action::Clean);
//! for s in &plan[0].strokes {
//!     println!("heading {} from ({}, {}) for {} cells", s.h, s.y, s.x, s.n);
//! }
//! ```

use std::collections::VecDeque;

/// Grid and robot parameters. Defaults match Matic's published size on a 3 cm grid.
#[derive(Clone, Debug)]
pub struct Params {
    pub cell_m: f64,
    pub body_len: i32,
    pub width: i32,
    pub head_len: i32,
    pub v_mps: f64,
    pub turn_dps: f64,
    pub stop_start_s: f64,
    pub careful_speed_factor: f64,
    /// Cells driven slowly on a careful approach.
    pub creep: i32,
    pub min_gap_cells: i32,
    pub tau: f64,
    pub max_strokes_per_gap: i32,
    pub edge_weight: f64,
    /// Edge zone: floor within this many cells of an obstacle.
    pub edge_cells: i32,
    /// Cells of context around a gap when planning it.
    pub window_margin: i32,
    pub battery_aware: bool,
    pub runtime_s: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            cell_m: 0.03,
            body_len: 9,
            width: 8,
            head_len: 3,
            v_mps: 0.30,
            turn_dps: 90.0,
            stop_start_s: 1.0,
            careful_speed_factor: 0.5,
            creep: 10,
            min_gap_cells: 6,
            tau: 0.10,
            max_strokes_per_gap: 8,
            edge_weight: 2.0,
            edge_cells: 3,
            window_margin: 14,
            battery_aware: true,
            runtime_s: 150.0 * 60.0 / 2.66,
        }
    }
}

/// One straight cleaning stroke: heading, start cell, cells forward.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stroke {
    pub h: i32,
    pub y: i32,
    pub x: i32,
    pub n: i32,
}

/// What the planner decided to do about one gap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    Clean,
    Skip,
    NoBattery,
    Unreachable,
}

impl Action {
    pub fn name(self) -> &'static str {
        match self {
            Action::Clean => "clean",
            Action::Skip => "skip",
            Action::NoBattery => "no_battery",
            Action::Unreachable => "unreachable",
        }
    }
}

/// One gap in visiting order.
#[derive(Clone, Debug)]
pub struct Gap {
    pub action: Action,
    pub strokes: Vec<Stroke>,
    pub est_s: f64,
    pub area_cells: i32,
    pub edge_cells: i32,
}

/// Configuration space of one occupancy map.
#[derive(Clone, Debug)]
pub struct Space {
    pub height: i32,
    pub width: i32,
    pub valid: [Vec<u8>; 4],
    pub reach: [Vec<u8>; 4],
    pub turnable: Vec<u8>,
    pub nav: Vec<u8>,
    pub cleanable: Vec<u8>,
    /// False when the dock has no room to turn.
    pub ok: bool,
}

/// (dy, dx) per heading.
const FWD: [(i32, i32); 4] = [(0, 1), (1, 0), (0, -1), (-1, 0)];

#[derive(Clone, Copy)]
struct Box {
    y0: i32,
    y1: i32,
    x0: i32,
    x1: i32,
}

struct Region {
    size: i32,
    bbox: Box,
}

fn rot(mut dy: i32, mut dx: i32, h: i32) -> (i32, i32) {
    for _ in 0..h {
        let (ndy, ndx) = (dx, -dy); // 90 degrees clockwise on screen
        dy = ndy;
        dx = ndx;
    }
    (dy, dx)
}

fn rect_offsets(params: &Params, h: i32, x_lo: i32, x_hi: i32) -> Vec<(i32, i32)> {
    let y_lo = -(params.width / 2);
    let y_hi = params.width / 2 - 1;
    let mut out = Vec::new();
    for dx in x_lo..=x_hi {
        for dy in y_lo..=y_hi {
            out.push(rot(dy, dx, h));
        }
    }
    out
}

fn head_offsets(params: &Params, h: i32) -> Vec<(i32, i32)> {
    let hb = params.body_len / 2;
    rect_offsets(params, h, hb + 1, hb + params.head_len)
}

fn footprint_offsets(params: &Params, h: i32) -> Vec<(i32, i32)> {
    let hb = params.body_len / 2;
    rect_offsets(params, h, -hb, hb + params.head_len)
}

fn sweep_r(params: &Params) -> f64 {
    let half_b = params.body_len / 2;
    f64::hypot(
        half_b as f64 + params.head_len as f64 + 0.5,
        params.width as f64 / 2.0,
    )
}

fn head_box(params: &Params, h: i32, y: i32, x: i32) -> Box {
    let mut bbox = Box {
        y0: y,
        y1: y,
        x0: x,
        x1: x,
    };
    let mut first = true;
    for (dy, dx) in head_offsets(params, h) {
        let yy = y + dy;
        let xx = x + dx;
        if first {
            bbox = Box {
                y0: yy,
                y1: yy,
                x0: xx,
                x1: xx,
            };
            first = false;
        }
        bbox.y0 = bbox.y0.min(yy);
        bbox.y1 = bbox.y1.max(yy);
        bbox.x0 = bbox.x0.min(xx);
        bbox.x1 = bbox.x1.max(xx);
    }
    bbox
}

fn stroke_box(params: &Params, h: i32, y: i32, x: i32, n: i32) -> Box {
    let a = head_box(params, h, y, x);
    let (dy, dx) = FWD[h as usize];
    let b = head_box(params, h, y + n * dy, x + n * dx);
    Box {
        y0: a.y0.min(b.y0),
        y1: a.y1.max(b.y1),
        x0: a.x0.min(b.x0),
        x1: a.x1.max(b.x1),
    }
}

/// Summed-area table: `s[y * (width + 1) + x]` is the sum of `src` over rows < y, cols < x.
fn integral(src: &[u8], height: i32, width: i32) -> Vec<i32> {
    let ws = width + 1;
    let mut s = vec![0i32; ((height + 1) * ws) as usize];
    for y in 0..height {
        let mut run = 0i32;
        for x in 0..width {
            run += i32::from(src[(y * width + x) as usize]);
            let up = s[(y * ws + (x + 1)) as usize];
            s[((y + 1) * ws + (x + 1)) as usize] = up + run;
        }
    }
    s
}

/// Same result as testing every offset when the offsets form a filled rectangle.
fn any_rect(src: &[u8], height: i32, width: i32, offs: &[(i32, i32)], fill: bool) -> Vec<u8> {
    let (mut a, mut b) = (offs[0].0, offs[0].0);
    let (mut c, mut d) = (offs[0].1, offs[0].1);
    for &(dy, dx) in offs {
        a = a.min(dy);
        b = b.max(dy);
        c = c.min(dx);
        d = d.max(dx);
    }
    let s = integral(src, height, width);
    let ws = width + 1;
    let mut out = vec![0u8; src.len()];
    for y in 0..height {
        let ya = y + a;
        let yb = y + b;
        let y0 = ya.max(0);
        let y1 = yb.min(height - 1);
        for x in 0..width {
            let xa = x + c;
            let xb = x + d;
            let at = (y * width + x) as usize;
            if fill && (ya < 0 || yb >= height || xa < 0 || xb >= width) {
                out[at] = 1;
                continue;
            }
            let x0 = xa.max(0);
            let x1 = xb.min(width - 1);
            if y0 > y1 || x0 > x1 {
                out[at] = 0;
                continue;
            }
            let n = s[((y1 + 1) * ws + x1 + 1) as usize]
                - s[(y0 * ws + x1 + 1) as usize]
                - s[((y1 + 1) * ws + x0) as usize]
                + s[(y0 * ws + x0) as usize];
            out[at] = u8::from(n > 0);
        }
    }
    out
}

fn parabola(k: i32, q: i32, f: &[f64], v: &[i32]) -> f64 {
    let vk = v[k as usize] as f64;
    let qf = q as f64;
    ((f[q as usize] + qf * qf) - (f[v[k as usize] as usize] + vk * vk)) / (2.0 * qf - 2.0 * vk)
}

/// Exact squared Euclidean distance to the nearest obstacle.
/// Cells outside the grid count as obstacle (Felzenszwalb and Huttenlocher).
fn sq_dist_to_obstacle(occ: &[u8], height: i32, width: i32) -> Vec<i32> {
    let ph = height + 2;
    let pw = width + 2;
    let inf = 1i32 << 28;
    let mut g = vec![0i32; (ph * pw) as usize];
    let obstacle = |y: i32, x: i32| -> bool {
        y == 0
            || y == ph - 1
            || x == 0
            || x == pw - 1
            || occ[((y - 1) * width + (x - 1)) as usize] != 0
    };
    for x in 0..pw {
        let mut d = inf;
        for y in 0..ph {
            d = if obstacle(y, x) { 0 } else { inf.min(d + 1) };
            g[(y * pw + x) as usize] = d;
        }
        d = inf;
        for y in (0..ph).rev() {
            d = if obstacle(y, x) { 0 } else { inf.min(d + 1) };
            let v = &mut g[(y * pw + x) as usize];
            *v = (*v).min(d);
        }
    }
    let mut out = vec![0i32; (height * width) as usize];
    let mut v = vec![0i32; pw as usize];
    let mut z = vec![0.0f64; (pw + 1) as usize];
    let mut f = vec![0.0f64; pw as usize];
    for y in 1..=height {
        let row = (y * pw) as usize;
        for q in 0..pw {
            let dist = g[row + q as usize] as f64;
            f[q as usize] = dist * dist;
        }
        let mut k = 0i32;
        v[0] = 0;
        z[0] = -1e30;
        z[1] = 1e30;
        for q in 1..pw {
            let mut s = parabola(k, q, &f, &v);
            while s <= z[k as usize] && k > 0 {
                k -= 1;
                s = parabola(k, q, &f, &v);
            }
            k += 1;
            v[k as usize] = q;
            z[k as usize] = s;
            z[(k + 1) as usize] = 1e30;
        }
        k = 0;
        for q in 1..=width {
            while z[(k + 1) as usize] < q as f64 {
                k += 1;
            }
            let vk = v[k as usize];
            let d2 = (q - vk) as f64 * (q - vk) as f64 + f[vk as usize];
            out[((y - 1) * width + (q - 1)) as usize] = if d2 > 2e9 { inf } else { d2 as i32 };
        }
    }
    out
}

fn try_push(
    h: i32,
    c: i32,
    n_cells: i32,
    valid: &[Vec<u8>; 4],
    reach: &mut [Vec<u8>; 4],
    stack: &mut Vec<i32>,
) {
    let ui = c as usize;
    if valid[h as usize][ui] != 0 && reach[h as usize][ui] == 0 {
        reach[h as usize][ui] = 1;
        stack.push(h * n_cells + c);
    }
}

impl Space {
    /// Configuration space for one occupancy map.
    ///
    /// `ok` is false when `dock` is outside the grid or the robot cannot turn there.
    pub fn build(
        occ: &[u8],
        height: i32,
        width: i32,
        dock_y: i32,
        dock_x: i32,
        params: &Params,
    ) -> Self {
        let n = (height * width) as usize;
        let empty = || vec![0u8; n];
        let mut valid: [Vec<u8>; 4] = std::array::from_fn(|_| Vec::new());
        let mut reach: [Vec<u8>; 4] = std::array::from_fn(|_| vec![0u8; n]);
        for h in 0..4 {
            let mut grid = any_rect(occ, height, width, &footprint_offsets(params, h), true);
            for v in &mut grid {
                *v = u8::from(*v == 0);
            }
            valid[h as usize] = grid;
        }
        // Turning room: no obstacle within the swept radius.
        let r = sweep_r(params);
        let r2 = r * r;
        let d2 = sq_dist_to_obstacle(occ, height, width);
        let turnable: Vec<u8> = d2.iter().map(|&d| u8::from(d as f64 > r2)).collect();
        let dock_in = dock_y >= 0 && dock_x >= 0 && dock_y < height && dock_x < width;
        let dock = if dock_in { dock_y * width + dock_x } else { 0 };
        let ok = dock_in && turnable[dock as usize] != 0;
        let mut nav = empty();
        let mut cleanable = empty();
        if !ok {
            return Self {
                height,
                width,
                valid,
                reach,
                turnable,
                nav,
                cleanable,
                ok,
            };
        }
        // Flood fill over (heading, cell). The robot translates inside one
        // heading and changes heading only where the turning disc is clear.
        let n_cells = height * width;
        let mut stack = Vec::new();
        for h in 0..4 {
            try_push(h, dock, n_cells, &valid, &mut reach, &mut stack);
        }
        while let Some(s) = stack.pop() {
            let h = s / n_cells;
            let c = s % n_cells;
            let y = c / width;
            let x = c % width;
            if y > 0 {
                try_push(h, c - width, n_cells, &valid, &mut reach, &mut stack);
            }
            if y < height - 1 {
                try_push(h, c + width, n_cells, &valid, &mut reach, &mut stack);
            }
            if x > 0 {
                try_push(h, c - 1, n_cells, &valid, &mut reach, &mut stack);
            }
            if x < width - 1 {
                try_push(h, c + 1, n_cells, &valid, &mut reach, &mut stack);
            }
            if turnable[c as usize] != 0 {
                for k in 0..4 {
                    try_push(k, c, n_cells, &valid, &mut reach, &mut stack);
                }
            }
        }
        for h in 0..4 {
            for (cell, nav_cell) in nav.iter_mut().enumerate() {
                *nav_cell |= reach[h as usize][cell];
            }
            let neg: Vec<(i32, i32)> = head_offsets(params, h)
                .into_iter()
                .map(|(dy, dx)| (-dy, -dx))
                .collect();
            let covered = any_rect(&reach[h as usize], height, width, &neg, false);
            for (cell, clean) in cleanable.iter_mut().enumerate() {
                *clean |= covered[cell];
            }
        }
        Self {
            height,
            width,
            valid,
            reach,
            turnable,
            nav,
            cleanable,
            ok,
        }
    }
}

/// 4-connected shortest path length through `mask`. The destination itself
/// does not have to be in the mask. Returns -1 when it cannot be reached.
fn geo_dist(mask: &[u8], height: i32, width: i32, sy: i32, sx: i32, dy: i32, dx: i32) -> i32 {
    if sy == dy && sx == dx {
        return 0;
    }
    let mut dist = vec![-1i32; mask.len()];
    let mut q = VecDeque::new();
    let src = (sy * width + sx) as usize;
    let dst = dy * width + dx;
    dist[src] = 0;
    q.push_back(src as i32);
    while let Some(c) = q.pop_front() {
        let y = c / width;
        let x = c % width;
        let step = dist[c as usize] + 1;
        let nbs = [
            if y > 0 { c - width } else { -1 },
            if y < height - 1 { c + width } else { -1 },
            if x > 0 { c - 1 } else { -1 },
            if x < width - 1 { c + 1 } else { -1 },
        ];
        for n in nbs {
            if n < 0 {
                continue;
            }
            if n == dst {
                return step;
            }
            if mask[n as usize] != 0 && dist[n as usize] < 0 {
                dist[n as usize] = step;
                q.push_back(n);
            }
        }
    }
    -1
}

fn stroke_time(n: i32, careful: bool, params: &Params) -> f64 {
    let slow = if careful { n.min(params.creep) } else { 0 };
    ((n - slow) as f64 + slow as f64 / params.careful_speed_factor) * params.cell_m / params.v_mps
}

fn overhead(params: &Params) -> f64 {
    180.0 / params.turn_dps + params.stop_start_s
}

/// Floor within `edge_cells` (Manhattan) of an obstacle.
fn edge_zone(occ: &[u8], height: i32, width: i32, params: &Params) -> Vec<u8> {
    let mut cur = occ.to_vec();
    for _ in 0..params.edge_cells {
        let mut nxt = cur.clone();
        for y in 0..height {
            for x in 0..width {
                let c = (y * width + x) as usize;
                if cur[c] != 0 {
                    continue;
                }
                let hit = (y > 0 && cur[c - width as usize] != 0)
                    || (y + 1 < height && cur[c + width as usize] != 0)
                    || (x > 0 && cur[c - 1] != 0)
                    || (x + 1 < width && cur[c + 1] != 0);
                if hit {
                    nxt[c] = 1;
                }
            }
        }
        cur = nxt;
    }
    for i in 0..cur.len() {
        cur[i] = u8::from(cur[i] != 0 && occ[i] == 0);
    }
    cur
}

/// 8-connected components, numbered from 1 in raster order of the first cell.
fn label8(mask: &[u8], height: i32, width: i32) -> (Vec<i32>, Vec<Region>) {
    let mut lab = vec![0i32; mask.len()];
    let mut regs = Vec::new();
    let mut stack = Vec::new();
    let n = height * width;
    for s in 0..n {
        let su = s as usize;
        if mask[su] == 0 || lab[su] != 0 {
            continue;
        }
        let id = regs.len() as i32 + 1;
        let mut region = Region {
            size: 0,
            bbox: Box {
                y0: s / width,
                y1: s / width,
                x0: s % width,
                x1: s % width,
            },
        };
        lab[su] = id;
        stack.push(s);
        while let Some(c) = stack.pop() {
            let y = c / width;
            let x = c % width;
            region.size += 1;
            region.bbox.y0 = region.bbox.y0.min(y);
            region.bbox.y1 = region.bbox.y1.max(y);
            region.bbox.x0 = region.bbox.x0.min(x);
            region.bbox.x1 = region.bbox.x1.max(x);
            for ddy in -1..=1 {
                for ddx in -1..=1 {
                    let yy = y + ddy;
                    let xx = x + ddx;
                    if yy < 0 || yy >= height || xx < 0 || xx >= width {
                        continue;
                    }
                    let ni = (yy * width + xx) as usize;
                    if mask[ni] != 0 && lab[ni] == 0 {
                        lab[ni] = id;
                        stack.push(yy * width + xx);
                    }
                }
            }
        }
        regs.push(region);
    }
    (lab, regs)
}

fn in_run(g: &[i32], y: i32, x: i32, height: i32, width: i32) -> bool {
    y >= 0 && y < height && x >= 0 && x < width && g[(y * width + x) as usize] > 0
}

/// Greedy strokes for one gap, best weighted floor per second first.
/// `weights` is full-size and positive on the gap's cells.
fn plan_gap(space: &Space, weights: &[f32], bbox: Box, params: &Params) -> (Vec<Stroke>, f64) {
    let height = space.height;
    let width = space.width;
    let m = params.window_margin;
    let y0 = 0.max(bbox.y0 - m);
    let y1 = height.min(bbox.y1 + 1 + m);
    let x0 = 0.max(bbox.x0 - m);
    let x1 = width.min(bbox.x1 + 1 + m);
    let h_ = y1 - y0;
    let w_ = x1 - x0;
    let wn = (h_ * w_) as usize;
    let mut k = vec![0.0f32; wn];
    let mut present = vec![0u8; wn];
    for y in 0..h_ {
        for x in 0..w_ {
            let at = (y * w_ + x) as usize;
            k[at] = weights[((y + y0) * width + (x + x0)) as usize];
            present[at] = u8::from(k[at] > 0.0);
        }
    }
    let mut strokes = Vec::new();
    let mut gain = 0.0f64;
    let mut g = vec![0i32; wn];
    for _ in 0..params.max_strokes_per_gap {
        let mut have = false;
        let mut best_rate = 0.0f64;
        let mut best_got = 0.0f64;
        let mut best_st = Stroke {
            h: 0,
            y: 0,
            x: 0,
            n: 0,
        };
        let mut best_box = Box {
            y0: 0,
            y1: -1,
            x0: 0,
            x1: -1,
        };
        let summed = integral(&present, h_, w_);
        let ws = w_ + 1;
        for h in 0..4 {
            // Gap cells under the head at each pose, as a box sum over the window.
            let ho = head_offsets(params, h);
            let (mut a_, mut b_) = (ho[0].0, ho[0].0);
            let (mut c_, mut d_) = (ho[0].1, ho[0].1);
            for &(dy, dx) in &ho {
                a_ = a_.min(dy);
                b_ = b_.max(dy);
                c_ = c_.min(dx);
                d_ = d_.max(dx);
            }
            for y in 0..h_ {
                let ya = (y + a_).max(0);
                let yb = (y + b_).min(h_ - 1);
                for x in 0..w_ {
                    let xa = (x + c_).max(0);
                    let xb = (x + d_).min(w_ - 1);
                    let at = (y * w_ + x) as usize;
                    g[at] = if ya > yb || xa > xb {
                        0
                    } else {
                        summed[((yb + 1) * ws + xb + 1) as usize]
                            - summed[(ya * ws + xb + 1) as usize]
                            - summed[((yb + 1) * ws + xa) as usize]
                            + summed[(ya * ws + xa) as usize]
                    };
                }
            }
            let mut gmax = 0i32;
            let mut arg = 0i32;
            for y in 0..h_ {
                for x in 0..w_ {
                    let at = (y * w_ + x) as usize;
                    if space.reach[h as usize][((y + y0) * width + (x + x0)) as usize] == 0 {
                        g[at] = 0;
                    }
                    if g[at] > gmax {
                        gmax = g[at];
                        arg = y * w_ + x;
                    }
                }
            }
            if gmax < 2 {
                continue;
            }
            let py = arg / w_;
            let px = arg % w_;
            let (dy, dx) = FWD[h as usize];
            let mut a = 0i32;
            let mut b = 0i32;
            while in_run(&g, py - (a + 1) * dy, px - (a + 1) * dx, h_, w_) {
                a += 1;
            }
            while in_run(&g, py + (b + 1) * dy, px + (b + 1) * dx, h_, w_) {
                b += 1;
            }
            let sy = py - a * dy + y0;
            let sx = px - a * dx + x0;
            let n = a + b;
            let sb = stroke_box(params, h, sy, sx, n);
            let wb = Box {
                y0: 0.max(sb.y0 - y0),
                y1: (h_ - 1).min(sb.y1 - y0),
                x0: 0.max(sb.x0 - x0),
                x1: (w_ - 1).min(sb.x1 - x0),
            };
            let mut got = 0.0f64;
            if wb.y0 <= wb.y1 && wb.x0 <= wb.x1 {
                for y in wb.y0..=wb.y1 {
                    for x in wb.x0..=wb.x1 {
                        got += f64::from(k[(y * w_ + x) as usize]);
                    }
                }
            }
            let rate = got / (stroke_time(n, true, params) + overhead(params));
            if got > 0.0 && (!have || rate > best_rate) {
                have = true;
                best_rate = rate;
                best_got = got;
                best_st = Stroke { h, y: sy, x: sx, n };
                best_box = wb;
            }
        }
        if !have {
            break;
        }
        if best_box.y0 <= best_box.y1 && best_box.x0 <= best_box.x1 {
            for y in best_box.y0..=best_box.y1 {
                for x in best_box.x0..=best_box.x1 {
                    let at = (y * w_ + x) as usize;
                    k[at] = 0.0;
                    present[at] = 0;
                }
            }
        }
        let left: i32 = present.iter().map(|&v| i32::from(v)).sum();
        gain += best_got;
        strokes.push(best_st);
        if left < 3 {
            break;
        }
    }
    (strokes, gain)
}

/// Plan a revisit pass.
///
/// `main_rate < 0` derives the rate from covered cells divided by `elapsed_s`.
/// Gaps come back in visiting order.
#[allow(clippy::too_many_arguments)]
pub fn plan_revisit(
    occ: &[u8],
    covered: &[u8],
    height: i32,
    width: i32,
    mut pos_y: i32,
    mut pos_x: i32,
    dock_y: i32,
    dock_x: i32,
    params: &Params,
    elapsed_s: f64,
    mut main_rate: f64,
    space: Option<&Space>,
) -> Vec<Gap> {
    let owned;
    let sp = match space {
        Some(s) => s,
        None => {
            owned = Space::build(occ, height, width, dock_y, dock_x, params);
            &owned
        }
    };
    if !sp.ok {
        return Vec::new();
    }
    if main_rate < 0.0 {
        let n_cov: i64 = covered.iter().map(|&v| i64::from(v)).sum();
        main_rate = if elapsed_s > 0.0 {
            n_cov as f64 / elapsed_s
        } else {
            0.0
        };
    }
    let near = edge_zone(occ, height, width, params);
    let n = (height * width) as usize;
    let mut missed = vec![0u8; n];
    for i in 0..n {
        missed[i] = u8::from(sp.cleanable[i] != 0 && covered[i] == 0);
    }
    let (lab, regs) = label8(&missed, height, width);
    let mut ids = Vec::new();
    for (i, region) in regs.iter().enumerate() {
        if region.size >= params.min_gap_cells {
            ids.push(i as i32 + 1);
        }
    }
    let mut done = covered.to_vec();
    let mut t = elapsed_s;
    let mut w = vec![0.0f32; n];
    let mut out = Vec::new();
    while !ids.is_empty() {
        let mut best = 0usize;
        let mut best_d = f64::INFINITY;
        for (k, &id) in ids.iter().enumerate() {
            let b = regs[(id - 1) as usize].bbox;
            let cy = (b.y0 + b.y1 + 1) as f64 / 2.0;
            let cx = (b.x0 + b.x1 + 1) as f64 / 2.0;
            let d = (cy - pos_y as f64).abs() + (cx - pos_x as f64).abs();
            if d < best_d {
                best_d = d;
                best = k;
            }
        }
        let id = ids.remove(best);
        let bb = regs[(id - 1) as usize].bbox;
        let mut rec = Gap {
            action: Action::Unreachable,
            strokes: Vec::new(),
            est_s: 0.0,
            area_cells: 0,
            edge_cells: 0,
        };
        for y in bb.y0..=bb.y1 {
            for x in bb.x0..=bb.x1 {
                let c = (y * width + x) as usize;
                let in_gap = lab[c] == id && done[c] == 0;
                w[c] = if in_gap {
                    if near[c] != 0 {
                        params.edge_weight as f32
                    } else {
                        1.0
                    }
                } else {
                    0.0
                };
                if in_gap {
                    rec.area_cells += 1;
                    if near[c] != 0 {
                        rec.edge_cells += 1;
                    }
                }
            }
        }
        if rec.area_cells >= params.min_gap_cells {
            let (strokes, gain) = plan_gap(sp, &w, bb, params);
            rec.strokes = strokes;
            if !rec.strokes.is_empty() {
                let first = rec.strokes[0];
                let d = geo_dist(&sp.nav, height, width, pos_y, pos_x, first.y, first.x);
                if d >= 0 {
                    let mut sum = 0.0;
                    for s in &rec.strokes {
                        sum += stroke_time(s.n, true, params) + overhead(params);
                    }
                    let est = d as f64 * params.cell_m / params.v_mps + sum;
                    let last = *rec.strokes.last().unwrap();
                    let home = ((last.y - dock_y).abs() + (last.x - dock_x).abs()) as f64
                        * params.cell_m
                        / params.v_mps;
                    rec.est_s = est;
                    if gain / est < params.tau * main_rate {
                        rec.action = Action::Skip;
                    } else if params.battery_aware && t + est + home > 0.95 * params.runtime_s {
                        rec.action = Action::NoBattery;
                    } else {
                        rec.action = Action::Clean;
                        for s in &rec.strokes {
                            let sb = stroke_box(params, s.h, s.y, s.x, s.n);
                            let y_lo = sb.y0.max(0);
                            let y_hi = sb.y1.min(height - 1);
                            let x_lo = sb.x0.max(0);
                            let x_hi = sb.x1.min(width - 1);
                            if y_lo <= y_hi && x_lo <= x_hi {
                                for y in y_lo..=y_hi {
                                    for x in x_lo..=x_hi {
                                        done[(y * width + x) as usize] = 1;
                                    }
                                }
                            }
                        }
                        let (dy, dx) = FWD[last.h as usize];
                        pos_y = last.y + last.n * dy;
                        pos_x = last.x + last.n * dx;
                        t += est;
                    }
                }
            }
            out.push(rec);
        }
        for y in bb.y0..=bb.y1 {
            for x in bb.x0..=bb.x1 {
                w[(y * width + x) as usize] = 0.0;
            }
        }
    }
    out
}
