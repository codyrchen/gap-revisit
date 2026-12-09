//! Read a planning problem and print the plan.
//!
//! ```text
//! gap_revisit problem.bin [repeats]
//! ```
//!
//! File layout (little-endian), same as `tests/cpp_io.py` writes for the C++ CLI:
//! int32 height, width; height*width bytes occupancy; height*width bytes covered;
//! int32 pos_y, pos_x, dock_y, dock_x; f64 elapsed_s; then the Params fields
//! in that same order.

use std::env;
use std::fs::File;
use std::io::{self, Read};
use std::process::ExitCode;
use std::time::Instant;

use gap_revisit::{Params, Space};

struct Reader {
    buf: Vec<u8>,
    i: usize,
}

impl Reader {
    fn open(path: &str) -> io::Result<Self> {
        let mut f = File::open(path)?;
        let mut buf = Vec::new();
        f.read_to_end(&mut buf)?;
        Ok(Self { buf, i: 0 })
    }

    fn take(&mut self, n: usize) -> Option<&[u8]> {
        let end = self.i.checked_add(n)?;
        if end > self.buf.len() {
            return None;
        }
        let s = &self.buf[self.i..end];
        self.i = end;
        Some(s)
    }

    fn i32(&mut self) -> Option<i32> {
        let b = self.take(4)?;
        Some(i32::from_le_bytes(b.try_into().ok()?))
    }

    fn f64(&mut self) -> Option<f64> {
        let b = self.take(8)?;
        Some(f64::from_le_bytes(b.try_into().ok()?))
    }

    fn bytes(&mut self, n: usize) -> Option<Vec<u8>> {
        Some(self.take(n)?.to_vec())
    }
}

fn main() -> ExitCode {
    let mut args = env::args();
    let argv0 = args.next().unwrap_or_else(|| "gap_revisit".to_string());
    let path = match args.next() {
        Some(p) => p,
        None => {
            eprintln!("usage: {argv0} problem.bin [repeats]");
            return ExitCode::from(2);
        }
    };
    let repeats: i32 = match args.next() {
        Some(s) => s.parse().unwrap_or(0),
        None => 1,
    };

    let mut r = match Reader::open(&path) {
        Ok(r) => r,
        Err(_) => {
            eprintln!("cannot open {path}");
            return ExitCode::from(2);
        }
    };

    let problem = (|| {
        let height = r.i32()?;
        let width = r.i32()?;
        if height < 0 || width < 0 {
            return None;
        }
        let n = (height as usize).checked_mul(width as usize)?;
        let occ = r.bytes(n)?;
        let cov = r.bytes(n)?;
        let pos_y = r.i32()?;
        let pos_x = r.i32()?;
        let dock_y = r.i32()?;
        let dock_x = r.i32()?;
        let elapsed = r.f64()?;
        let p = Params {
            cell_m: r.f64()?,
            v_mps: r.f64()?,
            turn_dps: r.f64()?,
            stop_start_s: r.f64()?,
            careful_speed_factor: r.f64()?,
            tau: r.f64()?,
            edge_weight: r.f64()?,
            runtime_s: r.f64()?,
            body_len: r.i32()?,
            width: r.i32()?,
            head_len: r.i32()?,
            creep: r.i32()?,
            min_gap_cells: r.i32()?,
            max_strokes_per_gap: r.i32()?,
            edge_cells: r.i32()?,
            window_margin: r.i32()?,
            battery_aware: r.i32()? != 0,
        };
        Some((
            height, width, occ, cov, pos_y, pos_x, dock_y, dock_x, elapsed, p,
        ))
    })();

    let (height, width, occ, cov, pos_y, pos_x, dock_y, dock_x, elapsed, params) = match problem {
        Some(v) => v,
        None => {
            eprintln!("truncated problem file");
            return ExitCode::from(2);
        }
    };

    let mut best_space = 1e9f64;
    let mut best_plan = 1e9f64;
    let mut plan = Vec::new();
    let mut ok = true;
    for _ in 0..repeats {
        let t0 = Instant::now();
        let space = Space::build(&occ, height, width, dock_y, dock_x, &params);
        let t1 = Instant::now();
        plan = gap_revisit::plan_revisit(
            &occ,
            &cov,
            height,
            width,
            pos_y,
            pos_x,
            dock_y,
            dock_x,
            &params,
            elapsed,
            -1.0,
            Some(&space),
        );
        let t2 = Instant::now();
        ok = space.ok;
        best_space = best_space.min(t1.duration_since(t0).as_secs_f64() * 1e3);
        best_plan = best_plan.min(t2.duration_since(t1).as_secs_f64() * 1e3);
    }
    if !ok {
        eprintln!("dock has no room to turn");
        return ExitCode::from(3);
    }
    for gap in &plan {
        print!(
            "{} {} {} {:.17} {}",
            gap.action.name(),
            gap.area_cells,
            gap.edge_cells,
            gap.est_s,
            gap.strokes.len()
        );
        for s in &gap.strokes {
            print!(" {} {} {} {}", s.h, s.y, s.x, s.n);
        }
        println!();
    }
    eprintln!("space_ms {best_space:.3} plan_ms {best_plan:.3}");
    ExitCode::SUCCESS
}
