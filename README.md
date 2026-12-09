# Gap revisit: making a floor robot go back for what it knows it missed

Reviewers of the Matic robot report that the app shows which floor was
missed, but the robot does not go back for it. This project is a planner that
does go back, and a simulator of a Matic-sized robot to measure what that
costs.

![A simulated clean, then the revisit pass](figures/revisit.gif)

*One simulated home. Light blue is floor cleaned, orange is floor missed, blue
lines are revisit strokes. For clarity the revisit runs once at the end here;
the default also revisits each room before leaving it.*

In 100 simulated homes, planning only from the robot's own imperfect maps:

- The revisit pass cleans as much floor as running the whole clean twice
  (98.7% both) and more of the edges and corners (95.6% vs 94.5%).
- It adds 26% to the clean, against 96% for a full redo, and fits in one
  battery charge in 99% of homes. A full redo needs a recharge in 95%.
- At Matic's stated 1.5 cm map precision, the Rust planner builds its map
  and plans a whole home in about 20 ms on one laptop core. Rust, C++ and
  Python return identical plans.

![Trade-off](figures/tradeoff.png)

## How it maps to the robot

| Robot factor | How the simulator uses it | Source |
|---|---|---|
| Body 27.9 × 23.9 cm, cleaning head 10.4 cm in front | Footprint and where the robot can drive; only the head cleans | Product page |
| Turning in place | Allowed only where the 25.5 cm swept disc is clear; elsewhere it drives in and backs out | Derived from the dimensions |
| Camera-based mapping | The map updates only for floor in line of sight, within a range and a field of view | Range and field of view assumed, both swept |
| Map precision ~1.5 cm | Simulated at 3 cm; planner speed also measured at 1.5 cm | TechCrunch, 2023 |
| Position tracking | 20% of strokes logged 3 cm off, so the planner works from what it believes | Assumed, swept |
| Battery, 2.5 h vacuuming | Hard budget with a 5% reserve; gaps that would break it are declined | Product page |
| Edges first, then open floor | Same cleaning order in the simulated main pass | Release notes, Stable 175 |
| Speed | Calibrated so the baseline matches the measured 0.52 m²/min | Vacuum Wars |
| Mopping, rugs, under-furniture height, debris | Not modelled | |

The planner is a standalone function, in Rust, C++, and Python. It takes the
two grids a mapping robot already has and returns strokes:

```rust
use gap_revisit::{plan_revisit, Action, Params, Space};   // std only, no dependencies

let params = Params::default();
let space = Space::build(&occupancy, h, w, dock_y, dock_x, &params);
let plan = plan_revisit(&occupancy, &covered, h, w, pos_y, pos_x, dock_y, dock_x,
                        &params, elapsed_s, -1.0, Some(&space));
for gap in &plan {
    gap.action;    // Clean, Skip, NoBattery or Unreachable
    gap.strokes;   // Stroke { h, y, x, n }: heading, start cell, cells forward
}
```

Both compiled ports return exactly the plan the Python reference returns: same
gaps, same order, same strokes, on 60 end-of-clean states
(`tests/test_rust_parity.py`, `tests/test_cpp_parity.py`). At Matic's stated
1.5 cm map precision, where the Python reference does not run, Rust and C++
are checked against each other and give identical plans
(`tests/test_port_parity.py`). At that precision:

| Step | Rust, 1.5 cm | C++, 1.5 cm |
|---|---|---|
| Build configuration space and reachability | 7.2 ms | 13.5 ms |
| Plan the revisit pass for a whole home | 13.1 ms | 16.2 ms |

Medians over 8 homes on one core of an Apple-silicon MacBook (a ninth home's
dock had no room to turn at 1.5 cm). The Rust port has had more tuning than
the C++ one (see below), so the gap says more about effort spent than about
the languages. `python bench_latency.py --homes 9` reproduces the table;
full results in [`results/latency.md`](results/latency.md).

It also produces a missed-area report: every patch left behind, with a
reason and, where there is one, something the owner can do about it.

![Report](figures/report_example.png)

## Why this problem

| What was reported | Source | Still open on 8 Dec 2026? |
|---|---|---|
| "Even when the app recognizes a missed area, the robot doesn't return to clean it." Corners and baseboards left dirty. | [RTINGS review](https://www.rtings.com/robot-vacuum/reviews/matic/robot), 1 Apr 2026 | Yes. No release through Stable 187 (7 Dec 2026) adds an automatic return. The closest are user-triggered: "Redo last clean" (Stable 172) and "clean it again" (Stable 178). [Release notes](https://maticrobots.com/blog/matic-release-notes), [tracker](https://keepingupwithmatic.com/release-notes/) |
| Slow: 0.52 m²/min against a 0.75 average; 227 minutes for a one-hour floor plan. | [Vacuum Wars](https://vacuumwars.com/matic-robot-vacuum-review/), updated 16 Sep 2026 | Partly. Since then: up to 6% faster (Stable 174), up to 3% faster (Stable 179). |
| Edges and corners weak. | RTINGS; [Just A Dad Approved](https://justadadapproved.com/product/matic-robot-vacuum/), 19 Nov 2026 | Being worked on weekly: +4% perimeter (Stable 177), 40% fewer wall bumps (Stable 184). |
| Stains treated as obstacles. | RTINGS | Partly: point-and-say "clean this stain" (Stable 175). Not automatic. Out of scope here. |

The robot is already criticised for taking too long, and a second full pass
does not fit in one charge, so the question is how much missed floor can be
recovered per extra minute, without a recharge.

## What the robot is allowed to know

The first version of this project gave the planner the true coverage map and
told it the moment clutter was picked up. A real robot has neither. This
version plans only from:

- Its own map. When someone picks up a sock, the map keeps the sock until
  the spot is within 3 m with a clear line of sight. The cameras see all
  round by default; forward-facing views of 180° and 90° are tested below.
- Its own record of where it cleaned. Each stroke is logged where the robot
  thinks it was, which is off by 3 cm in either axis 20% of the time. Some real
  gaps are therefore invisible to it, and some gaps it chases are not there.
- Its own battery. It holds back enough charge for the rooms still to do
  and the drive home, plus 5%, and declines any gap that would break that.

Results are always scored against the true floor, which the planner never sees.

## The planner

1. After each room, compare the believed coverage with the floor the head could
   physically reach from some pose. What is left is the gap list.
2. Drop gaps under 54 cm². Label the rest by connected region.
3. For each gap, pick strokes greedily by floor recovered per second, across all
   four headings. A sliver gets one pass along its length; a corner gets a
   head-first approach, creeping over the last 30 cm.
4. Skip a gap when recovering it would be slower than τ × the rate of the main
   pass so far, or when the battery reserve would be broken.
5. Do this before leaving the room, when the trip is short, then once more at
   the end of the run.
6. Re-check clutter before docking. Anything on today's map that is not on
   the stored home map is probably clutter. Drive to where each one can be
   seen, look again, and clean the floor if it is now clear.

Every gap ends as cleaned, skipped, out of battery, or unreachable. Those are
things the app could tell the owner in place of a silent missed patch.

![Example home](figures/example_home.png)

## What is modelled

All constants are in [`sim/config.py`](sim/config.py), each marked PUBLISHED or ASSUMED.

### Published and used as-is

- Body 27.9 × 23.9 cm; cleaning head 10.4 × 23.9 cm, in front of the body
  ([product page](https://maticrobots.com/product)). On the 3 cm grid: 9 × 8 and 3 × 8 cells.
- Only the head cleans. The body is longer than the head is wide, so the floor
  behind a lane's starting point is not reached by one wall-following lap. The
  planner runs a second lap on those walls, because of those dimensions.
- The robot turns in place only where its swept disc (25.5 cm radius, set by the
  front corners of the head) is clear. Elsewhere it drives straight in and backs
  out. That is what makes chair legs and 15-30 cm gaps behind furniture hard.
- Cleaning order: edges first, then open floor (Stable 175).
- Runtime 2.5 hours vacuuming (product page FAQ), used as the battery budget.

### Assumed, and stress-tested below

- Drive speed 0.30 m/s, turn rate 90°/s, 1 s to stop and start. Absolute minutes
  are then rescaled by one factor (2.66) so the baseline reproduces Vacuum Wars'
  0.52 m²/min. `analyze.py` recomputes the factor and fails if it drifts.
- Why floor gets missed: the robot stops 3-6 cm short of the obstacle ahead
  (corners), holds 3 cm off a wall on an edge run (baseboards), or a lane drifts
  sideways by 3 cm (slivers). Each has a probability.
- Position error and sensing range, as described above.
- Clutter: 2-5 objects of 30-60 cm per home; 70% are picked up, each after a
  random room is finished.
- Homes: 100 generated floor plans, 33-74 m² cleanable, 3-7 rooms, with beds,
  sofas and cabinets (sometimes pulled 15 or 30 cm off the wall), dining tables
  with four chairs on real leg spacing, plant pots and baskets.

## The Rust and C++ ports

`rust/` is the planner as a library and a CLI, with no dependencies beyond the
Rust standard library. `cargo test` runs its own tests on small hand-built
rooms (empty plan when nothing is missed, skip and battery decisions, a dock
with no room to turn, determinism) and a doc example.

`cpp/gap_revisit.hpp` is the same planner and the geometry it needs, under
500 lines, header-only C++17:

```cpp
#include "gap_revisit.hpp"

auto plan = gap_revisit::plan_revisit(occupancy, covered, H, W,
                                      pos_y, pos_x, dock_y, dock_x);
for (const auto& gap : plan) {
  gap.action;    // Clean, Skip, NoBattery or Unreachable
  gap.strokes;   // {heading, y, x, cells_forward}
}
```

Both CLIs read the same problem file and print a plan in the same text form,
which is how the parity tests compare them. `sim/revisit.py` stays as the
readable reference; the ports mirror it closely enough that the three can be
diffed.

| Step | Python, 3 cm | C++, 3 cm | Rust, 3 cm |
|---|---|---|---|
| Build configuration space and reachability | 5.6 ms | 3.4 ms | 1.9 ms |
| Plan the revisit pass for a whole home | 221 ms | 3.7 ms | 3.2 ms |

Medians over 9 homes on one Apple-silicon MacBook core (C++ with Apple clang
-O2, Rust with `--release`); full table in `results/latency.md`.

The first C++ port was a direct translation and was slower than NumPy at
building the configuration space (29 ms against 7 ms): NumPy's whole-array
operations beat per-offset loops. Three changes fixed it without changing a
single output, and the Rust port uses the same three:

- Footprint collision checks use a summed-area table: one pass over the map,
  whatever the footprint size.
- Turning room uses an exact squared distance transform in place of testing
  every cell of the swept disc.
- Scoring a candidate stroke uses a box sum over the gap window.

In an earlier measurement on an x86 desktop core, at 1.5 cm, that took the
configuration space from 455 ms to 19 ms and planning from 293 ms to 39 ms.

The Rust port then went further. Its first version was 1.2-1.4× slower than
C++ on the MacBook, mostly from per-cell bounds checks and index arithmetic.
Working on whole rows of a grid at a time lets the compiler drop those checks
and vectorise. The shortest-path search, run once per gap, also reuses its
buffers and pads the grid with a blocked border so neighbours need no edge
checks. Both changes left every plan unchanged (the parity tests pass), and
the C++ port could take the same two.
The 1.5 cm rows measure speed only: they use the same
homes upsampled 2×, with the robot at 19 × 16 cells and a 7-cell head.

## The missed-area report

`sim/report.py` turns the end of a clean into plain data an app can show. It
uses only what the robot has: the stored home map, today's map, and its own
record of where it cleaned.

| Reason | What the owner is told |
|---|---|
| `blocked_by_object` | "Pick up the object at (0.8 m, 6.0 m) and this floor can be cleaned." |
| `too_narrow` | "About 15 cm wide; the robot needs 24 cm. Moving the furniture 11 cm would open it." |
| `no_access` | "Furniture leaves the robot no way in to this spot." |
| `battery` | "Not enough charge left. It will be done first on the next clean." |
| `queued` | "Will be done first on the next clean." |
| `not_worth_time` | "Small patch. It will be picked up on the next clean." |

Clutter is told apart from furniture by comparing today's map with the stored
one. Gap widths come from a distance transform of the map. An example is in
[`results/report_example.json`](results/report_example.json), and
`python make_report.py --seed N` writes one for any home.

Matic's cleaning history already says why a clean stopped. The report says
why each patch was left.

## Results

100 homes, mean with 95% bootstrap interval over homes. Full table in
[`results/summary.md`](results/summary.md); raw rows in `results/main.csv`.

| Planner | Coverage | Edge-zone coverage | Extra time | Minutes (calibrated) | Homes needing a recharge |
|---|---|---|---|---|---|
| Baseline, no revisit | 96.17% (95.95-96.37) | 87.2% | 0 | 104 | 0% |
| Redo the whole clean | 98.69% (98.56-98.81) | 94.5% | +96.5% | 204 | 95% |
| Gap revisit, τ = 0.2 | 98.02% (97.89-98.14) | 92.8% | +13.5% | 117 | 0% |
| Gap revisit, τ = 0.1 | 98.69% (98.51-98.85) | 95.6% | +26.0% | 129 | 1% |
| Gap revisit, τ = 0.05 | 98.75% (98.57-98.92) | 96.0% | +29.3% | 132 | 2% |

"Edge zone" is cleanable floor within 9 cm of a wall or furniture. Below
τ = 0.1 there is little left to gain: the battery reserve, not the threshold,
is what stops the robot.

### What each real-world constraint costs

All at τ = 0.05, changing one thing at a time.

| Version | Coverage | Edge zone | Extra time | Recharge | Freed floor cleaned |
|---|---|---|---|---|---|
| Idealised (version 1: perfect knowledge, no battery limit) | 99.70% | 98.1% | +26.5% | 20% | 100% |
| Default: own maps, battery limit, clutter re-check | 98.75% | 96.0% | +29.3% | 2% | 59% |
| Default but perfect knowledge | 99.28% | 97.4% | +25.5% | 1% | 75% |
| Default but no battery limit | 99.38% | 97.7% | +36.6% | 37% | 90% |
| Default but no clutter re-check | 98.51% | 95.8% | +27.6% | 2% | 39% |
| Default but edges not weighted | 98.76% | 95.7% | +27.9% | 2% | 65% |

- Realism costs about one point of coverage (99.70% to 98.75%), split
  roughly evenly between imperfect knowledge and the battery limit.
- The battery limit is worth it. Dropping it buys 0.6 points and sends 37%
  of homes to a mid-run recharge.
- The clutter re-check works. Floor under picked-up clutter that gets
  cleaned goes from 39% to 59% for under 2 points of time.
- Edge weighting did nothing measurable, although it was expected to help.
  It stays in as a parameter, but this evidence does not justify shipping it.
- A third of what is still missed cannot be planned away. Of the 0.73 m²
  left per home, 0.23 m² is floor the robot believes it cleaned. Only better
  position tracking fixes that.

Two ideas from version 1 were also measured and did little: choosing each
room's lane direction to minimise turns saved 1.3% of time, and revisiting per
room rather than once at the end saved about 2 points. Those results are in
`results/v1/`.

## Does it survive different assumptions?

![Sensitivity](figures/sensitivity.png)

40 homes per row, τ = 0.05. Edge-zone coverage after revisit stays between 92%
and 98% across every setting. The two that hurt most are doubling the miss
rates (92.4%) and a slow 45°/s turn rate (94.5%), where each short revisit
stroke costs more and the battery runs out sooner. Sensing range and camera
field of view barely matter once the clutter re-check is on: with only 90° of
forward view, edge-zone coverage is unchanged at 96.6%, because the re-check
drives to each old clutter spot and turns to face it.

## Limits

- The baseline is not Matic's planner. It is a standard edges-then-lanes
  planner with Matic's dimensions. This project has no access to Matic's software, so no
  number here is a claim about what Matic's robot would gain.
- The miss, position-error and sensing models are assumed, not fitted to
  robot logs. The sensitivity study covers a wide range, but the real
  distribution of gaps could look different, and that changes the cost.
- Grid world, four headings. The model has no arcs, wheel slip, carpet,
  rugs, mopping, or furniture the robot can drive under. Transit cost is a shortest-path length. The grid is 3 cm; Matic's
  stated map precision is about 1.5 cm, which would be four times the cells.
- Latency was measured on a laptop core, not on the robot's processor.
- The 1.5 cm timings are for speed only. The benchmark and all coverage
  numbers were run at 3 cm.
- The report's hints are geometric. "Move the furniture 11 cm" assumes the
  thing in the way can be moved; the map does not know a wall from a wardrobe.
- Coverage is not cleanliness. The model counts floor the head passed over.
  It says nothing about pickup, which is a separate complaint in the reviews.
- Stains and pet hair are not addressed.

## Next steps, with real data

1. Replace the assumed miss and position-error models with ones fitted to logs.
2. Use the robot's own debris detection as the value of a gap, so τ trades
   minutes against dirt, not against area.
3. Carry skipped and out-of-battery gaps into the next scheduled clean and do
   them first.

## Run it

```
pip install -r requirements.txt
cargo test --manifest-path rust/Cargo.toml   # native Rust tests
python -m pytest -q           # full suite, including C++ and Rust parity (needs g++ and cargo)
python -m pytest -q tests/test_rust_parity.py   # Rust/Python parity, 60 cases
python run_benchmark.py       # 100 homes, about 12 minutes on 2 cores
python analyze.py             # tables and figures
python bench_latency.py       # planner timing, Python, C++ and Rust
python make_report.py --seed 0   # missed-area report for one home
python make_animation.py      # the animation at the top

cmake -S cpp -B cpp/build && cmake --build cpp/build   # or let the tests build it
```

Everything is seeded: the same command gives the same numbers.

## Layout

```
rust/             the planner in Rust, library, CLI and native tests
cpp/gap_revisit.hpp  the planner in C++17, header-only
cpp/cli.cpp       reads a problem file, prints the plan, times it
sim/revisit.py    the planner in Python (reference); needs only config.py and geometry.py
sim/report.py     missed-area report with reason codes
sim/config.py     constants, each marked PUBLISHED or ASSUMED
sim/geometry.py   footprints, configuration spaces, reachability
sim/world.py      home generator
sim/planner.py    the simulated run: edge pass, lanes, beliefs, battery
run_benchmark.py  main benchmark and sensitivity study
analyze.py        summary table and figures
bench_latency.py  planner timing, Python, C++ and Rust
make_report.py    example report
make_animation.py the animation at the top
tests/            invariants, C++/Python and Rust/Python parity, Rust/C++ parity at 1.5 cm
results/v1/       results of the first, idealised version
```

## Licence

MIT; see [LICENSE](LICENSE).
