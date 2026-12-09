// Reads a planning problem from a binary file, prints the plan, and times it.
//   gap_revisit_cli problem.bin [repeats]
// File layout (little-endian): int32 H, W; H*W bytes occupancy; H*W bytes covered;
// int32 pos_y, pos_x, dock_y, dock_x; double elapsed_s; then the Params fields
// in the order written by tests/cpp_io.py.
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>

#include "gap_revisit.hpp"

using namespace gap_revisit;

template <class T> static T rd(std::ifstream& f) { T v; f.read(reinterpret_cast<char*>(&v), sizeof v); return v; }

int main(int argc, char** argv) {
  if (argc < 2) { std::fprintf(stderr, "usage: %s problem.bin [repeats]\n", argv[0]); return 2; }
  std::ifstream f(argv[1], std::ios::binary);
  if (!f) { std::fprintf(stderr, "cannot open %s\n", argv[1]); return 2; }
  const int H = rd<int32_t>(f), W = rd<int32_t>(f);
  Grid occ(static_cast<size_t>(H) * W), cov(occ.size());
  f.read(reinterpret_cast<char*>(occ.data()), static_cast<std::streamsize>(occ.size()));
  f.read(reinterpret_cast<char*>(cov.data()), static_cast<std::streamsize>(cov.size()));
  const int py = rd<int32_t>(f), px = rd<int32_t>(f), dy = rd<int32_t>(f), dx = rd<int32_t>(f);
  const double elapsed = rd<double>(f);
  Params p;
  p.cell_m = rd<double>(f); p.v_mps = rd<double>(f); p.turn_dps = rd<double>(f);
  p.stop_start_s = rd<double>(f); p.careful_speed_factor = rd<double>(f); p.tau = rd<double>(f);
  p.edge_weight = rd<double>(f); p.runtime_s = rd<double>(f);
  p.body_len = rd<int32_t>(f); p.width = rd<int32_t>(f); p.head_len = rd<int32_t>(f);
  p.creep = rd<int32_t>(f); p.min_gap_cells = rd<int32_t>(f); p.max_strokes_per_gap = rd<int32_t>(f);
  p.edge_cells = rd<int32_t>(f); p.window_margin = rd<int32_t>(f); p.battery_aware = rd<int32_t>(f) != 0;
  if (!f) { std::fprintf(stderr, "truncated problem file\n"); return 2; }
  const int repeats = argc > 2 ? std::atoi(argv[2]) : 1;

  using clk = std::chrono::steady_clock;
  double best_space = 1e9, best_plan = 1e9;
  std::vector<Gap> plan;
  bool ok = true;
  for (int r = 0; r < repeats; ++r) {
    const auto t0 = clk::now();
    Space sp(occ, H, W, dy, dx, p);
    const auto t1 = clk::now();
    plan = plan_revisit(occ, cov, H, W, py, px, dy, dx, p, elapsed, -1.0, &sp);
    const auto t2 = clk::now();
    ok = sp.ok;
    best_space = std::min(best_space, std::chrono::duration<double, std::milli>(t1 - t0).count());
    best_plan = std::min(best_plan, std::chrono::duration<double, std::milli>(t2 - t1).count());
  }
  if (!ok) { std::fprintf(stderr, "dock has no room to turn\n"); return 3; }
  for (const Gap& g : plan) {
    std::printf("%s %d %d %.17g %zu", name(g.action), g.area_cells, g.edge_cells, g.est_s, g.strokes.size());
    for (const Stroke& s : g.strokes) std::printf(" %d %d %d %d", s.h, s.y, s.x, s.n);
    std::printf("\n");
  }
  std::fprintf(stderr, "space_ms %.3f plan_ms %.3f\n", best_space, best_plan);
  return 0;
}
