// gap_revisit.hpp - coverage-gap revisit planner. Header-only, C++17, no dependencies.
//
// Input:  an occupancy grid, a coverage grid, the robot's cell and its dock.
// Output: gaps in visiting order, each with an action and the strokes to drive.
//
// This is a line-for-line port of sim/revisit.py and the parts of
// sim/geometry.py it needs. tests/test_cpp_parity.py checks that both
// produce identical plans.
//
// Grids are row-major [y * W + x]. Headings: 0=E, 1=S, 2=W, 3=N (y grows down).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace gap_revisit {

using Grid = std::vector<uint8_t>;

struct Params {
  // Grid and robot, in cells. Defaults are Matic's published size on a 3 cm grid.
  double cell_m = 0.03;
  int body_len = 9, width = 8, head_len = 3;
  // Kinematics (nominal; see sim/config.py)
  double v_mps = 0.30, turn_dps = 90.0, stop_start_s = 1.0, careful_speed_factor = 0.5;
  int creep = 10;            // cells driven slowly on the approach
  // Policy
  int min_gap_cells = 6;
  double tau = 0.10;
  int max_strokes_per_gap = 8;
  double edge_weight = 2.0;
  int edge_cells = 3;        // "edge zone" = within this many cells of an obstacle
  int window_margin = 14;    // cells of context around a gap when planning it
  bool battery_aware = true;
  double runtime_s = 150.0 * 60.0 / 2.66;
};

struct Stroke { int h, y, x, n; };

enum class Action { Clean, Skip, NoBattery, Unreachable };

inline const char* name(Action a) {
  switch (a) {
    case Action::Clean: return "clean";
    case Action::Skip: return "skip";
    case Action::NoBattery: return "no_battery";
    default: return "unreachable";
  }
}

struct Gap {
  Action action = Action::Unreachable;
  std::vector<Stroke> strokes;
  double est_s = 0.0;
  int area_cells = 0, edge_cells = 0;
};

struct Off { int dy, dx; };
inline const int FWD[4][2] = {{0, 1}, {1, 0}, {0, -1}, {-1, 0}};

inline Off rot(Off o, int h) {
  for (int i = 0; i < h; ++i) o = Off{o.dx, -o.dy};   // 90 degrees clockwise on screen
  return o;
}

inline std::vector<Off> rect_offsets(const Params& p, int h, int x_lo, int x_hi) {
  std::vector<Off> out;
  const int y_lo = -(p.width / 2), y_hi = p.width / 2 - 1;
  for (int dx = x_lo; dx <= x_hi; ++dx)
    for (int dy = y_lo; dy <= y_hi; ++dy) out.push_back(rot(Off{dy, dx}, h));
  return out;
}
inline std::vector<Off> head_offsets(const Params& p, int h) {
  const int hb = p.body_len / 2;
  return rect_offsets(p, h, hb + 1, hb + p.head_len);
}
inline std::vector<Off> footprint_offsets(const Params& p, int h) {
  const int hb = p.body_len / 2;
  return rect_offsets(p, h, -hb, hb + p.head_len);
}
inline std::vector<Off> disc_offsets(const Params& p) {
  const double r = std::hypot(p.body_len / 2 + p.head_len + 0.5, p.width / 2.0);
  const int k = static_cast<int>(std::ceil(r));
  std::vector<Off> out;
  for (int dy = -k; dy <= k; ++dy)
    for (int dx = -k; dx <= k; ++dx)
      if (dy * dy + dx * dx <= r * r) out.push_back(Off{dy, dx});
  return out;
}

struct Box { int y0, y1, x0, x1; };   // inclusive

inline Box head_box(const Params& p, int h, int y, int x) {
  Box b{y, y, x, x};
  bool first = true;
  for (const Off& o : head_offsets(p, h)) {
    const int yy = y + o.dy, xx = x + o.dx;
    if (first) { b = Box{yy, yy, xx, xx}; first = false; }
    b.y0 = std::min(b.y0, yy); b.y1 = std::max(b.y1, yy);
    b.x0 = std::min(b.x0, xx); b.x1 = std::max(b.x1, xx);
  }
  return b;
}
inline Box stroke_box(const Params& p, int h, int y, int x, int n) {
  const Box a = head_box(p, h, y, x);
  const Box b = head_box(p, h, y + n * FWD[h][0], x + n * FWD[h][1]);
  return Box{std::min(a.y0, b.y0), std::max(a.y1, b.y1), std::min(a.x0, b.x0), std::max(a.x1, b.x1)};
}

// out[c] = any(src[c + o]) over offsets; cells outside the grid read as `fill`.
// Brute-force reference. The planner uses any_rect and the distance transform below.
inline Grid any_shift(const Grid& src, int H, int W, const std::vector<Off>& offs, bool fill) {
  Grid out(src.size(), 0);
  for (const Off& o : offs) {
    for (int y = 0; y < H; ++y) {
      const int sy = y + o.dy;
      uint8_t* row = &out[static_cast<size_t>(y) * W];
      if (sy < 0 || sy >= H) {
        if (fill) std::fill(row, row + W, uint8_t{1});
        continue;
      }
      const uint8_t* srow = &src[static_cast<size_t>(sy) * W];
      const int x_lo = std::max(0, -o.dx), x_hi = std::min(W, W - o.dx);
      for (int x = x_lo; x < x_hi; ++x) row[x] |= srow[x + o.dx];
      if (fill) {
        for (int x = 0; x < x_lo; ++x) row[x] = 1;
        for (int x = std::max(x_hi, 0); x < W; ++x) row[x] = 1;
      }
    }
  }
  return out;
}

// Summed-area table: S[(y) * (W + 1) + x] = sum of src over rows < y, cols < x.
inline std::vector<int32_t> integral(const uint8_t* src, int H, int W) {
  std::vector<int32_t> S(static_cast<size_t>(H + 1) * (W + 1), 0);
  for (int y = 0; y < H; ++y) {
    int32_t run = 0;
    const int32_t* up = &S[static_cast<size_t>(y) * (W + 1)];
    int32_t* cur = &S[static_cast<size_t>(y + 1) * (W + 1)];
    for (int x = 0; x < W; ++x) { run += src[static_cast<size_t>(y) * W + x]; cur[x + 1] = up[x + 1] + run; }
  }
  return S;
}

// Same result as any_shift when the offsets form a full rectangle
// (dy in [a, b], dx in [c, d]), in O(cells) instead of O(cells x offsets).
inline Grid any_rect(const Grid& src, int H, int W, const std::vector<Off>& offs, bool fill) {
  int a = offs[0].dy, b = a, c = offs[0].dx, d = c;
  for (const Off& o : offs) { a = std::min(a, o.dy); b = std::max(b, o.dy); c = std::min(c, o.dx); d = std::max(d, o.dx); }
  const std::vector<int32_t> S = integral(src.data(), H, W);
  const int Ws = W + 1;
  Grid out(src.size());
  for (int y = 0; y < H; ++y) {
    const int ya = y + a, yb = y + b;
    const int y0 = std::max(0, ya), y1 = std::min(H - 1, yb);
    for (int x = 0; x < W; ++x) {
      const int xa = x + c, xb = x + d;
      if (fill && (ya < 0 || yb >= H || xa < 0 || xb >= W)) { out[static_cast<size_t>(y) * W + x] = 1; continue; }
      const int x0 = std::max(0, xa), x1 = std::min(W - 1, xb);
      if (y0 > y1 || x0 > x1) { out[static_cast<size_t>(y) * W + x] = 0; continue; }
      const int32_t n = S[(y1 + 1) * Ws + x1 + 1] - S[y0 * Ws + x1 + 1] - S[(y1 + 1) * Ws + x0] + S[y0 * Ws + x0];
      out[static_cast<size_t>(y) * W + x] = n > 0;
    }
  }
  return out;
}

// Exact squared Euclidean distance to the nearest obstacle, treating everything
// outside the grid as obstacle (Felzenszwalb & Huttenlocher, two 1-D passes).
inline std::vector<int32_t> sq_dist_to_obstacle(const Grid& occ, int H, int W) {
  const int PH = H + 2, PW = W + 2;                 // one-cell obstacle ring
  const int32_t INF = 1 << 28;
  std::vector<int32_t> g(static_cast<size_t>(PH) * PW);
  auto ob = [&](int y, int x) { return y == 0 || y == PH - 1 || x == 0 || x == PW - 1 || occ[static_cast<size_t>(y - 1) * W + (x - 1)]; };
  for (int x = 0; x < PW; ++x) {                    // vertical distances
    int32_t d = INF;
    for (int y = 0; y < PH; ++y) { d = ob(y, x) ? 0 : std::min(INF, d + 1); g[static_cast<size_t>(y) * PW + x] = d; }
    d = INF;
    for (int y = PH - 1; y >= 0; --y) { d = ob(y, x) ? 0 : std::min(INF, d + 1); int32_t& v = g[static_cast<size_t>(y) * PW + x]; v = std::min(v, d); }
  }
  std::vector<int32_t> out(static_cast<size_t>(H) * W);
  std::vector<int> v(PW);
  std::vector<double> z(PW + 1);
  std::vector<double> f(PW);
  for (int y = 1; y <= H; ++y) {                    // lower envelope of parabolas along the row
    const int32_t* row = &g[static_cast<size_t>(y) * PW];
    for (int q = 0; q < PW; ++q) f[q] = static_cast<double>(row[q]) * row[q];
    int k = 0; v[0] = 0; z[0] = -1e30; z[1] = 1e30;
    for (int q = 1; q < PW; ++q) {
      double s;
      for (;;) {
        s = ((f[q] + static_cast<double>(q) * q) - (f[v[k]] + static_cast<double>(v[k]) * v[k])) / (2.0 * q - 2.0 * v[k]);
        if (s <= z[k] && k > 0) --k; else break;
      }
      ++k; v[k] = q; z[k] = s; z[k + 1] = 1e30;
    }
    k = 0;
    for (int q = 1; q <= W; ++q) {
      while (z[k + 1] < q) ++k;
      const double d2 = static_cast<double>(q - v[k]) * (q - v[k]) + f[v[k]];
      out[static_cast<size_t>(y - 1) * W + (q - 1)] = d2 > 2e9 ? INF : static_cast<int32_t>(d2);
    }
  }
  return out;
}

// Configuration space of one occupancy map.
struct Space {
  int H = 0, W = 0;
  Grid valid[4], reach[4], turnable, nav, cleanable;
  bool ok = false;   // false if the dock has no room to turn

  Space(const Grid& occ, int H_, int W_, int dock_y, int dock_x, const Params& p) : H(H_), W(W_) {
    const size_t N = static_cast<size_t>(H) * W;
    for (int h = 0; h < 4; ++h) {
      valid[h] = any_rect(occ, H, W, footprint_offsets(p, h), true);
      for (auto& v : valid[h]) v = !v;
      reach[h].assign(N, 0);
    }
    // Turning room: no obstacle within the swept radius. Equivalent to
    // any_shift(occ, disc_offsets(p)) but O(cells).
    const double r = std::hypot(p.body_len / 2 + p.head_len + 0.5, p.width / 2.0);
    const std::vector<int32_t> d2 = sq_dist_to_obstacle(occ, H, W);
    turnable.resize(N);
    for (size_t i = 0; i < N; ++i) turnable[i] = !(static_cast<double>(d2[i]) <= r * r);
    const int dock = dock_y * W + dock_x;
    ok = turnable[dock];
    nav.assign(N, 0);
    cleanable.assign(N, 0);
    if (!ok) return;
    // Flood fill over (heading, cell): translate within a heading layer,
    // change heading only where the turning disc is clear.
    std::vector<int> stack;
    auto push = [&](int h, int c) {
      if (valid[h][c] && !reach[h][c]) { reach[h][c] = 1; stack.push_back(h * static_cast<int>(N) + c); }
    };
    for (int h = 0; h < 4; ++h) push(h, dock);
    while (!stack.empty()) {
      const int s = stack.back(); stack.pop_back();
      const int h = s / static_cast<int>(N), c = s % static_cast<int>(N);
      const int y = c / W, x = c % W;
      if (y > 0) push(h, c - W);
      if (y < H - 1) push(h, c + W);
      if (x > 0) push(h, c - 1);
      if (x < W - 1) push(h, c + 1);
      if (turnable[c]) for (int k = 0; k < 4; ++k) push(k, c);
    }
    for (int h = 0; h < 4; ++h) {
      for (size_t i = 0; i < N; ++i) nav[i] |= reach[h][i];
      std::vector<Off> neg;
      for (const Off& o : head_offsets(p, h)) neg.push_back(Off{-o.dy, -o.dx});
      const Grid c = any_rect(reach[h], H, W, neg, false);
      for (size_t i = 0; i < N; ++i) cleanable[i] |= c[i];
    }
  }
};

// 4-connected shortest path length through `mask`; -1 if unreachable.
// The destination itself does not have to be in the mask.
inline int geo_dist(const Grid& mask, int H, int W, int sy, int sx, int dy, int dx) {
  if (sy == dy && sx == dx) return 0;
  std::vector<int> dist(mask.size(), -1), q;
  const int src = sy * W + sx, dst = dy * W + dx;
  dist[src] = 0; q.push_back(src);
  for (size_t i = 0; i < q.size(); ++i) {
    const int c = q[i], y = c / W, x = c % W, d = dist[c] + 1;
    const int nb[4] = {y > 0 ? c - W : -1, y < H - 1 ? c + W : -1, x > 0 ? c - 1 : -1, x < W - 1 ? c + 1 : -1};
    for (int n : nb) {
      if (n < 0) continue;
      if (n == dst) return d;
      if (mask[n] && dist[n] < 0) { dist[n] = d; q.push_back(n); }
    }
  }
  return -1;
}

inline double stroke_time(int n, bool careful, const Params& p) {
  const int slow = careful ? std::min(n, p.creep) : 0;
  return ((n - slow) + slow / p.careful_speed_factor) * p.cell_m / p.v_mps;
}
inline double overhead(const Params& p) { return 180.0 / p.turn_dps + p.stop_start_s; }

// Floor within p.edge_cells (Manhattan) of an obstacle.
inline Grid edge_zone(const Grid& occ, int H, int W, const Params& p) {
  Grid cur = occ;
  for (int it = 0; it < p.edge_cells; ++it) {
    Grid nxt = cur;
    for (int y = 0; y < H; ++y)
      for (int x = 0; x < W; ++x) {
        const int c = y * W + x;
        if (cur[c]) continue;
        if ((y > 0 && cur[c - W]) || (y < H - 1 && cur[c + W]) || (x > 0 && cur[c - 1]) || (x < W - 1 && cur[c + 1]))
          nxt[c] = 1;
      }
    cur.swap(nxt);
  }
  for (size_t i = 0; i < cur.size(); ++i) cur[i] = cur[i] && !occ[i];
  return cur;
}

struct Region { int size = 0; Box box{0, 0, 0, 0}; };

// 8-connected components, numbered from 1 in raster order of first cell.
inline std::vector<Region> label8(const Grid& m, int H, int W, std::vector<int>& lab) {
  lab.assign(m.size(), 0);
  std::vector<Region> regs;
  std::vector<int> stack;
  for (int s = 0; s < H * W; ++s) {
    if (!m[s] || lab[s]) continue;
    const int id = static_cast<int>(regs.size()) + 1;
    Region r; r.box = Box{s / W, s / W, s % W, s % W};
    lab[s] = id; stack.push_back(s);
    while (!stack.empty()) {
      const int c = stack.back(); stack.pop_back();
      const int y = c / W, x = c % W;
      ++r.size;
      r.box.y0 = std::min(r.box.y0, y); r.box.y1 = std::max(r.box.y1, y);
      r.box.x0 = std::min(r.box.x0, x); r.box.x1 = std::max(r.box.x1, x);
      for (int ddy = -1; ddy <= 1; ++ddy)
        for (int ddx = -1; ddx <= 1; ++ddx) {
          const int yy = y + ddy, xx = x + ddx;
          if (yy < 0 || yy >= H || xx < 0 || xx >= W) continue;
          const int n = yy * W + xx;
          if (m[n] && !lab[n]) { lab[n] = id; stack.push_back(n); }
        }
    }
    regs.push_back(r);
  }
  return regs;
}

// Greedy strokes for one gap, best weighted floor per second first.
// weights: full-size, > 0 on the gap's cells.
inline std::pair<std::vector<Stroke>, double> plan_gap(const Space& sp, const std::vector<float>& weights,
                                                       const Box& bb, const Params& p) {
  const int H = sp.H, W = sp.W, m = p.window_margin;
  const int y0 = std::max(0, bb.y0 - m), y1 = std::min(H, bb.y1 + 1 + m);
  const int x0 = std::max(0, bb.x0 - m), x1 = std::min(W, bb.x1 + 1 + m);
  const int h_ = y1 - y0, w_ = x1 - x0;
  std::vector<float> K(static_cast<size_t>(h_) * w_);
  std::vector<uint8_t> present(K.size());
  for (int y = 0; y < h_; ++y)
    for (int x = 0; x < w_; ++x) {
      K[y * w_ + x] = weights[(y + y0) * W + (x + x0)];
      present[y * w_ + x] = K[y * w_ + x] > 0;
    }
  std::vector<Stroke> strokes;
  double gain = 0.0;
  std::vector<int> g(K.size()), best_g;
  for (int it = 0; it < p.max_strokes_per_gap; ++it) {
    bool have = false; double best_rate = 0, best_got = 0; Stroke best_st{0, 0, 0, 0}; Box best_box{0, -1, 0, -1};
    const std::vector<int32_t> S = integral(present.data(), h_, w_);
    for (int h = 0; h < 4; ++h) {
      // g[pose] = gap cells under the head at that pose: a box sum, via a
      // summed-area table of the window.
      const std::vector<Off> ho = head_offsets(p, h);
      int a_ = ho[0].dy, b_ = a_, c_ = ho[0].dx, d_ = c_;
      for (const Off& o : ho) { a_ = std::min(a_, o.dy); b_ = std::max(b_, o.dy); c_ = std::min(c_, o.dx); d_ = std::max(d_, o.dx); }
      for (int y = 0; y < h_; ++y) {
        const int ya = std::max(0, y + a_), yb = std::min(h_ - 1, y + b_);
        for (int x = 0; x < w_; ++x) {
          const int xa = std::max(0, x + c_), xb = std::min(w_ - 1, x + d_);
          g[y * w_ + x] = (ya > yb || xa > xb) ? 0
              : S[(yb + 1) * (w_ + 1) + xb + 1] - S[ya * (w_ + 1) + xb + 1] - S[(yb + 1) * (w_ + 1) + xa] + S[ya * (w_ + 1) + xa];
        }
      }
      int gmax = 0, arg = 0;
      for (int y = 0; y < h_; ++y)
        for (int x = 0; x < w_; ++x) {
          int& v = g[y * w_ + x];
          if (!sp.reach[h][(y + y0) * W + (x + x0)]) v = 0;
          if (v > gmax) { gmax = v; arg = y * w_ + x; }
        }
      if (gmax < 2) continue;
      const int py = arg / w_, px = arg % w_, dy = FWD[h][0], dx = FWD[h][1];
      auto in = [&](int y, int x) { return y >= 0 && y < h_ && x >= 0 && x < w_ && g[y * w_ + x] > 0; };
      int a = 0, b = 0;
      while (in(py - (a + 1) * dy, px - (a + 1) * dx)) ++a;
      while (in(py + (b + 1) * dy, px + (b + 1) * dx)) ++b;
      const int sy = py - a * dy + y0, sx = px - a * dx + x0, n = a + b;
      const Box sb = stroke_box(p, h, sy, sx, n);
      const Box wb{std::max(0, sb.y0 - y0), std::min(h_ - 1, sb.y1 - y0), std::max(0, sb.x0 - x0), std::min(w_ - 1, sb.x1 - x0)};
      double got = 0;
      for (int y = wb.y0; y <= wb.y1; ++y)
        for (int x = wb.x0; x <= wb.x1; ++x) got += K[y * w_ + x];
      const double rate = got / (stroke_time(n, true, p) + overhead(p));
      if (got > 0 && (!have || rate > best_rate)) {
        have = true; best_rate = rate; best_got = got; best_st = Stroke{h, sy, sx, n}; best_box = wb;
      }
    }
    if (!have) break;
    int left = 0;
    for (int y = best_box.y0; y <= best_box.y1; ++y)
      for (int x = best_box.x0; x <= best_box.x1; ++x) { K[y * w_ + x] = 0; present[y * w_ + x] = 0; }
    for (uint8_t v : present) left += v;
    gain += best_got;
    strokes.push_back(best_st);
    if (left < 3) break;
  }
  return {strokes, gain};
}

// Plan a revisit pass. main_rate < 0 means "derive from covered cells / elapsed_s".
inline std::vector<Gap> plan_revisit(const Grid& occ, const Grid& covered, int H, int W, int pos_y, int pos_x,
                                     int dock_y, int dock_x, const Params& p = Params(), double elapsed_s = 0.0,
                                     double main_rate = -1.0, const Space* space = nullptr) {
  const size_t N = static_cast<size_t>(H) * W;
  Space local = space ? *space : Space(occ, H, W, dock_y, dock_x, p);
  const Space& sp = space ? *space : local;
  std::vector<Gap> out;
  if (!sp.ok) return out;
  if (main_rate < 0) {
    long n_cov = 0;
    for (uint8_t v : covered) n_cov += v;
    main_rate = elapsed_s > 0 ? n_cov / elapsed_s : 0.0;
  }
  const Grid near = edge_zone(occ, H, W, p);
  Grid missed(N);
  for (size_t i = 0; i < N; ++i) missed[i] = sp.cleanable[i] && !covered[i];
  std::vector<int> lab;
  const std::vector<Region> regs = label8(missed, H, W, lab);
  std::vector<int> ids;
  for (int i = 0; i < static_cast<int>(regs.size()); ++i)
    if (regs[i].size >= p.min_gap_cells) ids.push_back(i + 1);
  Grid done = covered;
  double t = elapsed_s;
  std::vector<float> w(N, 0.0f);
  while (!ids.empty()) {
    size_t best = 0; double best_d = std::numeric_limits<double>::infinity();
    for (size_t k = 0; k < ids.size(); ++k) {
      const Box& b = regs[ids[k] - 1].box;
      const double cy = (b.y0 + b.y1 + 1) / 2.0, cx = (b.x0 + b.x1 + 1) / 2.0;
      const double d = std::abs(cy - pos_y) + std::abs(cx - pos_x);
      if (d < best_d) { best_d = d; best = k; }
    }
    const int id = ids[best];
    ids.erase(ids.begin() + static_cast<long>(best));
    const Box& bb = regs[id - 1].box;
    Gap rec;
    for (int y = bb.y0; y <= bb.y1; ++y)
      for (int x = bb.x0; x <= bb.x1; ++x) {
        const int c = y * W + x;
        const bool in_gap = lab[c] == id && !done[c];
        w[c] = in_gap ? static_cast<float>(near[c] ? p.edge_weight : 1.0) : 0.0f;
        rec.area_cells += in_gap;
        rec.edge_cells += in_gap && near[c];
      }
    if (rec.area_cells >= p.min_gap_cells) {
      auto planned = plan_gap(sp, w, bb, p);
      rec.strokes = planned.first;
      const double gain = planned.second;
      if (!rec.strokes.empty()) {
        const int d = geo_dist(sp.nav, H, W, pos_y, pos_x, rec.strokes[0].y, rec.strokes[0].x);
        if (d >= 0) {
          double sum = 0.0;
          for (const Stroke& s : rec.strokes) sum += stroke_time(s.n, true, p) + overhead(p);
          const double est = d * p.cell_m / p.v_mps + sum;
          const Stroke& last = rec.strokes.back();
          const double home = (std::abs(last.y - dock_y) + std::abs(last.x - dock_x)) * p.cell_m / p.v_mps;
          rec.est_s = est;
          if (gain / est < p.tau * main_rate) {
            rec.action = Action::Skip;
          } else if (p.battery_aware && t + est + home > 0.95 * p.runtime_s) {
            rec.action = Action::NoBattery;
          } else {
            rec.action = Action::Clean;
            for (const Stroke& s : rec.strokes) {
              const Box sb = stroke_box(p, s.h, s.y, s.x, s.n);
              for (int y = std::max(0, sb.y0); y <= std::min(H - 1, sb.y1); ++y)
                for (int x = std::max(0, sb.x0); x <= std::min(W - 1, sb.x1); ++x) done[y * W + x] = 1;
            }
            pos_y = last.y + last.n * FWD[last.h][0];
            pos_x = last.x + last.n * FWD[last.h][1];
            t += est;
          }
        }
      }
      out.push_back(rec);
    }
    for (int y = bb.y0; y <= bb.y1; ++y)          // clear the scratch weights
      for (int x = bb.x0; x <= bb.x1; ++x) w[y * W + x] = 0.0f;
  }
  return out;
}

}  // namespace gap_revisit
