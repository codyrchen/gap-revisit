"""The cleaning run: edge pass, interior lanes, and the gap revisit pass.

Motion model: the robot drives straight strokes along one of four headings
with its real rectangular footprint, turns in place only where its swept
disc is clear, and transits between strokes along the shortest free path.
Only the cleaning head (in front of the body) cleans.
"""
import numpy as np
from scipy import ndimage

from .config import CELL_M, WIDTH, Params
from .geometry import EIGHT, FWD, Space, geo_dist, runs, stroke_box
from .revisit import edge_zone, find_gaps, overhead, plan_gap, stroke_time


class Run:
    def __init__(self, world, params=Params(), seed=0, axis="fixed", revisit=False):
        """axis: 'fixed' (lanes always along x) or 'best' (per-room choice).
        revisit: False, 'end' (one pass after the whole home), 'room'
        (after each room, plus a final pass for anything that changed), or
        'redo' (run the whole clean a second time, the workaround an owner
        has today)."""
        self.w, self.p = world, params
        self.axis_mode, self.do_revisit = axis, revisit
        self.rng_main = np.random.default_rng([world.seed, seed, 1])
        self.rng_rev = np.random.default_rng([world.seed, seed, 2])
        self.rng_bel = np.random.default_rng([world.seed, seed, 3])
        rng_w = np.random.default_rng([world.seed, seed, 4])
        # Clutter that gets picked up disappears after a random room is done.
        self.pending = [(int(rng_w.integers(1, world.n_rooms + 1)), t)
                        for t in world.temps if t[4]]
        self.unseen = []                     # gone in reality, still on the robot's map
        self.true_occ = world.occ("main")
        self.rooms_done = 0
        self._set_belief(self.true_occ.copy())
        self.covered = np.zeros_like(world.static)    # where the head really went
        self.believed = np.zeros_like(world.static)   # where the robot thinks it went
        self.pos, self.h = world.dock, 0
        self.t = dict(stroke=0.0, transit=0.0, turn=0.0, stopstart=0.0)
        self.dist_cells = 0
        self.turn_deg = 0.0
        self.n_strokes = 0
        self.n_unreachable = 0
        self.path = []                       # (y0, x0, y1, x1, kind)
        self.revisit_log = []
        self.t_revisit = 0.0
        self.room_cells = {i: int((self.sp.cleanable & (world.rooms == i)).sum())
                           for i in range(1, world.n_rooms + 1)}
        self.rooms_cleaned = set()

    # ---- what the robot knows ------------------------------------------------
    def _set_belief(self, occ):
        self.known_occ = occ
        self.sp = Space(occ, self.w.dock)
        self.near = edge_zone(occ)

    def _room_finished(self):
        """Reality changes: someone picks up clutter. The robot's map does not."""
        self.rooms_done += 1
        for k, t in [x for x in self.pending if x[0] <= self.rooms_done]:
            self.pending.remove((k, t))
            self.true_occ[t[0]:t[1], t[2]:t[3]] = self.w.static[t[0]:t[1], t[2]:t[3]]
            self.unseen.append(t)
        self._observe()

    def _observe(self):
        """Update the map for freed floor the cameras can currently see."""
        if not self.unseen:
            return
        seen = [t for t in self.unseen if self.p.oracle or self._sees(t)]
        if seen:
            occ = self.known_occ.copy()
            for t in seen:
                self.unseen.remove(t)
                occ[t[0]:t[1], t[2]:t[3]] = self.w.static[t[0]:t[1], t[2]:t[3]]
            self._set_belief(occ)

    def _sees(self, t, pos=None, h=None):
        cy, cx = (t[0] + t[1]) // 2, (t[2] + t[3]) // 2
        y, x = pos or self.pos
        n = max(abs(cy - y), abs(cx - x))
        if n * CELL_M > self.p.sense_range_m:
            return False
        if n > 0 and self.p.fov_deg < 360:
            fy, fx = FWD[self.h if h is None else h]
            cos = (fy * (cy - y) + fx * (cx - x)) / np.hypot(cy - y, cx - x)
            if cos < np.cos(np.radians(self.p.fov_deg / 2)):
                return False                                  # outside the cameras' view
        ys = np.rint(np.linspace(y, cy, n + 1)).astype(int)
        xs = np.rint(np.linspace(x, cx, n + 1)).astype(int)
        return not self.w.static[ys, xs].any()        # walls and furniture block the view

    def _facing(self, t, pos):
        """The heading that points most directly at clutter spot t from pos."""
        cy, cx = (t[0] + t[1]) // 2, (t[2] + t[3]) // 2
        return max(range(4), key=lambda h: FWD[h][0] * (cy - pos[0]) + FWD[h][1] * (cx - pos[1]))

    # ---- low-level execution ------------------------------------------------
    @property
    def time_s(self):
        return sum(self.t.values())

    def _goto(self, y, x, h):
        """Transit to pose (y, x, h). Returns False if it cannot be reached."""
        d = geo_dist(self.sp.nav, self.pos, (y, x))
        if d is None:
            self.n_unreachable += 1
            return False
        k = min((h - self.h) % 4, (self.h - h) % 4)
        deg = 90.0 * k
        if k == 0 and d > 0:
            # Same heading but a different lane: two 90-degree turns, unless
            # the target is straight ahead or straight behind.
            dy, dx = y - self.pos[0], x - self.pos[1]
            fy, fx = FWD[h]
            if dy * fx - dx * fy != 0:
                deg = 180.0
        if d > 0 or deg > 0:
            self.t["stopstart"] += self.p.stop_start_s
        self.t["transit"] += d * CELL_M / self.p.v_mps
        self.t["turn"] += deg / self.p.turn_dps
        self.dist_cells += d
        self.turn_deg += deg
        if d > 0:
            self.path.append((self.pos[0], self.pos[1], y, x, "transit"))
        self.pos, self.h = (y, x), h
        self._observe()
        return True

    def stroke(self, h, y, x, n, kind, careful=False):
        """Drive n cells forward from (y, x, h), cleaning under the head."""
        if not self._goto(y, x, h):
            return 0
        y0, y1, x0, x1 = stroke_box(h, y, x, n)
        before = int(self.covered[y0:y1 + 1, x0:x1 + 1].sum())
        self.covered[y0:y1 + 1, x0:x1 + 1] = True
        gained = (y1 - y0 + 1) * (x1 - x0 + 1) - before
        # The robot records the stroke where it thinks it was.
        ey = ex = 0
        if not self.p.oracle:
            q = self.p.p_pose_err / 2
            ey, ex = (int(v) for v in self.rng_bel.choice([-1, 0, 1], size=2, p=[q, 1 - 2 * q, q]))
        H, W = self.covered.shape
        self.believed[max(0, y0 + ey):min(H, y1 + ey + 1), max(0, x0 + ex):min(W, x1 + ex + 1)] = True
        dy, dx = FWD[h]
        end = (y + n * dy, x + n * dx)
        self.t["stroke"] += stroke_time(n, careful, self.p)
        self.dist_cells += n
        self.n_strokes += 1
        self.path.append((y, x, end[0], end[1], kind))
        self.pos = end
        self._observe()
        return gained

    def _stop_short(self, rng, careful=False):
        probs = np.array(self.p.p_stop_short_careful if careful else self.p.p_stop_short, float)
        miss = probs[1:] * self.p.noise_scale
        if miss.sum() > 1:
            miss /= miss.sum()
        return int(rng.choice(len(probs), p=np.r_[1 - miss.sum(), miss]))

    # ---- main pass ----------------------------------------------------------
    def _lane_runs(self, room_mask, axis):
        """Boustrophedon lanes for one room along 'x' or 'y'."""
        ha, hb = (0, 2) if axis == "x" else (1, 3)
        both = (self.sp.reach[ha] | self.sp.reach[hb]) & room_mask
        line_any = both.any(axis=1 if axis == "x" else 0)
        idx = np.flatnonzero(line_any)
        if len(idx) == 0:
            return []
        step = WIDTH - self.p.lane_overlap
        lanes = list(range(int(idx[0]), int(idx[-1]) + 1, step))
        if lanes[-1] != int(idx[-1]):
            lanes.append(int(idx[-1]))
        out = []
        for i, ln in enumerate(lanes):
            h = ha if i % 2 == 0 else hb
            m = np.zeros_like(room_mask)
            if axis == "x":
                m[ln] = self.sp.reach[h][ln] & room_mask[ln]
            else:
                m[:, ln] = self.sp.reach[h][:, ln] & room_mask[:, ln]
            rs = runs(m, h, min_n=2)
            # visit the runs of a lane in travel order
            key = (lambda r: r[1]) if axis == "x" else (lambda r: r[0])
            rs.sort(key=key, reverse=h in (2, 3))
            out.extend((h, *r) for r in rs)
        return out

    def _lane_cost(self, lane_runs):
        p = self.p
        drive = sum(n for _, _, _, n in lane_runs) * CELL_M / p.v_mps
        return drive + len(lane_runs) * (180.0 / p.turn_dps + p.stop_start_s)

    def _edge_runs(self, room_mask, lane_axis):
        """Wall-following strokes: wall (or furniture) on the robot's right.
        Walls that lanes run into get a second lap one cell further out,
        because the body is longer than the head is wide (27.9 vs 23.9 cm)
        and one flush lap would leave a strip at every lane start."""
        out = []
        perp = (1, 3) if lane_axis == "x" else (0, 2)
        for h in range(4):
            ry, rx = FWD[(h + 1) % 4]
            v = self.sp.valid[h]
            right = np.zeros_like(v)
            H, W = v.shape
            ys, xs = slice(max(0, -ry), H - max(0, ry)), slice(max(0, -rx), W - max(0, rx))
            yd, xd = slice(max(0, ry), H - max(0, -ry)), slice(max(0, rx), W - max(0, -rx))
            right[ys, xs] = v[yd, xd]
            flush = self.sp.reach[h] & ~right & room_mask
            for y, x, n in runs(flush, h, min_n=3):
                out.append((h, y, x, n, 0))
                if h in perp:
                    out.append((h, y - ry, x - rx, n, 1))
        return out

    def _run_valid(self, h, y, x, n):
        dy, dx = FWD[h]
        ye, xe = y + n * dy, x + n * dx
        H, W = self.covered.shape
        if not (0 <= y < H and 0 <= x < W and 0 <= ye < H and 0 <= xe < W):
            return False
        r = self.sp.reach[h]
        return bool(r[min(y, ye):max(y, ye) + 1, min(x, xe):max(x, xe) + 1].all())

    def main_pass(self, second=False):
        w, p, rng = self.w, self.p, self.rng_main
        todo = list(range(1, w.n_rooms + 1))
        cents = {i: np.argwhere(w.rooms == i).mean(axis=0) for i in todo}
        while todo:                                  # nearest room next
            i = min(todo, key=lambda r: np.hypot(*(cents[r] - self.pos)))
            todo.remove(i)
            mask = w.rooms == i
            axis = "x"
            lanes = self._lane_runs(mask, "x")
            if self.axis_mode == "best":
                alt = self._lane_runs(mask, "y")
                if self._lane_cost(alt) < self._lane_cost(lanes):
                    axis, lanes = "y", alt

            # 1) edges first (Matic's order since Stable 175, 2026-09-14)
            edges = self._edge_runs(mask, axis)
            while edges:
                j = min(range(len(edges)), key=lambda k: abs(edges[k][1] - self.pos[0])
                        + abs(edges[k][2] - self.pos[1]))
                h, y, x, n, lap = edges.pop(j)
                if lap == 1 and not self._run_valid(h, y, x, n):
                    continue
                if lap == 0 and rng.random() < p.scaled(p.p_standoff):
                    ry, rx = FWD[(h + 1) % 4]
                    if self._run_valid(h, y - ry, x - rx, n):
                        y, x = y - ry, x - rx        # kept 3 cm off the wall
                n = max(0, n - self._stop_short(rng))
                self.stroke(h, y, x, n, "edge")

            # 2) interior lanes
            for h, y, x, n in lanes:
                u = rng.random()
                d = -1 if u < p.scaled(p.p_drift) else (1 if u > 1 - p.scaled(p.p_drift) else 0)
                if d:
                    ry, rx = FWD[(h + 1) % 4]
                    if self._run_valid(h, y + d * ry, x + d * rx, n):
                        y, x = y + d * ry, x + d * rx
                n = max(0, n - self._stop_short(rng))
                self.stroke(h, y, x, n, "lane")

            # 3) before leaving the room, pick up what this room's pass missed
            self.rooms_cleaned.add(i)
            if self.do_revisit == "room":
                self.revisit_pass(region=mask, phase="room")
            if not second:
                self._room_finished()

    # ---- revisit pass ---------------------------------------------------------
    def _reserve(self):
        """Seconds to hold back for rooms not cleaned yet, from the pace so far."""
        done = sum(self.room_cells[i] for i in self.rooms_cleaned)
        left = sum(v for i, v in self.room_cells.items() if i not in self.rooms_cleaned)
        if not done or not left:
            return 0.0
        return 1.05 * (self.time_s - self.t_revisit) / done * left

    def revisit_pass(self, region=None, phase="final"):
        """Go back for floor the robot believes it missed, when it is worth it.
        Everything here uses the robot's own map and its own idea of what it
        covered. region: restrict to one room (used right after that room)."""
        p = self.p
        t_start = self.time_s
        reserve = self._reserve()
        rate = self.believed.sum() / max(self.time_s, 1e-9)        # cells/s so far
        lab, slices, gaps = find_gaps(self.sp.cleanable, self.believed, p.min_gap_cells, region)
        cent = {i: ((slices[i - 1][0].start + slices[i - 1][0].stop) / 2,
                    (slices[i - 1][1].start + slices[i - 1][1].stop) / 2) for i in gaps}
        reach, nav, near = self.sp.reach, self.sp.nav, self.near   # map as known at planning time
        while gaps:
            i = min(gaps, key=lambda g: abs(cent[g][0] - self.pos[0]) + abs(cent[g][1] - self.pos[1]))
            gaps.remove(i)
            gap = (lab == i) & ~self.believed
            if gap.sum() < p.min_gap_cells:
                continue                              # a neighbour's stroke got it
            strokes, gain = plan_gap(reach, gap * np.where(near, p.edge_weight, 1.0), slices[i - 1], p)
            rec = dict(size=int(gap.sum()), action="unreachable", t=0.0, got=0, phase=phase)
            if strokes:
                d = geo_dist(nav, self.pos, strokes[0][1:3])
                if d is not None:
                    est = d * CELL_M / p.v_mps + sum(
                        stroke_time(n, True, p) + overhead(p) for *_, n in strokes)
                    home = (abs(strokes[-1][1] - self.w.dock[0])
                            + abs(strokes[-1][2] - self.w.dock[1])) * CELL_M / p.v_mps
                    if gain / est < p.tau * rate:
                        rec["action"] = "skipped"
                    elif p.battery_aware and self.time_s + est + home + reserve > 0.95 * p.runtime_s:   # keep 5% in hand
                        rec["action"] = "no_battery"
                    else:
                        t0, c0 = self.time_s, int(self.covered.sum())
                        for h, y, x, n in strokes:
                            n = max(0, n - self._stop_short(self.rng_rev, careful=True))
                            self.stroke(h, y, x, n, "revisit", careful=True)
                        rec.update(action="cleaned", t=self.time_s - t0,
                                   got=int(self.covered.sum()) - c0)
            self.revisit_log.append(rec)
        self.t_revisit += self.time_s - t_start

    def recheck_clutter(self):
        """Look again at every spot the map still shows as clutter. If the
        floor is now clear the map updates, and the next pass can clean it."""
        p = self.p
        R = int(p.sense_range_m / CELL_M * 0.6)          # stand well inside sensing range
        todo = [t for t in self.w.temps if self.known_occ[t[0], t[2]] and not self.w.static[t[0], t[2]]]
        looked = 0
        while todo:
            c = lambda t: ((t[0] + t[1]) // 2, (t[2] + t[3]) // 2)
            t = min(todo, key=lambda t: abs(c(t)[0] - self.pos[0]) + abs(c(t)[1] - self.pos[1]))
            todo.remove(t)
            if t not in self.unseen and not self.known_occ[t[0], t[2]]:
                continue
            if self._sees(t):
                continue                                  # in view already: nothing changed
            cy, cx = c(t)
            y0, x0 = max(0, cy - R), max(0, cx - R)
            ys, xs = np.nonzero(self.sp.nav[y0:cy + R + 1, x0:cx + R + 1])
            order = np.argsort(np.abs(ys + y0 - self.pos[0]) + np.abs(xs + x0 - self.pos[1]))
            cands = ((int(ys[k] + y0), int(xs[k] + x0)) for k in order[::7][:60])
            spot = next((s for s in cands if self._sees(t, s, self._facing(t, s))), None)
            if spot is None:
                continue
            d = geo_dist(self.sp.nav, self.pos, spot)
            if d is None:
                continue
            home = (abs(spot[0] - self.w.dock[0]) + abs(spot[1] - self.w.dock[1])) * CELL_M / p.v_mps
            if p.battery_aware and self.time_s + d * CELL_M / p.v_mps + home > 0.95 * p.runtime_s:
                continue
            look = self._facing(t, spot) if p.fov_deg < 360 else self.h
            self._goto(*spot, look)                       # _goto observes on arrival
            looked += 1
        return looked

    # ---- full run -------------------------------------------------------------
    def go(self):
        self.main_pass()
        if self.do_revisit == "redo":
            self.main_pass(second=True)              # "Redo last clean"
        elif self.do_revisit:
            self.revisit_pass(phase="final")
            if self.p.recheck_clutter and not self.p.oracle:
                t0 = self.time_s
                if self.recheck_clutter():
                    travel = self.time_s - t0
                    self.revisit_pass(phase="final")
                    self.t_revisit += travel
        self._goto(*self.w.dock, self.h)             # drive home
        return self.metrics(Space(self.w.occ("final"), self.w.dock))

    def metrics(self, final):
        A = CELL_M ** 2
        clean = final.cleanable
        got = self.covered & clean
        missed = clean & ~self.covered
        near = edge_zone(final.occ) & clean                              # within 9 cm
        lab, n = ndimage.label(missed, EIGHT)
        sizes = np.bincount(lab.ravel())[1:]
        hidden = missed & self.believed              # missed, but the robot thinks it is clean
        freed = self.w.freed_mask() & clean
        free_floor = ~final.occ
        log = self.revisit_log
        return dict(
            seed=self.w.seed,
            cleanable_m2=clean.sum() * A,
            unreachable_m2=(free_floor & ~clean).sum() * A,
            covered_m2=got.sum() * A,
            coverage=got.sum() / clean.sum(),
            missed_m2=missed.sum() * A,
            missed_edge_m2=(missed & near).sum() * A,
            missed_open_m2=(missed & ~near).sum() * A,
            edge_coverage=(got & near).sum() / max(near.sum(), 1),
            freed_m2=freed.sum() * A,
            freed_covered_m2=(freed & self.covered).sum() * A,
            gaps_over_min=int((sizes >= self.p.min_gap_cells).sum()),
            hidden_missed_m2=hidden.sum() * A,
            clutter_never_seen=len(self.unseen),
            over_one_charge=int(self.time_s > self.p.runtime_s),
            rv_no_battery=sum(r["action"] == "no_battery" for r in log),
            time_s=self.time_s,
            t_stroke=self.t["stroke"], t_transit=self.t["transit"],
            t_turn=self.t["turn"], t_stopstart=self.t["stopstart"],
            t_revisit=self.t_revisit,
            dist_m=self.dist_cells * CELL_M,
            turn_deg=self.turn_deg,
            strokes=self.n_strokes,
            unreachable_strokes=self.n_unreachable,
            rv_cleaned=sum(r["action"] == "cleaned" for r in log),
            rv_skipped=sum(r["action"] == "skipped" and r["phase"] == "final" for r in log),
            rv_unreachable=sum(r["action"] == "unreachable" and r["phase"] == "final" for r in log),
            rv_recovered_m2=sum(r["got"] for r in log) * A,
        )
