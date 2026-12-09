"""The gap revisit planner, usable on its own.

`plan_revisit` needs only what a mapping robot already has on board:
an occupancy grid, a coverage grid, its pose and its dock. It does not
import the simulator.

    from sim.revisit import plan_revisit
    plan = plan_revisit(occupancy, covered, pos=(y, x), dock=(y, x))
    for gap in plan:
        gap["action"]    # "clean", "skip" or "unreachable"
        gap["strokes"]   # [(heading, y, x, cells_forward), ...]
"""
import numpy as np
from scipy import ndimage

from .config import CELL_M, Params
from .geometry import EIGHT, FWD, Space, geo_dist, head_offsets, stroke_box, sum_shift

CREEP = 10   # cells (30 cm) driven at careful speed on the approach


def stroke_time(n, careful, p):
    """Seconds to drive n cells; a careful stroke creeps over its last CREEP."""
    slow = min(n, CREEP) if careful else 0
    return ((n - slow) + slow / p.careful_speed_factor) * CELL_M / p.v_mps


def overhead(p):
    return 180.0 / p.turn_dps + p.stop_start_s


def edge_zone(occ):
    """Floor within 3 cells (9 cm) of a wall or furniture."""
    return ndimage.binary_dilation(occ, iterations=3) & ~occ


def find_gaps(cleanable, covered, min_cells, region=None):
    """Connected regions of reachable floor not yet covered."""
    missed = cleanable & ~covered
    if region is not None:
        missed &= region
    lab, _ = ndimage.label(missed, EIGHT)
    sizes = np.bincount(lab.ravel())
    slices = ndimage.find_objects(lab)
    ids = [i for i in range(1, len(sizes)) if sizes[i] >= min_cells]
    return lab, slices, ids


def plan_gap(reach, weights, sl, p):
    """Greedy strokes for one gap, best weighted-floor-per-second first.
    weights: full-size array, > 0 on the gap's cells, 0 elsewhere.
    Returns (strokes, weighted_gain)."""
    H, W = weights.shape
    m = 14
    y0, y1 = max(0, sl[0].start - m), min(H, sl[0].stop + m)
    x0, x1 = max(0, sl[1].start - m), min(W, sl[1].stop + m)
    K = weights[y0:y1, x0:x1].astype(np.float32)
    present = K > 0
    strokes, gain = [], 0.0
    for _ in range(p.max_strokes_per_gap):
        best = None
        for h in range(4):
            g = sum_shift(present, head_offsets(h))
            g[~reach[h][y0:y1, x0:x1]] = 0
            if g.max() < 2:
                continue
            py, px = np.unravel_index(int(g.argmax()), g.shape)
            dy, dx = FWD[h]
            a = b = 0                                 # extend back / forward
            while _in(g, py - (a + 1) * dy, px - (a + 1) * dx):
                a += 1
            while _in(g, py + (b + 1) * dy, px + (b + 1) * dx):
                b += 1
            sy, sx, n = py - a * dy + y0, px - a * dx + x0, a + b
            by0, by1, bx0, bx1 = stroke_box(h, sy, sx, n)
            box = (slice(max(0, by0 - y0), by1 - y0 + 1),
                   slice(max(0, bx0 - x0), bx1 - x0 + 1))
            got = float(K[box].sum())
            rate = got / (stroke_time(n, True, p) + overhead(p))
            if got > 0 and (best is None or rate > best[0]):
                best = (rate, got, box, (h, int(sy), int(sx), int(n)))
        if best is None:
            break
        _, got, box, st = best
        K[box] = 0
        present[box] = False
        gain += got
        strokes.append(st)
        if present.sum() < 3:
            break
    return strokes, gain


def _in(g, y, x):
    return 0 <= y < g.shape[0] and 0 <= x < g.shape[1] and g[y, x] > 0


def plan_revisit(occupancy, covered, pos, dock, params=Params(), main_rate=None,
                 elapsed_s=0.0, space=None, return_labels=False):
    """Plan a revisit pass from the robot's own maps.

    occupancy, covered : bool arrays [y, x] on a 3 cm grid
    pos, dock          : (y, x) cells; the dock must be a cell with turning room
    main_rate          : cells/second achieved so far (sets what "worth it" means);
                         defaults to covered cells / elapsed_s, or no threshold
    elapsed_s          : run time so far, for the battery check

    Returns a list of gaps in visiting order, each a dict with
    action ("clean" | "skip" | "no_battery" | "unreachable"), strokes,
    area_cm2, edge_cm2, est_s, bbox (y0, y1, x0, x1 inclusive) and label.
    With return_labels=True, returns (gaps, label_grid) so a caller can
    recover each gap's exact cells.
    """
    p = params
    sp = space or Space(occupancy, dock)
    if main_rate is None:
        main_rate = covered.sum() / elapsed_s if elapsed_s > 0 else 0.0
    near = edge_zone(occupancy)
    lab, slices, ids = find_gaps(sp.cleanable, covered, p.min_gap_cells)
    cent = {i: ((slices[i - 1][0].start + slices[i - 1][0].stop) / 2,
                (slices[i - 1][1].start + slices[i - 1][1].stop) / 2) for i in ids}
    done = covered.copy()
    out, t = [], elapsed_s
    pos = tuple(pos)
    while ids:
        i = min(ids, key=lambda g: abs(cent[g][0] - pos[0]) + abs(cent[g][1] - pos[1]))
        ids.remove(i)
        gap = (lab == i) & ~done
        if gap.sum() < p.min_gap_cells:
            continue
        w = gap * np.where(near, p.edge_weight, 1.0)
        strokes, gain = plan_gap(sp.reach, w, slices[i - 1], p)
        sl = slices[i - 1]
        rec = dict(action="unreachable", strokes=strokes, est_s=0.0, label=i,
                   bbox=(sl[0].start, sl[0].stop - 1, sl[1].start, sl[1].stop - 1),
                   area_cm2=float(gap.sum() * CELL_M ** 2 * 1e4),
                   edge_cm2=float((gap & near).sum() * CELL_M ** 2 * 1e4))
        if strokes:
            d = geo_dist(sp.nav, pos, strokes[0][1:3])
            if d is not None:
                est = d * CELL_M / p.v_mps + sum(
                    stroke_time(n, True, p) + overhead(p) for *_, n in strokes)
                home = (abs(strokes[-1][1] - dock[0]) + abs(strokes[-1][2] - dock[1])) * CELL_M / p.v_mps
                rec["est_s"] = est
                if gain / est < p.tau * main_rate:
                    rec["action"] = "skip"
                elif p.battery_aware and t + est + home > 0.95 * p.runtime_s:
                    rec["action"] = "no_battery"
                else:
                    rec["action"] = "clean"
                    for h, y, x, n in strokes:
                        y0, y1, x0, x1 = stroke_box(h, y, x, n)
                        done[y0:y1 + 1, x0:x1 + 1] = True
                    h, y, x, n = strokes[-1]
                    pos = (y + n * FWD[h][0], x + n * FWD[h][1])
                    t += est
        out.append(rec)
    return (out, lab) if return_labels else out
