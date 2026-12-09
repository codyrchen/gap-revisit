"""Footprints, configuration spaces and reachability on the occupancy grid.

Arrays are indexed [y, x]. Headings: 0=E, 1=S, 2=W, 3=N (y grows downward,
so the robot's right-hand side when heading h is heading (h+1) % 4).
"""
import numpy as np
from scipy import ndimage

from .config import BODY_LEN, WIDTH, HEAD_LEN

FWD = [(0, 1), (1, 0), (0, -1), (-1, 0)]  # (dy, dx) per heading
FOUR = ndimage.generate_binary_structure(2, 1)
EIGHT = ndimage.generate_binary_structure(2, 2)

_HALF_B = BODY_LEN // 2                    # body spans -4..+4 along heading
_Y_LO, _Y_HI = -(WIDTH // 2), WIDTH // 2 - 1   # -4..+3 across


def _rot(dy, dx, h):
    for _ in range(h):
        dy, dx = dx, -dy                   # 90 deg clockwise on screen
    return dy, dx


def body_offsets(h):
    return [_rot(dy, dx, h) for dx in range(-_HALF_B, _HALF_B + 1)
            for dy in range(_Y_LO, _Y_HI + 1)]


def head_offsets(h):
    return [_rot(dy, dx, h) for dx in range(_HALF_B + 1, _HALF_B + 1 + HEAD_LEN)
            for dy in range(_Y_LO, _Y_HI + 1)]


def footprint_offsets(h):
    return body_offsets(h) + head_offsets(h)


# Radius swept when turning in place about the body centre: the farthest
# point is a front corner of the head.
SWEEP_R = float(np.hypot(_HALF_B + HEAD_LEN + 0.5, WIDTH / 2))


def disc_offsets(r=SWEEP_R):
    k = int(np.ceil(r))
    return [(dy, dx) for dy in range(-k, k + 1) for dx in range(-k, k + 1)
            if dy * dy + dx * dx <= r * r]


def any_shift(arr, offs, fill):
    """out[y, x] = any(arr[y+dy, x+dx] for (dy, dx) in offs)."""
    p = max(max(abs(dy), abs(dx)) for dy, dx in offs)
    pad = np.pad(arr, p, constant_values=fill)
    h, w = arr.shape
    out = np.zeros_like(arr, dtype=bool)
    for dy, dx in offs:
        out |= pad[p + dy:p + dy + h, p + dx:p + dx + w]
    return out


def sum_shift(arr, offs):
    """out[y, x] = sum(arr[y+dy, x+dx] for (dy, dx) in offs), zero outside."""
    p = max(max(abs(dy), abs(dx)) for dy, dx in offs)
    pad = np.pad(arr.astype(np.int16), p)
    h, w = arr.shape
    out = np.zeros(arr.shape, dtype=np.int16)
    for dy, dx in offs:
        out += pad[p + dy:p + dy + h, p + dx:p + dx + w]
    return out


def head_box(h, y, x):
    """Inclusive bounding box (y0, y1, x0, x1) of the head at pose (y, x, h)."""
    offs = head_offsets(h)
    ys = [y + dy for dy, _ in offs]
    xs = [x + dx for _, dx in offs]
    return min(ys), max(ys), min(xs), max(xs)


def stroke_box(h, y, x, n):
    """Cells the head passes over driving n cells forward from (y, x, h)."""
    a = head_box(h, y, x)
    dy, dx = FWD[h]
    b = head_box(h, y + n * dy, x + n * dx)
    return min(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), max(a[3], b[3])


class Space:
    """Everything the planner needs to know about one occupancy map."""

    def __init__(self, occ, dock):
        self.occ = occ
        self.dock = dock
        self.valid = [~any_shift(occ, footprint_offsets(h), True) for h in range(4)]
        self.turnable = ~any_shift(occ, disc_offsets(), True)
        if not self.turnable[dock]:
            raise ValueError("dock must be a cell where the robot can turn")
        self.reach = self._reachable()
        self.nav = self.reach[0] | self.reach[1] | self.reach[2] | self.reach[3]
        # Floor the head can physically touch from some reachable pose.
        self.cleanable = np.zeros_like(occ)
        for h in range(4):
            neg = [(-dy, -dx) for dy, dx in head_offsets(h)]
            self.cleanable |= any_shift(self.reach[h], neg, False)

    def _reachable(self):
        """Poses reachable from the dock. The robot translates within one
        heading layer and may change heading only where the full turning
        disc is clear."""
        labels = [ndimage.label(v, FOUR)[0] for v in self.valid]
        turn = np.zeros_like(self.occ)
        turn[self.dock] = True
        reach = [np.zeros_like(self.occ) for _ in range(4)]
        while True:
            for h in range(4):
                ids = np.unique(labels[h][turn])
                ids = ids[ids > 0]
                reach[h] = np.isin(labels[h], ids)
            new_turn = self.turnable & (reach[0] | reach[1] | reach[2] | reach[3])
            new_turn[self.dock] = True
            if (new_turn == turn).all():
                return reach
            turn = new_turn


def geo_dist(mask, src, dst, limit=20000):
    """4-connected shortest path length in cells through `mask`.
    Returns None if dst cannot be reached."""
    if src == dst:
        return 0
    front = np.zeros_like(mask)
    front[src] = True
    seen = front.copy()
    nb = np.zeros_like(mask)
    for d in range(1, limit):
        nb[:] = False
        nb[1:] |= front[:-1]
        nb[:-1] |= front[1:]
        nb[:, 1:] |= front[:, :-1]
        nb[:, :-1] |= front[:, 1:]
        if nb[dst]:
            return d
        front = nb & mask & ~seen
        if not front.any():
            return None
        seen |= front
    return None


def runs(mask, h, min_n=0):
    """Maximal straight runs of True poses along heading h.
    Returns [(y0, x0, n)]: start pose and number of forward steps."""
    out = []
    horiz = h in (0, 2)
    m = mask if horiz else mask.T
    for i in np.flatnonzero(m.any(axis=1)):
        idx = np.flatnonzero(m[i])
        cuts = np.flatnonzero(np.diff(idx) > 1)
        starts = np.r_[idx[0], idx[cuts + 1]]
        ends = np.r_[idx[cuts], idx[-1]]
        for a, b in zip(starts, ends):
            n = int(b - a)
            if n < min_n:
                continue
            s = int(a) if h in (0, 1) else int(b)
            out.append((int(i), s, n) if horiz else (s, int(i), n))
    return out
