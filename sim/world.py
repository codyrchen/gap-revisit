"""Procedural homes: rooms, doors, furniture with real leg geometry, and
temporary clutter that may be picked up while the robot is cleaning."""
from dataclasses import dataclass, field
import numpy as np

from .config import CELL_M
from .geometry import Space

WALL = 4          # 12 cm walls
DOOR = 28         # 84 cm doorways
MIN_ROOM = 80     # 2.4 m minimum room side


def c(metres):
    return int(round(metres / CELL_M))


@dataclass
class World:
    seed: int
    static: np.ndarray            # permanent obstacles (walls, furniture)
    rooms: np.ndarray             # room id per cell, 0 = wall
    n_rooms: int
    temps: list                   # [(y0, y1, x0, x1, removed_before_revisit)]
    dock: tuple

    def occ(self, phase):
        """phase='main': all clutter present. phase='final': picked-up
        clutter is gone."""
        o = self.static.copy()
        for y0, y1, x0, x1, removed in self.temps:
            if phase == "main" or not removed:
                o[y0:y1, x0:x1] = True
        return o

    def freed_mask(self):
        m = np.zeros_like(self.static)
        for y0, y1, x0, x1, removed in self.temps:
            if removed:
                m[y0:y1, x0:x1] = True
        return m


def _split(rng, rect, depth, rooms, doors, occ):
    y0, y1, x0, x1 = rect
    h, w = y1 - y0, x1 - x0
    can_h = h >= 2 * MIN_ROOM + WALL
    can_w = w >= 2 * MIN_ROOM + WALL
    stop = depth >= 3 or (depth >= 1 and rng.random() < 0.15)
    if stop or not (can_h or can_w):
        rooms.append(rect)
        return
    vertical = can_w and (not can_h or w >= h)
    if vertical:
        s = int(rng.integers(x0 + MIN_ROOM, x1 - MIN_ROOM - WALL + 1))
        occ[y0:y1, s:s + WALL] = True
        d = int(rng.integers(y0 + 12, y1 - 12 - DOOR + 1))
        doors.append((d, d + DOOR, s, s + WALL))
        _split(rng, (y0, y1, x0, s), depth + 1, rooms, doors, occ)
        _split(rng, (y0, y1, s + WALL, x1), depth + 1, rooms, doors, occ)
    else:
        s = int(rng.integers(y0 + MIN_ROOM, y1 - MIN_ROOM - WALL + 1))
        occ[s:s + WALL, x0:x1] = True
        d = int(rng.integers(x0 + 12, x1 - 12 - DOOR + 1))
        doors.append((s, s + WALL, d, d + DOOR))
        _split(rng, (y0, s, x0, x1), depth + 1, rooms, doors, occ)
        _split(rng, (s + WALL, y1, x0, x1), depth + 1, rooms, doors, occ)


def _place(occ, keep, y0, x0, h, w):
    H, W = occ.shape
    if y0 < 0 or x0 < 0 or y0 + h > H or x0 + w > W:
        return False
    if occ[y0:y0 + h, x0:x0 + w].any() or keep[y0:y0 + h, x0:x0 + w].any():
        return False
    occ[y0:y0 + h, x0:x0 + w] = True
    return True


def _wall_block(rng, occ, keep, room, size_m):
    """A solid block (sofa, bed, cabinet) against a wall, sometimes pulled
    out 15 or 30 cm to leave the awkward gap robots get wrong."""
    y0, y1, x0, x1 = room
    long_, deep = c(size_m[0]), c(size_m[1])
    for _ in range(20):
        gap = int(rng.choice([0, 0, 5, 10]))
        side = int(rng.integers(4))
        if side in (0, 2):                         # top / bottom wall
            if x1 - x0 - long_ <= 0:
                continue
            x = int(rng.integers(x0, x1 - long_ + 1))
            y = y0 + gap if side == 0 else y1 - deep - gap
            if _place(occ, keep, y, x, deep, long_):
                return True
        else:                                      # left / right wall
            if y1 - y0 - long_ <= 0:
                continue
            y = int(rng.integers(y0, y1 - long_ + 1))
            x = x0 + gap if side == 3 else x1 - deep - gap
            if _place(occ, keep, y, x, long_, deep):
                return True
    return False


def _legs(occ, keep, y, x, h, w, leg):
    """Four legs at the corners of an h x w rectangle."""
    pts = [(y, x), (y, x + w - leg), (y + h - leg, x), (y + h - leg, x + w - leg)]
    if any(occ[a:a + leg, b:b + leg].any() or keep[a:a + leg, b:b + leg].any()
           for a, b in pts):
        return False
    for a, b in pts:
        occ[a:a + leg, b:b + leg] = True
    return True


def _dining_set(rng, occ, keep, room):
    """Table on four 6 cm legs with chairs on 3 cm legs tucked around it."""
    y0, y1, x0, x1 = room
    th, tw = c(0.9), c(1.5)
    ch = c(0.42)
    m = ch + 6
    if y1 - y0 < th + 2 * m + 40 or x1 - x0 < tw + 2 * m + 40:
        return False
    for _ in range(20):
        y = int(rng.integers(y0 + m + 20, y1 - th - m - 20 + 1))
        x = int(rng.integers(x0 + m + 20, x1 - tw - m - 20 + 1))
        if occ[y - m:y + th + m, x - m:x + tw + m].any() or \
           keep[y - m:y + th + m, x - m:x + tw + m].any():
            continue
        _legs(occ, keep, y, x, th, tw, 2)
        for cx in (x + 5, x + tw - ch - 5):       # two chairs per long side
            tuck = int(rng.integers(0, 8))
            _legs(occ, keep, y - ch + tuck, cx, ch, ch, 1)
            tuck = int(rng.integers(0, 8))
            _legs(occ, keep, y + th - tuck, cx, ch, ch, 1)
        return True
    return False


def _small(rng, occ, keep, room):
    """Plant pot / lamp base (disc) or basket (square)."""
    y0, y1, x0, x1 = room
    r = int(rng.integers(4, 7))
    for _ in range(20):
        y = int(rng.integers(y0 + r, y1 - r))
        x = int(rng.integers(x0 + r, x1 - r))
        if occ[y - r:y + r + 1, x - r:x + r + 1].any() or \
           keep[y - r:y + r + 1, x - r:x + r + 1].any():
            continue
        if rng.random() < 0.5:
            occ[y - r:y + r + 1, x - r:x + r + 1] = True
        else:
            yy, xx = np.ogrid[-r:r + 1, -r:r + 1]
            occ[y - r:y + r + 1, x - r:x + r + 1] |= (yy * yy + xx * xx <= r * r)
        return True
    return False


BLOCKS = [(2.0, 0.9), (2.0, 1.5), (1.2, 0.45), (1.6, 0.6), (0.9, 0.4)]


def generate(seed, with_clutter=True):
    """Deterministic home for a seed. Retries sub-seeds until every room is
    reachable from the dock."""
    for attempt in range(50):
        rng = np.random.default_rng([seed, attempt])
        W = c(rng.uniform(7.0, 11.0))
        H = c(rng.uniform(6.0, 9.0))
        occ = np.zeros((H, W), dtype=bool)
        occ[:WALL] = occ[-WALL:] = True
        occ[:, :WALL] = occ[:, -WALL:] = True
        rects, doors = [], []
        _split(rng, (WALL, H - WALL, WALL, W - WALL), 0, rects, doors, occ)
        if not 3 <= len(rects) <= 7:
            continue
        rooms = np.zeros((H, W), dtype=np.int16)
        for i, (y0, y1, x0, x1) in enumerate(rects, 1):
            rooms[y0:y1, x0:x1] = i
        keep = np.zeros_like(occ)                  # nothing may block a door
        for y0, y1, x0, x1 in doors:
            occ[y0:y1, x0:x1] = False
            rooms[y0:y1, x0:x1] = rooms[y0 - 1, x0] if y1 - y0 == WALL else rooms[y0, x0 - 1]
            keep[max(0, y0 - 34):y1 + 34, max(0, x0 - 34):x1 + 34] = True

        for room in rects:
            area = (room[1] - room[0]) * (room[3] - room[2]) * CELL_M ** 2
            for _ in range(int(rng.integers(1, 3)) + (area > 14)):
                _wall_block(rng, occ, keep, room, BLOCKS[int(rng.integers(len(BLOCKS)))])
            if area > 10 and rng.random() < 0.6:
                _dining_set(rng, occ, keep, room)
            for _ in range(int(rng.integers(0, 3))):
                _small(rng, occ, keep, room)

        # Dock: a turnable cell in the largest room, closest to its top wall.
        big = max(rects, key=lambda r: (r[1] - r[0]) * (r[3] - r[2]))
        try:
            probe = Space(occ, _first_turnable(occ, big))
        except ValueError:
            continue
        dock = probe.dock

        temps = []
        if with_clutter:
            trial = occ.copy()
            for _ in range(int(rng.integers(2, 6))):
                s = int(rng.integers(10, 21))      # 30-60 cm
                for _ in range(30):
                    y = int(rng.integers(WALL, H - WALL - s))
                    x = int(rng.integers(WALL, W - WALL - s))
                    near_dock = abs(y - dock[0]) < 30 and abs(x - dock[1]) < 30
                    if trial[y:y + s, x:x + s].any() or keep[y:y + s, x:x + s].any() or near_dock:
                        continue
                    trial[y:y + s, x:x + s] = True
                    temps.append((y, y + s, x, x + s, bool(rng.random() < 0.7)))
                    break
            probe = Space(trial, dock)

        # Every room must be reachable with all clutter down.
        ok = all((probe.nav & (rooms == i)).sum() > 200 for i in range(1, len(rects) + 1))
        if ok:
            return World(seed, occ, rooms, len(rects), temps, dock)
    raise RuntimeError(f"could not build a connected home for seed {seed}")


def _first_turnable(occ, room):
    from .geometry import any_shift, disc_offsets
    t = ~any_shift(occ, disc_offsets(), True)
    y0, y1, x0, x1 = room
    ys, xs = np.nonzero(t[y0:y1, x0:x1])
    if len(ys) == 0:
        raise ValueError("no turnable cell")
    i = np.lexsort((np.abs(xs - (x1 - x0) // 2), ys))[0]
    return (int(ys[i] + y0), int(xs[i] + x0))
