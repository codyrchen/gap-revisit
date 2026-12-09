"""Missed-area report: what was left, why, and what would fix it.

Built only from what the robot has on board: the stored home map, today's
map, and its own record of where it cleaned. The output is plain data an
app can render: one entry per patch with a reason code and, where there is
one, an action the owner can take.

Reason codes
    not_worth_time    reachable, but slower to recover than the skip threshold
    battery           reachable and worth it, but not on this charge
    queued            reachable and worth it; do first on the next clean
    blocked_by_object an object that is not part of the home map is in the way
    too_narrow        the opening is narrower than the robot
    no_access         wide enough, but furniture leaves no way in or no approach
"""
import numpy as np
from scipy import ndimage

from .config import CELL_M, WIDTH, Params
from .geometry import EIGHT, Space
from .revisit import plan_revisit

REASON = {"skip": "not_worth_time", "no_battery": "battery", "clean": "queued",
          "unreachable": "no_access"}
MIN_REPORT_CELLS = 12      # 108 cm2: smaller patches are not worth a line in an app
A_CM2 = CELL_M ** 2 * 1e4


def _entry(mask, reason, hint, **extra):
    ys, xs = np.nonzero(mask)
    return dict(reason=reason, area_cm2=round(float(mask.sum() * A_CM2)),
                centre_m=(round(float(xs.mean() * CELL_M), 2), round(float(ys.mean() * CELL_M), 2)),
                bbox_m=tuple(round(float(v * CELL_M), 2) for v in (xs.min(), ys.min(), xs.max() + 1, ys.max() + 1)),
                hint=hint, **extra)


def build_report(home_map, today_map, covered, pos, dock, params=Params(), elapsed_s=0.0):
    """Returns (report dict, reason grid). The grid holds an index into
    report["reasons"] per cell (0 = nothing to report) for drawing."""
    p = params
    today = Space(today_map, dock)
    home = Space(home_map, dock)
    items, masks = [], []

    # 1) Floor the robot could reach today and believes it has not cleaned.
    gaps, lab = plan_revisit(today_map, covered, pos, dock, p, elapsed_s=elapsed_s,
                             space=today, return_labels=True)
    hints = {"not_worth_time": "Small patch. It will be picked up on the next clean.",
             "battery": "Not enough charge left. It will be done first on the next clean.",
             "queued": "Will be done first on the next clean.",
             "no_access": "Furniture leaves the robot no way in to this spot."}
    for g in gaps:
        m = (lab == g["label"]) & ~covered
        if m.sum() < MIN_REPORT_CELLS:
            continue
        r = REASON[g["action"]]
        items.append(_entry(m, r, hints[r], minutes_to_recover=round(g["est_s"] / 60, 2)))
        masks.append(m)

    # 2) Floor that would be cleanable with the home as mapped, but is not today:
    #    something has been left on the floor.
    clutter = today_map & ~home_map
    blocked = home.cleanable & ~today.cleanable
    labels, n = ndimage.label(blocked, EIGHT)
    c_lab, _ = ndimage.label(clutter, EIGHT)
    for i in range(1, n + 1):
        m = labels == i
        if m.sum() < MIN_REPORT_CELLS:
            continue
        touching = np.unique(c_lab[ndimage.binary_dilation(m, iterations=2) & clutter])
        obj = np.isin(c_lab, touching[touching > 0])
        where = ""
        if obj.any():
            oy, ox = np.nonzero(obj)
            where = f" at ({ox.mean() * CELL_M:.1f} m, {oy.mean() * CELL_M:.1f} m)"
        items.append(_entry(m, "blocked_by_object",
                            f"Pick up the object{where} and this floor can be cleaned."))
        masks.append(m)

    # 3) Free floor that is out of reach even in the home as mapped.
    stuck = ~today_map & ~home.cleanable & ~today.cleanable
    clearance = ndimage.distance_transform_edt(~today_map)
    labels, n = ndimage.label(stuck, EIGHT)
    need_cm = WIDTH * CELL_M * 100
    for i in range(1, n + 1):
        m = labels == i
        if m.sum() < MIN_REPORT_CELLS:
            continue
        # widest opening through the patch: twice the largest clearance, less one cell
        width_cm = float((2 * clearance[m].max() - 1) * CELL_M * 100)
        if width_cm < need_cm:
            width_cm = float(np.floor(width_cm))     # never round a too-narrow gap up to "fits"
            items.append(_entry(m, "too_narrow",
                                f"About {width_cm:.0f} cm wide; the robot needs {need_cm:.0f} cm. "
                                f"Moving the furniture {need_cm - width_cm + 2:.0f} cm would open it.",
                                width_cm=round(width_cm)))
        else:
            items.append(_entry(m, "no_access", hints["no_access"], width_cm=round(width_cm)))
        masks.append(m)

    order = sorted(range(len(items)), key=lambda k: -items[k]["area_cm2"])
    reasons = sorted({it["reason"] for it in items},
                     key=["blocked_by_object", "too_narrow", "no_access", "battery",
                          "queued", "not_worth_time"].index)
    grid = np.zeros(today_map.shape, dtype=np.uint8)
    out = []
    for rank, k in enumerate(order, 1):
        items[k]["id"] = rank
        grid[masks[k] & (grid == 0)] = reasons.index(items[k]["reason"]) + 1
        out.append(items[k])
    by = {r: round(sum(i["area_cm2"] for i in out if i["reason"] == r)) for r in reasons}
    believed_clean = (covered & today.cleanable).sum()
    report = dict(
        summary=dict(cleanable_m2=round(float(today.cleanable.sum() * CELL_M ** 2), 2),
                     cleaned_pct=round(float(100 * believed_clean / today.cleanable.sum()), 1),
                     patches=len(out), area_cm2_by_reason=by),
        reasons=reasons, patches=out)
    return report, grid
