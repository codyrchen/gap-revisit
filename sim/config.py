"""All constants in one place, each tagged PUBLISHED (with source) or ASSUMED.

PUBLISHED values come from Matic's own product page or from Vacuum Wars'
measurements. ASSUMED values are mine; every result that depends on one is
re-run under a sensitivity sweep in run_benchmark.py.
"""
from dataclasses import dataclass, field

# --- Grid -------------------------------------------------------------------
# Matic states its map precision as ~1.5 cm (TechCrunch, 2023). I use 3 cm
# cells (two map voxels) so a whole home fits in ~100k cells.
CELL_M = 0.03

# --- Robot geometry: PUBLISHED, maticrobots.com/product ----------------------
#   Body:          11.0" long x 9.4" wide  -> 27.9 cm x 23.9 cm
#   Cleaning head:  4.1" long x 9.4" wide  -> 10.4 cm x 23.9 cm
BODY_LEN = 9   # cells = 27 cm   (published 27.9 cm)
WIDTH = 8      # cells = 24 cm   (published 23.9 cm)
HEAD_LEN = 3   # cells =  9 cm   (published 10.4 cm)

# --- Battery: PUBLISHED, maticrobots.com/product FAQ -------------------------
RUNTIME_VACUUM_MIN = 150.0  # "Up to 2.5 hours while vacuuming"

# --- Reference measurement: PUBLISHED, vacuumwars.com (updated 2026-09-16) ---
VW_EFFICIENCY_M2_PER_MIN = 0.52   # Matic
VW_AVERAGE_M2_PER_MIN = 0.75      # category average

# Nominal-to-real time scale. Derived, not assumed: it is the factor that makes
# the baseline planner's mean efficiency over the 100 benchmark homes equal
# Vacuum Wars' 0.52 m2/min. analyze.py recomputes it and fails if it drifts.
TIME_CAL = 2.66


@dataclass(frozen=True)
class Params:
    # --- Kinematics: ASSUMED nominal values. Absolute minutes are then
    # rescaled so the baseline planner reproduces Vacuum Wars' 0.52 m2/min;
    # only the ratio between drive speed and turn rate affects comparisons,
    # and that ratio is swept in the sensitivity study.
    v_mps: float = 0.30            # straight-line cleaning speed
    turn_dps: float = 90.0         # in-place turn rate
    stop_start_s: float = 1.0      # decelerate + accelerate per manoeuvre
    careful_speed_factor: float = 0.5   # revisit strokes creep at half speed

    lane_overlap: int = 1          # cells of overlap between adjacent lanes

    # --- Execution noise: ASSUMED. These produce the misses.
    # Standoff: on a fast edge pass the robot keeps one cell (3 cm) off the
    # wall with this probability (perception margin).
    p_standoff: float = 0.35
    # Stop-short: cells left between the head and the obstacle ahead at the
    # end of a fast stroke. This is what leaves corners dirty.
    p_stop_short: tuple = (0.40, 0.40, 0.20)        # P(0), P(1), P(2 cells)
    p_stop_short_careful: tuple = (0.85, 0.15, 0.0)
    # Lateral drift of an interior lane by one cell, each direction.
    p_drift: float = 0.15
    noise_scale: float = 1.0       # multiplies every miss probability above

    # --- Revisit policy
    min_gap_cells: int = 6         # ignore gaps under 54 cm2
    # Skip a gap when recovering it is slower than tau x the main-pass
    # cleaning rate. 0 = chase everything.
    tau: float = 0.10
    max_strokes_per_gap: int = 8
    # Edge and corner floor (within 9 cm of an obstacle) counts this many
    # times as much as open floor when deciding whether a gap is worth it.
    edge_weight: float = 2.0
    # Never start a gap that would push the run past one battery charge.
    battery_aware: bool = True

    # --- What the robot knows: ASSUMED
    # oracle=True gives the planner the true coverage map and instant
    # knowledge of moved clutter (the idealised version 1 of this project).
    oracle: bool = False
    # Chance that the robot's idea of where a stroke went is off by one cell
    # (3 cm) in each axis. Matic states ~1.5 cm map precision, so this is a
    # deliberately pessimistic default.
    p_pose_err: float = 0.20
    # The robot learns that clutter is gone only when the spot is within this
    # range with a clear line of sight.
    sense_range_m: float = 3.0
    # Horizontal field of view of the cameras that update the map, centred on
    # the direction of travel. 360 means the robot sees all round (the
    # default, and the setting behind every headline number); smaller values
    # model forward-facing cameras only and are run in the sensitivity study.
    fov_deg: float = 360.0
    # Before docking, drive to where each piece of clutter was and look again.
    # The robot can tell clutter from furniture because clutter is on today's
    # map but not on the stored home map.
    recheck_clutter: bool = True

    @property
    def runtime_s(self):
        """One charge, in the simulator's nominal seconds."""
        return RUNTIME_VACUUM_MIN * 60.0 / TIME_CAL

    def scaled(self, p):
        return min(1.0, p * self.noise_scale)
