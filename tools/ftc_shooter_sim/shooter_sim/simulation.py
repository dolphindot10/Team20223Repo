"""Shot simulation: HIVE geometry, collision checks, outcome classification.

How a shot is judged (both target modes)
----------------------------------------
The target is described by solid edges ("obstacle segments") in the vertical
plane of the shot, e.g. the near wall/rim and far wall/rim of an upward-facing
CELL. The ball is a circle of EFFECTIVE radius r (nominal + allowance):

* The ball COLLIDES with an edge when the distance from its centre to that
  segment is < r. (This is what makes the fit check account for ball size:
  grazing a rim counts as a miss.)
* The ball SCORES when its centre is inside the scoring region:
    top mode      : between the rims and below rim height
    vertical mode : fully past the front face (x >= face + r), inside the window
* The shot PASSES if it scores before any collision or floor contact.

Margin ("clearance") = smallest gap between the ball SURFACE and any target
edge before scoring. Bigger clearance = more tolerance to error.

Sideways: the model is 2-D, so lateral fit is checked separately:
    lateral margin = width/2 - r - |lateral offset|  (must be >= 0)
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .config import BallParams, ShooterParams, TargetParams, validate_combination
from .physics import IdealProjectile, Trajectory

# Outcome codes
PASS, SHORT, ABOVE, HMISS, INVALID = 0, 1, 2, 3, 4
OUTCOME_LABELS = {
    PASS: "PASSES THROUGH OPENING",
    SHORT: "FALLS SHORT",
    ABOVE: "GOES ABOVE / OVER",
    HMISS: "MISSES HORIZONTALLY",
    INVALID: "INVALID INPUT",
}
SAMPLES_PER_RADIUS = 8  # sample spacing = r / 8 along the path


@dataclass(frozen=True)
class Segment:
    name: str
    x1: float
    y1: float
    x2: float
    y2: float
    side: str  # "near" -> hitting it means SHORT, "far" -> ABOVE/LONG


@dataclass(frozen=True)
class TargetGeometry:
    mode: str
    segments: tuple
    x_near: float
    x_far: float
    y_low: float      # bottom of opening (vertical) / rim height (top)
    y_high: float     # top of opening (vertical) / rim height (top)
    x_stop: float     # simulate until the ball passes this x
    radius: float

    def scored_mask(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        if self.mode == "top":
            return (x > self.x_near) & (x < self.x_far) & (y < self.y_low)
        return (x >= self.x_near + self.radius) & (y > self.y_low) & (y < self.y_high)


def build_geometry(target: TargetParams, ball_radius: float) -> TargetGeometry:
    d = target.distance_in
    r = ball_radius
    if target.mode == "top":
        rim = target.rim_height_in
        x_far = d + target.opening_length_in
        segs = (
            Segment("near wall / near rim", d, 0.0, d, rim, "near"),
            Segment("far wall / far rim", x_far, 0.0, x_far, rim + target.back_wall_height_in, "far"),
        )
        return TargetGeometry("top", segs, d, x_far, rim, rim,
                              x_stop=x_far + 4 * r + 36.0, radius=r)
    bot = target.bottom_height_in
    top = bot + target.opening_height_in
    segs = (
        Segment("wall below opening (bottom lip)", d, 0.0, d, bot, "near"),
        Segment("wall above opening (top lip)", d, top, d, top + target.upper_wall_height_in, "far"),
    )
    return TargetGeometry("vertical", segs, d, d + target.depth_in, bot, top,
                          x_stop=d + max(target.depth_in, 2 * r) + 36.0, radius=r)


def point_segment_distance(px: np.ndarray, py: np.ndarray, s: Segment) -> np.ndarray:
    """Vectorised shortest distance from points to a line segment (handles zero length)."""
    vx, vy = s.x2 - s.x1, s.y2 - s.y1
    l2 = vx * vx + vy * vy
    if l2 == 0.0:
        u = np.zeros_like(px)
    else:
        u = np.clip(((px - s.x1) * vx + (py - s.y1) * vy) / l2, 0.0, 1.0)
    return np.hypot(px - (s.x1 + u * vx), py - (s.y1 + u * vy))


def _first_true(mask: np.ndarray) -> np.ndarray:
    """Index of first True per row, or M (sentinel) if none."""
    m = mask.shape[1]
    return np.where(mask.any(axis=1), mask.argmax(axis=1), m)


@dataclass
class BatchResult:
    outcome: np.ndarray            # final outcome code (incl. horizontal miss)
    plane_outcome: np.ndarray      # outcome in the vertical plane only
    clearance_in: np.ndarray       # min surface gap to target edges before scoring (PASS only)
    event_index: np.ndarray        # sample index of score / impact / end
    event_x: np.ndarray
    event_y: np.ndarray
    event_t: np.ndarray
    entry_angle_deg: np.ndarray    # descent angle below horizontal at event
    apex_y: np.ndarray
    contact: list                  # name of edge hit (or "" / "floor")
    lateral_margin_in: float
    v0: np.ndarray
    theta_deg: np.ndarray
    geometry: TargetGeometry
    trajectory: Trajectory | None = field(default=None, repr=False)

    @property
    def success(self) -> np.ndarray:
        return self.outcome == PASS


def simulate_batch(v0, theta_deg, shooter: ShooterParams, ball: BallParams,
                   target: TargetParams, model=None, keep_trajectory: bool = False) -> BatchResult:
    """Simulate many shots (same geometry, different v0/angle) in one vectorised pass."""
    errs = validate_combination(shooter, ball, target)
    if errs:
        raise ValueError("Invalid parameters:\n - " + "\n - ".join(errs))
    model = model or IdealProjectile()
    r = ball.effective_radius_in
    geom = build_geometry(target, r)

    v0 = np.atleast_1d(np.asarray(v0, float))
    th = np.atleast_1d(np.asarray(theta_deg, float))
    v0, th = np.broadcast_arrays(v0, th)
    v0, th = v0.ravel().copy(), th.ravel().copy()
    b = v0.size

    tr = model.simulate(v0, th, shooter.exit_offset_in, shooter.launch_height_in,
                        geom.x_stop, r / SAMPLES_PER_RADIUS)
    x, y = tr.x, tr.y
    m = x.shape[1]

    # Surface gap to each target edge, shape (S, B, M); negative = overlap.
    gaps = np.stack([point_segment_distance(x, y, s) - r for s in geom.segments])
    gap_min = gaps.min(axis=0)
    gap_seg = gaps.argmin(axis=0)

    in_goal = geom.scored_mask(x, y)
    # Contact while the ball centre is already inside the scoring region is
    # contact with the INSIDE of the cell (it has gone in), not a rim hit.
    i_col = _first_true((gap_min < 0.0) & ~in_goal)
    i_floor = _first_true((y - r < 0.0) & ~in_goal)
    i_score = _first_true(in_goal)
    i_bad = np.minimum(i_col, i_floor)
    passed = i_score < i_bad

    plane = np.empty(b, dtype=int)
    contact = [""] * b
    rows = np.arange(b)
    for k in range(b):  # cheap per-row classification (B is small: one RPM sweep)
        if passed[k]:
            plane[k] = PASS
        elif i_bad[k] < m:
            if i_col[k] <= i_floor[k]:
                seg = geom.segments[gap_seg[k, i_col[k]]]
                contact[k] = seg.name
                plane[k] = SHORT if seg.side == "near" else ABOVE
            else:
                # Landed on the floor: before the target = short, beyond it = flew over.
                contact[k] = "floor"
                plane[k] = SHORT if x[k, i_floor[k]] < geom.x_near else ABOVE
        else:
            # No contact and never scored: path ran past the target -> over it.
            plane[k] = ABOVE if x[k, -1] >= geom.x_near else SHORT

    event = np.where(passed, i_score, np.minimum(i_bad, m - 1))
    event = np.minimum(event, m - 1)

    # Clearance before the scoring event (PASS shots only).
    idx = np.arange(m)[None, :]
    masked = np.where(idx < i_score[:, None], gap_min, np.inf)
    clearance = np.where(passed, masked.min(axis=1), np.nan)
    clearance = np.where(np.isinf(clearance), np.nan, clearance)

    lat = 0.5 * target.opening_width_in - r - abs(target.lateral_offset_in)
    outcome = plane.copy()
    if lat < 0:
        outcome[:] = HMISS

    ex, ey = x[rows, event], y[rows, event]
    evx, evy = tr.vx[rows, event], tr.vy[rows, event]
    return BatchResult(
        outcome=outcome, plane_outcome=plane, clearance_in=clearance,
        event_index=event, event_x=ex, event_y=ey, event_t=tr.t[rows, event],
        entry_angle_deg=np.degrees(np.arctan2(-evy, evx)), apex_y=y.max(axis=1),
        contact=contact, lateral_margin_in=float(lat), v0=v0, theta_deg=th,
        geometry=geom, trajectory=tr if keep_trajectory else None,
    )


@dataclass
class ShotResult:
    """Single-shot result with everything the UI needs."""
    outcome: int
    plane_outcome: int
    label: str
    flywheel_rpm: float
    surface_speed_in_s: float
    launch_speed_in_s: float
    angle_deg: float
    clearance_in: float
    lateral_margin_in: float
    event_x: float
    event_y: float
    event_t: float
    entry_angle_deg: float
    apex_y: float
    contact: str
    geometry: TargetGeometry
    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    event_index: int
    max_sample_step_in: float


def simulate_shot(flywheel_rpm: float, angle_deg: float, shooter: ShooterParams,
                  ball: BallParams, target: TargetParams, launch_model,
                  traj_model=None) -> ShotResult:
    from .physics import flywheel_surface_speed
    v_surf = float(flywheel_surface_speed(flywheel_rpm, shooter.flywheel_radius_in))
    v0 = float(np.asarray(launch_model.launch_speed(flywheel_rpm)))
    br = simulate_batch([v0], [angle_deg], shooter, ball, target, traj_model, keep_trajectory=True)
    tr = br.trajectory
    return ShotResult(
        outcome=int(br.outcome[0]), plane_outcome=int(br.plane_outcome[0]),
        label=OUTCOME_LABELS[int(br.outcome[0])], flywheel_rpm=float(flywheel_rpm),
        surface_speed_in_s=v_surf, launch_speed_in_s=v0, angle_deg=float(angle_deg),
        clearance_in=float(br.clearance_in[0]), lateral_margin_in=br.lateral_margin_in,
        event_x=float(br.event_x[0]), event_y=float(br.event_y[0]), event_t=float(br.event_t[0]),
        entry_angle_deg=float(br.entry_angle_deg[0]), apex_y=float(br.apex_y[0]),
        contact=br.contact[0], geometry=br.geometry, t=tr.t[0], x=tr.x[0], y=tr.y[0],
        event_index=int(br.event_index[0]), max_sample_step_in=tr.max_step_in,
    )
