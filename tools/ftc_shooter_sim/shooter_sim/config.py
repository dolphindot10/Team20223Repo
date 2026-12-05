"""Parameter containers, defaults and validation.

Every number that is NOT a measured/official value is marked ASSUMPTION or
PLACEHOLDER. Replace those as you collect real measurements.

Each dataclass has a ``validate()`` method that returns a list of
human-readable error strings (empty list == valid). Simulation code calls
``ensure_valid()`` which raises ``ValueError`` with all messages joined, so
bad inputs fail loudly instead of producing silent nonsense.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

# --------------------------------------------------------------------------
# Physical constants
# --------------------------------------------------------------------------
# Standard gravity 9.80665 m/s^2 expressed in inches/s^2 (9.80665 / 0.0254).
G_IN_PER_S2: float = 386.08858

# --------------------------------------------------------------------------
# Official / published reference values (2026-2027 BIOBUZZ competition manual,
# Section 9). Dimensions in the manual are nominal with +/- 1 in tolerance.
# --------------------------------------------------------------------------
OFFICIAL_CELL_OPENING_WIDTH_IN = 20.0   # CELL opening ~20 in wide
OFFICIAL_CELL_OPENING_HEIGHT_IN = 14.0  # CELL opening ~14 in "tall"
OFFICIAL_CELL_DEPTH_IN = 12.0           # CELL depth 12 in
OFFICIAL_HIVE_PIVOT_HEIGHT_IN = 43.95   # HIVE pivot axis height above TILES
POLLEN_DIAMETER_IN = 2.8                # POLLEN ~2.8 in (not perfectly spherical)
NECTAR_DIAMETER_IN = 3.6                # NECTAR ~3.6 in

BALL_PRESETS = {
    "POLLEN (~2.8 in, official nominal)": POLLEN_DIAMETER_IN,
    "NECTAR (~3.6 in, official nominal)": NECTAR_DIAMETER_IN,
    "Custom": None,
}

TARGET_MODES = ("top", "vertical")


def _finite(*vals: float) -> bool:
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in vals)


def ensure_valid(*objs) -> None:
    """Raise ValueError listing every validation problem of the given objects."""
    errors: list[str] = []
    for o in objs:
        errors.extend(o.validate())
    if errors:
        raise ValueError("Invalid parameters:\n - " + "\n - ".join(errors))


# --------------------------------------------------------------------------
# Shooter
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class ShooterParams:
    """Shooter mechanical parameters.

    Two goBILDA 5203 bare motors drive ONE shared flywheel shaft. Two motors
    add torque (helping hold speed under load) - they do NOT add RPM, so the
    flywheel speed is simply motor RPM x gear ratio.
    """

    flywheel_radius_in: float = 1.8
    launch_height_in: float = 12.2           # height of ball centre at shooter exit
    launch_efficiency: float = 0.50          # ASSUMPTION (uncalibrated): v0 / v_surface
    gear_ratio: float = 1.0                  # flywheel revs per motor rev (1:1)
    motor_free_speed_rpm: float = 6000.0     # 5203 bare motor, no-load @ 12 V
    assumed_max_loaded_rpm: float = 5000.0   # ASSUMPTION: speed reachable under shot load
    exit_offset_in: float = 0.0              # shooter exit ahead of robot reference point

    @property
    def flywheel_free_speed_rpm(self) -> float:
        return self.motor_free_speed_rpm * self.gear_ratio

    def flywheel_to_motor_rpm(self, flywheel_rpm):
        return flywheel_rpm / self.gear_ratio

    def validate(self) -> list[str]:
        e: list[str] = []
        if not _finite(self.flywheel_radius_in, self.launch_height_in, self.launch_efficiency,
                       self.gear_ratio, self.motor_free_speed_rpm,
                       self.assumed_max_loaded_rpm, self.exit_offset_in):
            return ["Shooter parameters must be finite numbers."]
        if not 0.1 <= self.flywheel_radius_in <= 12:
            e.append("Flywheel radius must be between 0.1 and 12 in.")
        if not 0 <= self.launch_height_in <= 120:
            e.append("Launch height must be between 0 and 120 in.")
        if not 0 < self.launch_efficiency <= 1.0:
            e.append("Launch efficiency must be in (0, 1].")
        if not 0.05 <= self.gear_ratio <= 20:
            e.append("Gear ratio must be between 0.05 and 20.")
        if self.motor_free_speed_rpm <= 0:
            e.append("Motor free speed must be positive.")
        if not 0 < self.assumed_max_loaded_rpm <= self.flywheel_free_speed_rpm:
            e.append("Assumed max loaded RPM must be > 0 and <= flywheel free speed "
                     f"({self.flywheel_free_speed_rpm:.0f}).")
        if not -60 <= self.exit_offset_in <= 60:
            e.append("Shooter exit offset must be between -60 and 60 in.")
        return e


# --------------------------------------------------------------------------
# Game element
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class BallParams:
    """Game element treated as a sphere with an *effective* diameter.

    ``size_allowance_in`` is added to the nominal diameter to cover
    out-of-roundness, size variation and deformation (ASSUMPTION). All fit
    checks use the effective radius, never a point.
    """

    name: str = "POLLEN"
    diameter_in: float = POLLEN_DIAMETER_IN
    size_allowance_in: float = 0.2           # ASSUMPTION

    @property
    def effective_diameter_in(self) -> float:
        return self.diameter_in + self.size_allowance_in

    @property
    def effective_radius_in(self) -> float:
        return 0.5 * self.effective_diameter_in

    def validate(self) -> list[str]:
        e: list[str] = []
        if not _finite(self.diameter_in, self.size_allowance_in):
            return ["Ball parameters must be finite numbers."]
        if not 0.5 <= self.diameter_in <= 12:
            e.append("Ball diameter must be between 0.5 and 12 in.")
        if not 0 <= self.size_allowance_in <= 3:
            e.append("Ball size allowance must be between 0 and 3 in.")
        return e


# --------------------------------------------------------------------------
# Target (HIVE CELL)
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class TargetParams:
    """HIVE opening geometry in the vertical plane of the shot.

    Coordinate system: x = horizontal distance forward from the ROBOT
    REFERENCE POINT (the point your odometry/LUT distance is measured from),
    y = height above the floor tiles. Lateral (sideways) direction is handled
    separately because the trajectory is 2-D.

    mode = "top"      : upward-facing CELL (how BIOBUZZ is scored). The opening
                        is a horizontal rectangle at ``rim_height_in``; its near
                        edge is ``distance_in`` away and it extends
                        ``opening_length_in`` along the shot direction.
    mode = "vertical" : a window in a vertical wall at x = ``distance_in``,
                        from ``bottom_height_in`` to bottom + ``opening_height_in``.
    """

    mode: str = "top"
    distance_in: float = 72.0                 # robot reference -> near edge / front face
    opening_width_in: float = OFFICIAL_CELL_OPENING_WIDTH_IN    # lateral width
    lateral_offset_in: float = 0.0            # aim error sideways at the target

    # top mode
    opening_length_in: float = OFFICIAL_CELL_OPENING_HEIGHT_IN  # along shot (verify orientation)
    rim_height_in: float = OFFICIAL_HIVE_PIVOT_HEIGHT_IN        # PLACEHOLDER - measure the rim
    back_wall_height_in: float = 0.0          # far wall height ABOVE the rim (0 = flush)

    # vertical mode
    opening_height_in: float = OFFICIAL_CELL_OPENING_HEIGHT_IN
    bottom_height_in: float = OFFICIAL_HIVE_PIVOT_HEIGHT_IN - 7.0  # PLACEHOLDER
    upper_wall_height_in: float = 12.0        # solid face above the window (ASSUMPTION)

    depth_in: float = OFFICIAL_CELL_DEPTH_IN  # drawing only

    def with_distance(self, distance_in: float) -> "TargetParams":
        return replace(self, distance_in=float(distance_in))

    def validate(self) -> list[str]:
        e: list[str] = []
        if self.mode not in TARGET_MODES:
            return [f"Target mode must be one of {TARGET_MODES}."]
        nums = (self.distance_in, self.opening_width_in, self.lateral_offset_in,
                self.opening_length_in, self.rim_height_in, self.back_wall_height_in,
                self.opening_height_in, self.bottom_height_in, self.upper_wall_height_in,
                self.depth_in)
        if not _finite(*nums):
            return ["Target parameters must be finite numbers."]
        if not 1 <= self.distance_in <= 400:
            e.append("Shooting distance must be between 1 and 400 in.")
        if not 0.5 <= self.opening_width_in <= 120:
            e.append("Opening width must be between 0.5 and 120 in.")
        if abs(self.lateral_offset_in) > 60:
            e.append("Lateral offset must be within +/-60 in.")
        if self.mode == "top":
            if not 0.5 <= self.opening_length_in <= 120:
                e.append("Opening length must be between 0.5 and 120 in.")
            if not 0 < self.rim_height_in <= 200:
                e.append("Rim height must be between 0 and 200 in.")
            if not 0 <= self.back_wall_height_in <= 100:
                e.append("Back wall height must be between 0 and 100 in.")
        else:
            if not 0.5 <= self.opening_height_in <= 120:
                e.append("Opening height must be between 0.5 and 120 in.")
            if not 0 <= self.bottom_height_in <= 200:
                e.append("Opening bottom height must be between 0 and 200 in.")
            if not 0 <= self.upper_wall_height_in <= 100:
                e.append("Upper wall height must be between 0 and 100 in.")
        if not 0 <= self.depth_in <= 100:
            e.append("Depth must be between 0 and 100 in.")
        return e


def validate_combination(shooter: ShooterParams, ball: BallParams,
                         target: TargetParams) -> list[str]:
    """Cross-object checks (things that are only invalid in combination)."""
    e = shooter.validate() + ball.validate() + target.validate()
    if e:
        return e
    r = ball.effective_radius_in
    if shooter.launch_height_in < r:
        e.append("Launch height is below the ball radius (ball would start inside the floor).")
    if shooter.exit_offset_in + r >= target.distance_in:
        e.append("Shooter exit (plus ball radius) is at or past the target's near edge; "
                 "increase distance or reduce exit offset.")
    return e


def frange(start: float, stop: float, step: float) -> list[float]:
    """Inclusive float range without accumulating floating-point error."""
    if not _finite(start, stop, step) or step <= 0:
        raise ValueError("Range needs finite start/stop and a positive step.")
    if stop < start:
        raise ValueError("Range stop must be >= start.")
    n = int(math.floor((stop - start) / step + 1e-9)) + 1
    return [round(start + i * step, 9) for i in range(n)]

