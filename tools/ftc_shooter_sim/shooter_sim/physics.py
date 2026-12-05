"""Physics models.

Two independent, swappable pieces:

1. Launch-speed model:   flywheel RPM  ->  ball launch speed v0  (in/s)
   * EfficiencyLaunchModel  (Stage 1): v0 = v_surface * efficiency
   * MeasuredLaunchModel    (Stage 2): interpolate measured (RPM, v0) pairs

2. Trajectory model:     (v0, launch angle, launch point) -> sampled path
   * IdealProjectile        (Stage 1): closed-form, no air resistance
   * QuadraticDragProjectile(Stage 2 hook): numerical RK4 with |v|v drag

Anything implementing ``launch_speed(rpm)`` / ``simulate(...)`` with the same
signature can be dropped in without touching the simulation or LUT code.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import G_IN_PER_S2

MAX_SAMPLES = 20000  # hard cap on samples per trajectory (memory safety)


# ==========================================================================
# Flywheel kinematics
# ==========================================================================
def flywheel_surface_speed(rpm, radius_in: float):
    """Tangential speed of the flywheel rim.

    v_surface = 2*pi*r * (RPM / 60)       [in/s when r is in inches]
    """
    if not (math.isfinite(radius_in) and radius_in > 0):
        raise ValueError("Flywheel radius must be a positive finite number.")
    rpm = np.asarray(rpm, dtype=float)
    if np.any(~np.isfinite(rpm)) or np.any(rpm < 0):
        raise ValueError("RPM must be finite and non-negative.")
    return 2.0 * np.pi * radius_in * rpm / 60.0


@dataclass(frozen=True)
class EfficiencyLaunchModel:
    """Stage 1 launch model: v0 = v_surface * efficiency.

    WHY an efficiency is needed: in a single-wheel hooded shooter the ball is
    pinched between a moving wheel and a stationary hood. If it rolled without
    slipping, its centre would move at only ~1/2 of the wheel surface speed.
    Slip, compression and energy loss in the foam/plastic change this further.
    The value is therefore an UNCALIBRATED ASSUMPTION until measured
    (e.g. high-speed video or by fitting measured shot ranges).
    """

    flywheel_radius_in: float
    efficiency: float

    def __post_init__(self):
        if not (math.isfinite(self.efficiency) and 0 < self.efficiency <= 1.0):
            raise ValueError("Launch efficiency must be in (0, 1].")
        if not (math.isfinite(self.flywheel_radius_in) and self.flywheel_radius_in > 0):
            raise ValueError("Flywheel radius must be positive.")

    def launch_speed(self, flywheel_rpm):
        return flywheel_surface_speed(flywheel_rpm, self.flywheel_radius_in) * self.efficiency

    def describe(self) -> str:
        return (f"v0 = 2*pi*{self.flywheel_radius_in:g} in * RPM/60 * {self.efficiency:g} "
                "(efficiency is an uncalibrated assumption)")


@dataclass(frozen=True)
class MeasuredLaunchModel:
    """Stage 2 launch model: piecewise-linear fit of measured (RPM, v0) data.

    Outside the measured RPM range the speed is CLAMPED to the end points
    (no extrapolation); use ``in_range`` to flag such RPMs.
    """

    rpm_points: tuple
    speed_points_in_s: tuple

    def __post_init__(self):
        r = np.asarray(self.rpm_points, float)
        v = np.asarray(self.speed_points_in_s, float)
        if r.shape != v.shape or r.ndim != 1 or r.size < 2:
            raise ValueError("Need >= 2 matching (RPM, speed) points.")
        if np.any(~np.isfinite(r)) or np.any(~np.isfinite(v)):
            raise ValueError("Measured points must be finite.")
        if np.any(np.diff(r) <= 0):
            raise ValueError("Measured RPM points must be strictly increasing.")
        if np.any(v < 0):
            raise ValueError("Measured speeds must be non-negative.")

    def launch_speed(self, flywheel_rpm):
        return np.interp(np.asarray(flywheel_rpm, float), self.rpm_points, self.speed_points_in_s)

    def in_range(self, flywheel_rpm):
        rpm = np.asarray(flywheel_rpm, float)
        return (rpm >= self.rpm_points[0]) & (rpm <= self.rpm_points[-1])

    def describe(self) -> str:
        return f"Interpolated from {len(self.rpm_points)} measured points"


# ==========================================================================
# Trajectories
# ==========================================================================
@dataclass
class Trajectory:
    """Sampled trajectories for a batch of B shots, M samples each.

    All arrays have shape (B, M). Positions are the BALL CENTRE.
    """

    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    vx: np.ndarray
    vy: np.ndarray

    @property
    def max_step_in(self) -> float:
        """Largest distance between consecutive samples (resolution check)."""
        if self.x.shape[1] < 2:
            return 0.0
        return float(np.max(np.hypot(np.diff(self.x, axis=1), np.diff(self.y, axis=1))))


def _prep(v0, theta_deg):
    v0 = np.atleast_1d(np.asarray(v0, float))
    th = np.atleast_1d(np.asarray(theta_deg, float))
    v0, th = np.broadcast_arrays(v0, th)
    if np.any(~np.isfinite(v0)) or np.any(v0 < 0):
        raise ValueError("Launch speeds must be finite and non-negative.")
    if np.any(~np.isfinite(th)) or np.any(np.abs(th) >= 89.999):
        raise ValueError("Launch angles must be finite and strictly between -90 and 90 deg.")
    return v0.astype(float).ravel(), np.radians(th).ravel()


class IdealProjectile:
    """Closed-form drag-free projectile motion.

        x(t) = x0 + v0*cos(theta)*t
        y(t) = y0 + v0*sin(theta)*t - 0.5*g*t^2

    Each trajectory is sampled until the ball centre reaches the floor
    (y = 0) or passes ``x_stop``, whichever is first, with consecutive samples
    no more than ``ds`` inches apart along the path.
    """

    name = "Ideal projectile (no drag)"

    def __init__(self, g: float = G_IN_PER_S2):
        self.g = float(g)

    def simulate(self, v0, theta_deg, x0: float, y0: float, x_stop: float, ds: float) -> Trajectory:
        if ds <= 0:
            raise ValueError("Sample spacing ds must be positive.")
        g = self.g
        v0, th = _prep(v0, theta_deg)
        vx0 = v0 * np.cos(th)
        vy0 = v0 * np.sin(th)

        # Time for centre to fall to y = 0: solve y0 + vy0 t - g t^2/2 = 0 (positive root).
        t_floor = (vy0 + np.sqrt(vy0 ** 2 + 2.0 * g * max(y0, 0.0))) / g
        # Time to reach x_stop horizontally.
        with np.errstate(divide="ignore", invalid="ignore"):
            t_x = np.where(vx0 > 1e-9, (x_stop - x0) / vx0, np.inf)
        t_end = np.maximum(np.minimum(t_floor, t_x), 0.0)

        # Upper bound on speed anywhere above the floor (energy conservation).
        # Each shot gets its OWN fixed time step dt = ds / v_max, so its samples
        # (and therefore its outcome) never depend on which other shots share
        # the batch. Shorter shots simply repeat their final sample.
        v_max = np.maximum(np.sqrt(v0 ** 2 + 2.0 * g * max(y0, 0.0)), 1e-9)
        dt = ds / v_max
        n_need = np.ceil(t_end / dt).astype(int) + 1
        m = int(min(max(int(n_need.max(initial=2)), 2), MAX_SAMPLES))
        if n_need.max(initial=0) > MAX_SAMPLES:      # extremely long shot: coarsen that row only
            dt = np.maximum(dt, t_end / (MAX_SAMPLES - 1))
        k = np.arange(m)
        t = np.minimum(k[None, :] * dt[:, None], t_end[:, None])
        x = x0 + vx0[:, None] * t
        y = y0 + vy0[:, None] * t - 0.5 * g * t ** 2
        vx = np.broadcast_to(vx0[:, None], t.shape).copy()
        vy = vy0[:, None] - g * t
        return Trajectory(t, x, y, vx, vy)


class QuadraticDragProjectile:
    """Projectile with quadratic air drag (Stage 2 hook; OFF by default).

        a = (0, -g) - k * |v| * v,     k = rho * Cd * A / (2 m)   [1/in]

    Integrated with fixed-step RK4 (dt <= ``dt_max``), then densely resampled
    with cubic Hermite interpolation so samples are <= ``ds`` apart.
    With k = 0 it reproduces IdealProjectile (verified in tests).
    """

    name = "Quadratic drag (RK4)"

    def __init__(self, k_per_in: float, g: float = G_IN_PER_S2, dt_max: float = 0.002,
                 t_max: float = 10.0):
        if not (math.isfinite(k_per_in) and k_per_in >= 0):
            raise ValueError("Drag constant k must be finite and >= 0.")
        self.k = float(k_per_in)
        self.g = float(g)
        self.dt_max = float(dt_max)
        self.t_max = float(t_max)

    def _acc(self, vx, vy):
        sp = np.hypot(vx, vy)
        return -self.k * sp * vx, -self.g - self.k * sp * vy

    def simulate(self, v0, theta_deg, x0: float, y0: float, x_stop: float, ds: float) -> Trajectory:
        if ds <= 0:
            raise ValueError("Sample spacing ds must be positive.")
        v0, th = _prep(v0, theta_deg)
        b = v0.size
        x = np.full(b, float(x0)); y = np.full(b, float(y0))
        vx = v0 * np.cos(th); vy = v0 * np.sin(th)
        t = np.zeros(b)
        dt = self.dt_max
        xs, ys, vxs, vys, ts = [x.copy()], [y.copy()], [vx.copy()], [vy.copy()], [t.copy()]
        active = np.ones(b, bool)
        n_steps = int(self.t_max / dt)
        for _ in range(n_steps):
            if not active.any():
                break
            # RK4 on state (x, y, vx, vy)
            a1x, a1y = self._acc(vx, vy)
            a2x, a2y = self._acc(vx + 0.5 * dt * a1x, vy + 0.5 * dt * a1y)
            a3x, a3y = self._acc(vx + 0.5 * dt * a2x, vy + 0.5 * dt * a2y)
            a4x, a4y = self._acc(vx + dt * a3x, vy + dt * a3y)
            nx = x + dt / 6 * (vx + 2 * (vx + 0.5 * dt * a1x) + 2 * (vx + 0.5 * dt * a2x) + (vx + dt * a3x))
            ny = y + dt / 6 * (vy + 2 * (vy + 0.5 * dt * a1y) + 2 * (vy + 0.5 * dt * a2y) + (vy + dt * a3y))
            nvx = vx + dt / 6 * (a1x + 2 * a2x + 2 * a3x + a4x)
            nvy = vy + dt / 6 * (a1y + 2 * a2y + 2 * a3y + a4y)
            # Frozen (finished) shots keep their last state.
            x = np.where(active, nx, x); y = np.where(active, ny, y)
            vx = np.where(active, nvx, vx); vy = np.where(active, nvy, vy)
            t = np.where(active, t + dt, t)
            xs.append(x.copy()); ys.append(y.copy()); vxs.append(vx.copy()); vys.append(vy.copy())
            ts.append(t.copy())
            active &= (y > 0) & (x < x_stop)

        X = np.stack(xs, 1); Y = np.stack(ys, 1)
        VX = np.stack(vxs, 1); VY = np.stack(vys, 1); T = np.stack(ts, 1)

        # Dense resampling (cubic Hermite on position, linear on velocity).
        # Sub-step count uses a fixed speed reference (>= any FTC-scale launch)
        # so it does not depend on the other shots in the batch.
        v_ref = max(1500.0, float(np.max(np.hypot(VX[:, 0], VY[:, 0]), initial=0.0)))
        n_sub = int(min(max(math.ceil(dt * v_ref / ds), 1),
                        max(MAX_SAMPLES // max(X.shape[1], 1), 1)))
        if n_sub > 1:
            s = np.linspace(0, 1, n_sub, endpoint=False)
            h00 = 2 * s**3 - 3 * s**2 + 1; h10 = s**3 - 2 * s**2 + s
            h01 = -2 * s**3 + 3 * s**2;    h11 = s**3 - s**2
            dT = np.diff(T, axis=1)[..., None]

            def herm(P, V):
                p0, p1 = P[:, :-1, None], P[:, 1:, None]
                m0, m1 = V[:, :-1, None] * dT, V[:, 1:, None] * dT
                out = h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1
                return np.concatenate([out.reshape(b, -1), P[:, -1:]], axis=1)

            def lin(P):
                out = P[:, :-1, None] + s * (P[:, 1:, None] - P[:, :-1, None])
                return np.concatenate([out.reshape(b, -1), P[:, -1:]], axis=1)

            X, Y = herm(X, VX), herm(Y, VY)
            VX, VY, T = lin(VX), lin(VY), lin(T)
        return Trajectory(T, X, Y, VX, VY)


def drag_constant_from_ball(mass_lb: float, diameter_in: float, cd: float = 0.5,
                            air_density_lb_per_in3: float = 4.33e-5) -> float:
    """Convenience: k = rho*Cd*A/(2m) in 1/in (Stage 2; needs measured mass & Cd).

    Default air density ~1.2 kg/m^3 = 4.33e-5 lb/in^3. Cd ~0.5 is a generic
    sphere value - an ASSUMPTION, not a measurement.
    """
    if mass_lb <= 0 or diameter_in <= 0 or cd < 0:
        raise ValueError("Mass and diameter must be positive, Cd non-negative.")
    area = math.pi * (diameter_in / 2) ** 2
    return air_density_lb_per_in3 * cd * area / (2.0 * mass_lb)
