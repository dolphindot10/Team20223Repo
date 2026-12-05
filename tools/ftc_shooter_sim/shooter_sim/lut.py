"""Automatic lookup-table (LUT) generation.

Algorithm
---------
For each shooting distance:

1. COARSE SEARCH. Simulate every (launch angle, flywheel RPM) pair on the
   user's grid. This finds where shots go in and gives a cheap pre-ranking.

2. CANDIDATE POOL. Keep the best few passing cells per angle (pre-ranked by a
   grid-based margin estimate), then the top ``verify_pool`` overall.

3. VERIFICATION BY DIRECT SIMULATION (``verify_config``). For each candidate:
     * Simulate a dense 2-D box of COMBINED perturbations:
           RPM   x (1 + f),   f  in [-cap*tol_rpm, +cap*tol_rpm]
           angle + d,          d  in [-cap*tol_ang, +cap*tol_ang]
       including every corner (e.g. +3 % RPM together with -1 deg).
     * ROBUST  <=>  every sampled point with |f| <= tol_rpm AND |d| <= tol_ang
       passes. One failure anywhere in the box (edges, corners, interior)
       makes it MARGINAL.
     * Robustness score = largest scale s (tolerance-box units) such that the
       whole box scaled by s passes. s >= 1  <=>  robust (same test).
     * RPM margin / angle margin = single-axis margins (other variable at
       nominal), found by stepping outward on the same sample points and
       then bisecting between the last pass and first failure. Reported as
       the SMALLER of the two sides, i.e. a true +/- value, and only ever
       a distance that was actually simulated and passed.

   Consequences (enforced by tests):
     robust  =>  RPM margin % >= tol_rpm  and  angle margin >= tol_ang
     RPM margin % < tol_rpm  or  angle margin < tol_ang  =>  NOT robust
   Axis margins can both exceed the tolerances while a CORNER fails; such
   rows are marginal and the failing point is shown in "Worst Failure".

4. RANK verified candidates: robust first, then robustness score, then
   edge clearance, then lower RPM. Pick the top N at least
   ``diversity_angle_deg`` apart.

Sampling caveat: perturbations are checked at discrete points (default
0.5 % RPM and 0.25 deg spacing, finer at margin boundaries via bisection).
A failure region thinner than the spacing could be missed; increase the
sample density settings for a stricter check.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
import pandas as pd

from .calibration import ServoCalibration
from .config import BallParams, ShooterParams, TargetParams, frange
from .physics import IdealProjectile
from .simulation import PASS, simulate_batch


@dataclass(frozen=True)
class LUTSettings:
    distance_min_in: float = 24.0
    distance_max_in: float = 120.0
    distance_step_in: float = 6.0
    rpm_min: float = 1000.0
    rpm_max: float = 5000.0
    rpm_step: float = 25.0
    angle_min_deg: float = 20.0
    angle_max_deg: float = 75.0
    angle_step_deg: float = 1.0
    configs_per_distance: int = 3
    rpm_tolerance_pct: float = 3.0      # +/- RPM error the shot must survive
    angle_tolerance_deg: float = 1.0    # +/- launch-angle error the shot must survive
    min_clearance_in: float = 0.0       # a "pass" needs at least this edge clearance
    diversity_angle_deg: float = 5.0
    # --- verification density ---
    rpm_samples_per_tol: int = 6        # samples between nominal and +tol (0.5 % for 3 %)
    angle_samples_per_tol: int = 4      # samples between nominal and +tol (0.25 deg for 1 deg)
    margin_cap: float = 1.5             # search margins out to cap x tolerance
    verify_pool: int = 24               # candidates verified per distance
    bisection_steps: int = 10

    def validate(self, shooter: ShooterParams | None = None) -> list[str]:
        e = []
        try:
            r = frange(self.rpm_min, self.rpm_max, self.rpm_step)
            a = frange(self.angle_min_deg, self.angle_max_deg, self.angle_step_deg)
            d = frange(self.distance_min_in, self.distance_max_in, self.distance_step_in)
        except ValueError as ex:
            return [f"LUT range error: {ex}"]
        if self.distance_min_in <= 0:
            e.append("Minimum distance must be positive.")
        if self.rpm_min < 0:
            e.append("Minimum RPM must be >= 0.")
        if shooter is not None and self.rpm_max > shooter.flywheel_free_speed_rpm:
            e.append(f"Max RPM exceeds flywheel free speed ({shooter.flywheel_free_speed_rpm:.0f}).")
        if not (0 < self.angle_min_deg and self.angle_max_deg < 89.9):
            e.append("Angles must be within (0, 89.9) deg.")
        if len(r) < 3 or len(a) < 3:
            e.append("Need at least 3 RPM values and 3 angle values.")
        n = len(d) * len(r) * len(a)
        if n > 3_000_000:
            e.append(f"Search grid too large ({n:,} shots). Increase step sizes.")
        if not 1 <= self.configs_per_distance <= 20:
            e.append("Configurations per distance must be 1-20.")
        if not 0 < self.rpm_tolerance_pct <= 50:
            e.append("RPM tolerance must be in (0, 50] %.")
        if not 0 < self.angle_tolerance_deg <= 20:
            e.append("Angle tolerance must be in (0, 20] deg.")
        if self.diversity_angle_deg < 0 or self.min_clearance_in < 0:
            e.append("Diversity spacing and minimum clearance must be >= 0.")
        if not (2 <= self.rpm_samples_per_tol <= 50 and 2 <= self.angle_samples_per_tol <= 50):
            e.append("Perturbation samples per tolerance must be 2-50.")
        if not 1.0 <= self.margin_cap <= 5.0:
            e.append("Margin search cap must be 1-5 x tolerance.")
        if not 1 <= self.verify_pool <= 500:
            e.append("Verification pool must be 1-500.")
        if not 0 <= self.bisection_steps <= 30:
            e.append("Bisection steps must be 0-30.")
        return e


# ==========================================================================
# Helpers
# ==========================================================================
def band_margin(success: np.ndarray, axis: int) -> np.ndarray:
    """For each True cell: grid steps you can move in BOTH directions along
    ``axis`` and stay True (grid edges count as False). False cells get -1.
    Used only for the cheap pre-ranking, never for the reported margins."""
    s = np.moveaxis(success, axis, -1)
    n = s.shape[-1]
    left = np.full(s.shape, -1, int)
    right = np.full(s.shape, n, int)
    last = np.full(s.shape[:-1], -1, int)
    for i in range(n):
        last = np.where(s[..., i], last, i)
        left[..., i] = last
    last = np.full(s.shape[:-1], n, int)
    for i in range(n - 1, -1, -1):
        last = np.where(s[..., i], last, i)
        right[..., i] = last
    idx = np.arange(n)
    m = np.minimum(idx - left, right - idx) - 1
    m = np.where(s, m, -1)
    return np.moveaxis(m, -1, axis)


def _floor2(x: float) -> float:
    """Round DOWN to 2 decimals (displayed margins never overstate)."""
    return math.floor(x * 100 + 1e-9) / 100


def _passes(rpm, angle, shooter, ball, target, launch_model, traj_model, min_clearance) -> np.ndarray:
    """Vectorised pass test shared by the grid search and verification."""
    rpm = np.atleast_1d(np.asarray(rpm, float))
    angle = np.atleast_1d(np.asarray(angle, float))
    rpm, angle = np.broadcast_arrays(rpm, angle)
    ok = np.zeros(rpm.shape, bool)
    # Physically impossible perturbations (negative RPM, angle outside (0, 89.9))
    # count as failures rather than crashing.
    valid = (rpm >= 0) & (angle > 0) & (angle < 89.9)
    if valid.any():
        br = simulate_batch(launch_model.launch_speed(rpm[valid]), angle[valid],
                            shooter, ball, target, traj_model)
        ok[valid] = br.success & (np.nan_to_num(br.clearance_in, nan=-1.0) >= min_clearance)
    return ok


# ==========================================================================
# Verification of one configuration
# ==========================================================================
@dataclass
class RobustnessReport:
    robust: bool
    score: float                 # largest passing box scale (tolerance units), capped
    score_capped: bool
    rpm_margin_lo_pct: float     # tested passing margin below nominal (%)
    rpm_margin_hi_pct: float
    angle_margin_lo_deg: float
    angle_margin_hi_deg: float
    rpm_margin_capped: bool
    angle_margin_capped: bool
    worst_failure: tuple | None  # (dRPM %, dAngle deg) of the failure closest to nominal
    n_tested: int

    @property
    def rpm_margin_pct(self) -> float:
        return min(self.rpm_margin_lo_pct, self.rpm_margin_hi_pct)

    @property
    def angle_margin_deg(self) -> float:
        return min(self.angle_margin_lo_deg, self.angle_margin_hi_deg)


def verify_config(rpm: float, angle: float, shooter: ShooterParams, ball: BallParams,
                  target: TargetParams, settings: LUTSettings, launch_model,
                  traj_model=None) -> RobustnessReport:
    """Directly simulate RPM and angle perturbations (alone and combined)."""
    traj_model = traj_model or IdealProjectile()
    nr, na = settings.rpm_samples_per_tol, settings.angle_samples_per_tol
    tr, ta = settings.rpm_tolerance_pct, settings.angle_tolerance_deg
    kr, ka = int(math.ceil(settings.margin_cap * nr)), int(math.ceil(settings.margin_cap * na))
    test = lambda rr, aa: _passes(rr, aa, shooter, ball, target, launch_model, traj_model,
                                  settings.min_clearance_in)

    # ---- 2-D combined perturbation box (integer lattice) ----------------
    I, J = np.meshgrid(np.arange(-kr, kr + 1), np.arange(-ka, ka + 1), indexing="ij")
    f_pct = I / nr * tr                          # RPM change in %
    d_deg = J / na * ta                          # angle change in deg
    ok = test(rpm * (1 + f_pct / 100.0), angle + d_deg)
    n_tested = ok.size
    if not ok[kr, ka]:                           # nominal itself must pass
        return RobustnessReport(False, 0.0, False, 0, 0, 0, 0, False, False, (0.0, 0.0), n_tested)

    # Box level of each point in tolerance units (Chebyshev norm). Exact
    # rational comparison: level = max(|i|/nr, |j|/na).
    level = np.maximum(np.abs(I) / nr, np.abs(J) / na)
    inside_tol = (np.abs(I) <= nr) & (np.abs(J) <= na)   # integer test, no float edge issues
    robust = bool(ok[inside_tol].all())
    if ok.all():
        score, capped, worst = float(level.max()), True, None
    else:
        lf = level[~ok].min()                    # nearest failing box level
        score = float(level[ok & (level < lf)].max(initial=0.0))
        capped = False
        cand = np.argwhere(~ok & (level == lf))[0]
        worst = (float(f_pct[tuple(cand)]), float(d_deg[tuple(cand)]))
    # By construction score >= 1  <=>  robust: the level-1 ring is exactly the
    # tolerance-box boundary (|i| = nr or |j| = na), so both use the same points.

    # ---- single-axis margins: step out on the lattice, then bisect -------
    def axis_margin(line_ok: np.ndarray, center: int, sign: int):
        """Largest k (lattice steps) with all of center..center+sign*k passing;
        returns (k, capped)."""
        k = 0
        n_side = (len(line_ok) - 1) // 2
        while k < n_side and line_ok[center + sign * (k + 1)]:
            k += 1
        return k, k == n_side

    rpm_line, ang_line = ok[:, ka], ok[kr, :]
    res = {}
    jobs = []  # (key, unit, lo_units, hi_units) for bisection
    for key, line, ctr, n_per, sign in (("rlo", rpm_line, kr, nr, -1), ("rhi", rpm_line, kr, nr, 1),
                                        ("alo", ang_line, ka, na, -1), ("ahi", ang_line, ka, na, 1)):
        k, cap = axis_margin(line, ctr, sign)
        res[key] = [k / n_per, cap]              # margin in tolerance units
        if not cap:
            jobs.append([key, k / n_per, (k + 1) / n_per])

    # Bisection between last lattice pass and first lattice failure (all 4
    # directions batched). Only points that actually pass extend a margin.
    for _ in range(settings.bisection_steps if jobs else 0):
        mids = [(lo + hi) / 2 for _, lo, hi in jobs]
        rr, aa = [], []
        for (key, _, _), u in zip(jobs, mids):
            sgn = -1 if key.endswith("lo") else 1
            if key[0] == "r":
                rr.append(rpm * (1 + sgn * u * tr / 100.0)); aa.append(angle)
            else:
                rr.append(rpm); aa.append(angle + sgn * u * ta)
        res_ok = test(np.array(rr), np.array(aa))
        n_tested += len(rr)
        for job, u, good in zip(jobs, mids, res_ok):
            if good:
                job[1] = u
            else:
                job[2] = u
    for key, lo, _ in jobs:
        res[key][0] = lo

    return RobustnessReport(
        robust=robust, score=score, score_capped=capped,
        rpm_margin_lo_pct=res["rlo"][0] * tr, rpm_margin_hi_pct=res["rhi"][0] * tr,
        angle_margin_lo_deg=res["alo"][0] * ta, angle_margin_hi_deg=res["ahi"][0] * ta,
        rpm_margin_capped=res["rlo"][1] and res["rhi"][1],
        angle_margin_capped=res["alo"][1] and res["ahi"][1],
        worst_failure=worst, n_tested=n_tested,
    )


# ==========================================================================
# Grid search + LUT
# ==========================================================================
SCHEMA = [
    "Distance (in)", "Rank", "Optimal RPM", "Motor RPM", "Launch Angle (deg)",
    "Servo Position", "Predicted Result", "Robustness", "RPM Margin (+/- rpm)",
    "RPM Margin (%)", "Angle Margin (+/- deg)", "Worst Failure", "Clearance (in)",
    "Launch Speed (in/s)", "Flight Time (s)", "Entry Angle (deg)", "Apex (in)",
    "Points Tested", "Notes",
]


def solve_distance(distance_in: float, shooter: ShooterParams, ball: BallParams,
                   target: TargetParams, settings: LUTSettings, launch_model,
                   traj_model=None):
    """Coarse grid for one distance.
    Returns (rpms, angles, v0, success, clearance, flight_time, entry_angle, apex)."""
    traj_model = traj_model or IdealProjectile()
    tgt = target.with_distance(distance_in)
    rpms = np.array(frange(settings.rpm_min, settings.rpm_max, settings.rpm_step))
    angles = np.array(frange(settings.angle_min_deg, settings.angle_max_deg, settings.angle_step_deg))
    v0 = np.asarray(launch_model.launch_speed(rpms), float)

    na, nr = len(angles), len(rpms)
    succ = np.zeros((na, nr), bool)
    clear = np.full((na, nr), np.nan)
    t_ev = np.full((na, nr), np.nan); ent = np.full((na, nr), np.nan); apex = np.full((na, nr), np.nan)
    for i, a in enumerate(angles):
        br = simulate_batch(v0, np.full(nr, a), shooter, ball, tgt, traj_model)
        succ[i] = br.success & (np.nan_to_num(br.clearance_in, nan=-1.0) >= settings.min_clearance_in)
        clear[i] = br.clearance_in
        t_ev[i] = br.event_t; ent[i] = br.entry_angle_deg; apex[i] = br.apex_y
    return rpms, angles, v0, succ, clear, t_ev, ent, apex


def _candidate_pool(rpms, angles, succ, clear, settings) -> list:
    """Pre-rank passing grid cells (cheap, grid-based) and return (a_idx, r_idx) pairs."""
    rpm_m = band_margin(succ, axis=1) * settings.rpm_step
    ang_m = band_margin(succ, axis=0) * settings.angle_step_deg
    with np.errstate(divide="ignore", invalid="ignore"):
        est = np.minimum(100.0 * rpm_m / rpms[None, :] / settings.rpm_tolerance_pct,
                         ang_m / settings.angle_tolerance_deg)
    ai, ri = np.nonzero(succ)
    if ai.size == 0:
        return []
    key_est = np.nan_to_num(est[ai, ri], nan=-1e9)
    key_clr = np.nan_to_num(clear[ai, ri], nan=-1e9)
    order = np.lexsort((rpms[ri], -key_clr, -key_est))
    per_angle: dict = {}
    pool = []
    for k in order:
        a = int(ai[k])
        if per_angle.get(a, 0) >= 2:      # at most 2 per angle -> angle variety
            continue
        per_angle[a] = per_angle.get(a, 0) + 1
        pool.append((a, int(ri[k])))
        if len(pool) >= settings.verify_pool:
            break
    return pool


def generate_lut(shooter: ShooterParams, ball: BallParams, target: TargetParams,
                 settings: LUTSettings, launch_model, servo_cal: ServoCalibration,
                 traj_model=None, progress=None) -> pd.DataFrame:
    """Search every distance and return the LUT as a DataFrame (schema = SCHEMA)."""
    errs = settings.validate(shooter)
    if errs:
        raise ValueError("Invalid LUT settings:\n - " + "\n - ".join(errs))
    traj_model = traj_model or IdealProjectile()
    distances = frange(settings.distance_min_in, settings.distance_max_in, settings.distance_step_in)
    rows = []
    for di, d in enumerate(distances):
        if progress:
            progress(di / len(distances), f"Distance {d:g} in")
        try:
            rpms, angles, v0, succ, clear, t_ev, ent, apex = solve_distance(
                d, shooter, ball, target, settings, launch_model, traj_model)
        except ValueError as ex:
            rows.append(_empty_row(d, f"Skipped: {str(ex).splitlines()[-1].strip(' -')}"))
            continue
        pool = _candidate_pool(rpms, angles, succ, clear, settings)
        if not pool:
            rows.append(_empty_row(d, "NO SOLUTION in search range (try wider RPM/angle range)"))
            continue

        tgt = target.with_distance(d)
        verified = []
        for a, r in pool:
            rep = verify_config(float(rpms[r]), float(angles[a]), shooter, ball, tgt, settings,
                                launch_model, traj_model)
            verified.append((a, r, rep))
        verified.sort(key=lambda v: (not v[2].robust, -v[2].score,
                                     -np.nan_to_num(clear[v[0], v[1]], nan=-1e9), rpms[v[1]]))
        picked = []
        for a, r, rep in verified:
            if any(abs(angles[a] - angles[pa]) < settings.diversity_angle_deg - 1e-9 for pa, _, _ in picked):
                continue
            picked.append((a, r, rep))
            if len(picked) >= settings.configs_per_distance:
                break

        for rank, (a, r, rep) in enumerate(picked, 1):
            rpm, ang = float(rpms[r]), float(angles[a])
            notes = []
            if not rep.robust and rep.rpm_margin_pct >= settings.rpm_tolerance_pct \
                    and rep.angle_margin_deg >= settings.angle_tolerance_deg:
                notes.append("each axis OK alone, fails a combined RPM+angle corner")
            if rpm * (1 + settings.rpm_tolerance_pct / 100) > shooter.assumed_max_loaded_rpm:
                notes.append("RPM + tolerance above assumed max loaded speed")
            if r == 0 or r == len(rpms) - 1 or a == 0 or a == len(angles) - 1:
                notes.append("at search-range edge")
            capped = [n for n, c in (("RPM", rep.rpm_margin_capped), ("angle", rep.angle_margin_capped)) if c]
            if capped:
                notes.append(f"{' & '.join(capped)} margin >= value shown "
                             f"(search stops at {settings.margin_cap:g}x tolerance)")
            servo = float(servo_cal.angle_to_servo(ang))
            if not np.isfinite(servo):
                notes.append("angle outside servo calibration")
            rpm_pct = _floor2(rep.rpm_margin_pct)
            wf = rep.worst_failure
            rows.append({
                "Distance (in)": d, "Rank": rank, "Optimal RPM": rpm,
                "Motor RPM": float(shooter.flywheel_to_motor_rpm(rpm)),
                "Launch Angle (deg)": ang,
                "Servo Position": round(servo, 4) if np.isfinite(servo) else np.nan,
                "Predicted Result": "PASS (robust)" if rep.robust else "PASS (marginal)",
                "Robustness": _floor2(rep.score),
                "RPM Margin (+/- rpm)": math.floor(rpm * rep.rpm_margin_pct / 100 + 1e-9),
                "RPM Margin (%)": rpm_pct,
                "Angle Margin (+/- deg)": _floor2(rep.angle_margin_deg),
                "Worst Failure": "none in search box" if wf is None
                                 else f"{wf[0]:+.2f}% RPM, {wf[1]:+.2f} deg",
                "Clearance (in)": round(float(clear[a, r]), 3),
                "Launch Speed (in/s)": round(float(v0[r]), 1),
                "Flight Time (s)": round(float(t_ev[a, r]), 3),
                "Entry Angle (deg)": round(float(ent[a, r]), 1),
                "Apex (in)": round(float(apex[a, r]), 1),
                "Points Tested": rep.n_tested, "Notes": "; ".join(notes),
            })
    if progress:
        progress(1.0, "Done")
    return pd.DataFrame(rows, columns=SCHEMA)


def _empty_row(d, note):
    row = {c: np.nan for c in SCHEMA}
    row.update({"Distance (in)": d, "Rank": 0, "Predicted Result": "NO SOLUTION", "Notes": note})
    return row


def lut_to_csv(df: pd.DataFrame, metadata: dict | None = None) -> str:
    """CSV text; optional metadata written as leading '# key: value' comment lines."""
    header = ""
    if metadata:
        header = "".join(f"# {k}: {v}\n" for k, v in metadata.items())
    return header + df.to_csv(index=False)
