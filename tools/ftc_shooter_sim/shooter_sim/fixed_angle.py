"""Fixed-hood-angle strategy: hold ONE launch angle, vary only flywheel RPM.

Why: one servo position (no hood motion between shots, no servo backlash
from repositioning) and a smooth RPM-vs-distance curve that is easy to put in
robot code. The full search showed a fixed ~66-70 deg hood is almost as
robust as re-optimising the angle at every distance.

Pipeline (``generate_fixed_angle_lut``):
  1. For each distance, scan RPM finely at the fixed angle and find the
     contiguous PASS BAND [low, high] (widest band if there are several).
  2. Pick the target RPM inside the band that maximises the verified
     combined RPM x angle robustness (``lut.verify_config``: same corner-
     inclusive check as the full LUT); ties go to the band centre.
  3. Fit a polynomial RPM(distance) through the targets (default quadratic).
  4. Check the FITTED curve on a dense distance grid (default every 1 in):
     it must stay inside the pass band everywhere, and its worst margin to a
     band edge is reported. This is what the robot will actually command
     between table rows.

``compare_fixed_angles`` ranks candidate angles by coverage and worst-case
robustness so you can choose the hood angle.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import pandas as pd

from .calibration import ServoCalibration
from .config import BallParams, ShooterParams, TargetParams, frange
from .lut import LUTSettings, _floor2, _passes, verify_config
from .physics import IdealProjectile
from .simulation import simulate_batch


# --------------------------------------------------------------------------
# Pass band at a fixed angle
# --------------------------------------------------------------------------
@dataclass
class PassBand:
    low: float          # lowest tested passing RPM in the band
    high: float         # highest tested passing RPM in the band
    n_bands: int        # how many separate passing bands were found

    @property
    def center(self) -> float:
        return 0.5 * (self.low + self.high)

    @property
    def width_pct(self) -> float:
        """Band width as +/- % around its centre (= best possible pure-RPM margin)."""
        return 100.0 * 0.5 * (self.high - self.low) / self.center if self.center > 0 else 0.0


def pass_band(distance_in, angle_deg, shooter, ball, target, launch_model, settings: LUTSettings,
              traj_model=None, scan_step: float = 5.0):
    """Fine RPM scan at one distance/angle. Returns PassBand or None."""
    rpm = np.arange(settings.rpm_min, settings.rpm_max + 1e-9, scan_step)
    ok = _passes(rpm, np.full(rpm.size, angle_deg), shooter, ball, target.with_distance(distance_in),
                 launch_model, traj_model or IdealProjectile(), settings.min_clearance_in)
    if not ok.any():
        return None
    edges = np.flatnonzero(np.diff(np.r_[0, ok.astype(int), 0]))
    starts, ends = edges[::2], edges[1::2] - 1
    widths = (rpm[ends] - rpm[starts]) / np.maximum(rpm[starts] + rpm[ends], 1e-9)  # relative width
    k = int(np.argmax(widths))
    return PassBand(float(rpm[starts[k]]), float(rpm[ends[k]]), len(starts))


# --------------------------------------------------------------------------
# Fixed-angle LUT
# --------------------------------------------------------------------------
FIXED_SCHEMA = [
    "Distance (in)", "Target RPM", "Motor RPM", "Fitted RPM", "Launch Angle (deg)",
    "Servo Position", "Predicted Result", "Robustness", "RPM Margin (+/- rpm)",
    "RPM Margin (%)", "Angle Margin (+/- deg)", "Worst Failure", "Pass Band Low",
    "Pass Band High", "Band Width (+/- %)", "Clearance (in)", "Launch Speed (in/s)",
    "Flight Time (s)", "Entry Angle (deg)", "Apex (in)", "Notes",
]


@dataclass
class FixedAngleResult:
    angle_deg: float
    table: pd.DataFrame
    coeffs: np.ndarray                 # polynomial coefficients, highest power first
    fit_degree: int
    dense: pd.DataFrame = field(repr=False)   # dense check of the fitted curve
    fit_ok: bool = False               # fitted curve inside the pass band at every dense distance
    fit_min_margin_pct: float = float("nan")
    fit_worst_distance: float = float("nan")

    def rpm_at(self, distance_in):
        return np.polyval(self.coeffs, np.asarray(distance_in, float))

    def formula(self, var: str = "d") -> str:
        terms = []
        n = len(self.coeffs) - 1
        for i, c in enumerate(self.coeffs):
            p = n - i
            terms.append(f"{c:.6g}" + (f"*{var}" if p == 1 else f"*{var}*{var}" if p == 2
                                       else f"*Math.pow({var}, {p})" if p > 2 else ""))
        return " + ".join(terms).replace("+ -", "- ")

    def java_snippet(self) -> str:
        d_min = float(self.table["Distance (in)"].min())
        d_max = float(self.table["Distance (in)"].max())
        return (
            f"// Fixed hood angle: {self.angle_deg:g} deg. Stage 1 THEORETICAL fit - recalibrate with real shots.\n"
            f"// Valid for {d_min:g}-{d_max:g} in (robot reference -> HIVE opening near edge).\n"
            f"public static double shooterRpmForDistance(double d) {{\n"
            f"    d = Math.max({d_min:g}, Math.min({d_max:g}, d));  // never extrapolate\n"
            f"    return {self.formula('d')};\n"
            f"}}\n")


def generate_fixed_angle_lut(shooter: ShooterParams, ball: BallParams, target: TargetParams,
                             angle_deg: float, settings: LUTSettings, launch_model,
                             servo_cal: ServoCalibration, traj_model=None, fit_degree: int = 2,
                             scan_step: float = 5.0, dense_step_in: float = 1.0,
                             progress=None) -> FixedAngleResult:
    errs = settings.validate(shooter)
    if not 0 < angle_deg < 89.9:
        errs.append("Fixed angle must be between 0 and 89.9 deg.")
    if fit_degree not in (1, 2, 3):
        errs.append("Fit degree must be 1, 2 or 3.")
    if not 1 <= scan_step <= 200 or not 0.25 <= dense_step_in <= 24:
        errs.append("Scan step must be 1-200 RPM and dense check step 0.25-24 in.")
    if errs:
        raise ValueError("Invalid fixed-angle settings:\n - " + "\n - ".join(errs))
    traj_model = traj_model or IdealProjectile()
    distances = frange(settings.distance_min_in, settings.distance_max_in, settings.distance_step_in)
    servo = float(servo_cal.angle_to_servo(angle_deg))
    rows = []
    for i, d in enumerate(distances):
        if progress:
            progress(0.8 * i / len(distances), f"Distance {d:g} in")
        tgt = target.with_distance(d)
        try:
            band = pass_band(d, angle_deg, shooter, ball, target, launch_model, settings, traj_model, scan_step)
        except ValueError as ex:
            rows.append(_empty(d, angle_deg, f"Skipped: {str(ex).splitlines()[-1].strip(' -')}"))
            continue
        if band is None:
            rows.append(_empty(d, angle_deg, "NO RPM scores at this angle in the RPM range"))
            continue
        # candidate target RPMs across the middle of the band (5 RPM grid)
        cands = np.unique(np.round(np.linspace(band.low, band.high, 21)[4:17] / 5.0) * 5.0)
        best = None
        for r in cands:
            rep = verify_config(float(r), angle_deg, shooter, ball, tgt, settings, launch_model, traj_model)
            key = (rep.robust, rep.score, -abs(r - band.center))
            if best is None or key > best[0]:
                best = (key, float(r), rep)
        _, rpm, rep = best
        br = simulate_batch(launch_model.launch_speed(np.array([rpm])), [angle_deg], shooter, ball, tgt,
                            traj_model)
        notes = []
        if band.n_bands > 1:
            notes.append(f"{band.n_bands} separate pass bands; widest used")
        if rpm * (1 + settings.rpm_tolerance_pct / 100) > shooter.assumed_max_loaded_rpm:
            notes.append("RPM + tolerance above assumed max loaded speed")
        if band.low <= settings.rpm_min or band.high >= settings.rpm_max:
            notes.append("pass band touches RPM search limit")
        wf = rep.worst_failure
        rows.append({
            "Distance (in)": d, "Target RPM": rpm, "Motor RPM": float(shooter.flywheel_to_motor_rpm(rpm)),
            "Fitted RPM": np.nan, "Launch Angle (deg)": angle_deg,
            "Servo Position": round(servo, 4) if np.isfinite(servo) else np.nan,
            "Predicted Result": "PASS (robust)" if rep.robust else "PASS (marginal)",
            "Robustness": _floor2(rep.score),
            "RPM Margin (+/- rpm)": int(np.floor(rpm * rep.rpm_margin_pct / 100 + 1e-9)),
            "RPM Margin (%)": _floor2(rep.rpm_margin_pct),
            "Angle Margin (+/- deg)": _floor2(rep.angle_margin_deg),
            "Worst Failure": "none in search box" if wf is None else f"{wf[0]:+.2f}% RPM, {wf[1]:+.2f} deg",
            "Pass Band Low": band.low, "Pass Band High": band.high,
            "Band Width (+/- %)": round(band.width_pct, 2),
            "Clearance (in)": round(float(br.clearance_in[0]), 3),
            "Launch Speed (in/s)": round(float(br.v0[0]), 1),
            "Flight Time (s)": round(float(br.event_t[0]), 3),
            "Entry Angle (deg)": round(float(br.entry_angle_deg[0]), 1),
            "Apex (in)": round(float(br.apex_y[0]), 1), "Notes": "; ".join(notes),
        })
    table = pd.DataFrame(rows, columns=FIXED_SCHEMA)
    solved = table.dropna(subset=["Target RPM"])

    # ---- fit RPM(distance) ------------------------------------------------
    deg = min(fit_degree, max(len(solved) - 1, 0))
    if len(solved) >= 2:
        coeffs = np.polyfit(solved["Distance (in)"].to_numpy(float), solved["Target RPM"].to_numpy(float), deg)
    elif len(solved) == 1:
        coeffs = np.array([float(solved["Target RPM"].iloc[0])])
    else:
        coeffs = np.array([np.nan])
    res = FixedAngleResult(angle_deg, table, coeffs, deg, dense=pd.DataFrame())
    table.loc[solved.index, "Fitted RPM"] = np.round(res.rpm_at(solved["Distance (in)"]), 0)

    # ---- dense check of the fitted curve between rows ----------------------
    if len(solved):
        d_lo, d_hi = float(solved["Distance (in)"].min()), float(solved["Distance (in)"].max())
        dense_rows = []
        dd = frange(d_lo, d_hi, dense_step_in)
        for j, d in enumerate(dd):
            if progress:
                progress(0.8 + 0.2 * j / len(dd), f"Checking fitted curve at {d:g} in")
            r_fit = float(res.rpm_at(d))
            band = pass_band(d, angle_deg, shooter, ball, target, launch_model, settings, traj_model, scan_step)
            ok = bool(_passes([r_fit], [angle_deg], shooter, ball, target.with_distance(d), launch_model,
                              traj_model, settings.min_clearance_in)[0])
            if band is not None and band.low <= r_fit <= band.high:
                m = 100.0 * min(r_fit - band.low, band.high - r_fit) / r_fit
            else:
                m = -1.0
            dense_rows.append({"Distance (in)": d, "Fitted RPM": round(r_fit, 1), "Scores": ok,
                               "Band Low": band.low if band else np.nan,
                               "Band High": band.high if band else np.nan,
                               "Margin to band edge (%)": round(m, 2)})
        res.dense = pd.DataFrame(dense_rows)
        res.fit_ok = bool(res.dense["Scores"].all() and (res.dense["Margin to band edge (%)"] >= 0).all())
        k = int(res.dense["Margin to band edge (%)"].idxmin())
        res.fit_min_margin_pct = float(res.dense.loc[k, "Margin to band edge (%)"])
        res.fit_worst_distance = float(res.dense.loc[k, "Distance (in)"])
    if progress:
        progress(1.0, "Done")
    return res


def _empty(d, angle, note):
    row = {c: np.nan for c in FIXED_SCHEMA}
    row.update({"Distance (in)": d, "Launch Angle (deg)": angle, "Predicted Result": "NO SOLUTION",
                "Notes": note})
    return row


# --------------------------------------------------------------------------
# Choosing the angle
# --------------------------------------------------------------------------
def compare_fixed_angles(shooter, ball, target, angles, settings: LUTSettings, launch_model,
                         traj_model=None, scan_step: float = 5.0, progress=None) -> pd.DataFrame:
    """Score each candidate fixed angle across the LUT distance range.

    For each (angle, distance): RPM pass band, then verified combined
    robustness at the band centre. Ranked by coverage, then worst-case
    robustness, then mean robustness, then worst-case band width.
    """
    errs = settings.validate(shooter)
    if errs:
        raise ValueError("Invalid settings:\n - " + "\n - ".join(errs))
    traj_model = traj_model or IdealProjectile()
    distances = frange(settings.distance_min_in, settings.distance_max_in, settings.distance_step_in)
    out = []
    for i, a in enumerate(angles):
        if progress:
            progress(i / len(angles), f"Angle {a:g} deg")
        scores, widths, covered, worst_d = [], [], 0, None
        for d in distances:
            try:
                band = pass_band(d, a, shooter, ball, target, launch_model, settings, traj_model, scan_step)
            except ValueError:
                band = None
            if band is None:
                scores.append(0.0); widths.append(0.0)
                continue
            covered += 1
            rep = verify_config(round(band.center / 5) * 5.0, a, shooter, ball, target.with_distance(d),
                                settings, launch_model, traj_model)
            scores.append(rep.score); widths.append(band.width_pct)
        s = np.array(scores); w = np.array(widths)
        out.append({
            "Angle (deg)": a, "Distances covered": f"{covered}/{len(distances)}",
            "_cov": covered, "Worst Robustness": _floor2(s.min()), "Mean Robustness": round(s.mean(), 2),
            "Worst Band Width (+/- %)": round(w.min(), 2),
            "Worst Distance (in)": distances[int(np.argmin(s))],
            "Robust Distances": int((s >= 1).sum()),
        })
    if progress:
        progress(1.0, "Done")
    df = pd.DataFrame(out).sort_values(["_cov", "Worst Robustness", "Mean Robustness",
                                        "Worst Band Width (+/- %)"], ascending=False)
    return df.drop(columns="_cov").reset_index(drop=True)
