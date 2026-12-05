"""Fixed-hood-angle strategy tests."""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from shooter_sim.calibration import DEFAULT_CALIBRATION, ServoCalibration
from shooter_sim.config import BallParams, ShooterParams, TargetParams
from shooter_sim.fixed_angle import compare_fixed_angles, generate_fixed_angle_lut, pass_band
from shooter_sim.lut import LUTSettings
from shooter_sim.physics import EfficiencyLaunchModel
from shooter_sim.simulation import PASS, simulate_batch

SH, BALL, TGT = ShooterParams(), BallParams(), TargetParams()
LM = EfficiencyLaunchModel(1.8, 0.5)
CAL = ServoCalibration(DEFAULT_CALIBRATION)
ST = LUTSettings(distance_min_in=24, distance_max_in=84, distance_step_in=12)


def _scores(rpm, ang, d):
    rpm = np.atleast_1d(np.asarray(rpm, float))
    return simulate_batch(LM.launch_speed(rpm), np.full(rpm.size, ang), SH, BALL, TGT.with_distance(d)).outcome == PASS


@pytest.fixture(scope="module")
def res70():
    return generate_fixed_angle_lut(SH, BALL, TGT, 70.0, ST, LM, CAL, dense_step_in=2.0)


def test_pass_band_edges_are_real():
    b = pass_band(60, 70.0, SH, BALL, TGT, LM, ST, scan_step=5.0)
    assert b is not None and b.low < b.high
    assert _scores([b.low, b.center, b.high], 70.0, 60).all()
    assert not _scores([b.low - 5, b.high + 5], 70.0, 60).any()


def test_every_row_uses_the_fixed_angle_and_scores(res70):
    t = res70.table
    assert (t["Launch Angle (deg)"] == 70.0).all()
    assert t["Target RPM"].notna().all()
    for _, r in t.iterrows():
        assert r["Pass Band Low"] <= r["Target RPM"] <= r["Pass Band High"]
        assert _scores([r["Target RPM"]], 70.0, r["Distance (in)"])[0]
    assert t["Servo Position"].nunique() == 1  # one servo position for the whole table


def test_rpm_increases_with_distance(res70):
    assert res70.table["Target RPM"].is_monotonic_increasing
    d = np.linspace(24, 84, 30)
    assert np.all(np.diff(res70.rpm_at(d)) > 0)


def test_labels_agree_with_margins(res70):
    for _, r in res70.table.iterrows():
        robust = r["Predicted Result"] == "PASS (robust)"
        if r["RPM Margin (%)"] < ST.rpm_tolerance_pct or r["Angle Margin (+/- deg)"] < ST.angle_tolerance_deg:
            assert not robust
        assert (r["Robustness"] >= 1.0) == robust


def test_fitted_curve_scores_between_rows(res70):
    """Independent check of the fitted curve at points the module did NOT use."""
    assert res70.fit_ok
    for d in np.arange(25.5, 84, 3.0):
        assert _scores([res70.rpm_at(d)], 70.0, d)[0], d


def test_java_snippet_matches_fit(res70):
    js = res70.java_snippet()
    assert "public static double shooterRpmForDistance" in js and "Math.max(24" in js
    expr = res70.formula("d")
    for d in (24.0, 50.0, 84.0):
        assert eval(expr, {"d": d}) == pytest.approx(float(res70.rpm_at(d)), rel=1e-5)


def test_no_solution_angle_is_reported():
    r = generate_fixed_angle_lut(SH, BALL, TGT, 20.0, ST, LM, CAL)
    assert (r.table["Predicted Result"] == "NO SOLUTION").all()
    assert np.isnan(r.coeffs).any() and not r.fit_ok


def test_bad_inputs_rejected():
    with pytest.raises(ValueError):
        generate_fixed_angle_lut(SH, BALL, TGT, 95.0, ST, LM, CAL)
    with pytest.raises(ValueError):
        generate_fixed_angle_lut(SH, BALL, TGT, 70.0, ST, LM, CAL, fit_degree=7)


def test_compare_prefers_full_coverage():
    df = compare_fixed_angles(SH, BALL, TGT, [60.0, 70.0], ST, LM)
    assert df.iloc[0]["Angle (deg)"] == 70.0  # 60 deg cannot reach 24 in
    assert df.iloc[0]["Distances covered"] == "6/6"
