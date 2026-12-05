"""Regression tests: run with  python -m pytest -q"""

import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from shooter_sim.calibration import DEFAULT_CALIBRATION, ServoCalibration
from shooter_sim.config import (G_IN_PER_S2, BallParams, ShooterParams, TargetParams, frange,
                                validate_combination)
from shooter_sim.lut import LUTSettings, band_margin, generate_lut, lut_to_csv
from shooter_sim.physics import (EfficiencyLaunchModel, IdealProjectile, MeasuredLaunchModel,
                                 QuadraticDragProjectile, flywheel_surface_speed)
from shooter_sim.simulation import (ABOVE, HMISS, PASS, SHORT, point_segment_distance, Segment,
                                    simulate_batch, simulate_shot)

SH = ShooterParams()
BALL = BallParams()
TGT = TargetParams()
LM = EfficiencyLaunchModel(SH.flywheel_radius_in, SH.launch_efficiency)


# ---------------------------------------------------------------- physics
def test_surface_speed_formula():
    # 2*pi*1.8*6000/60 = 1130.97 in/s
    assert flywheel_surface_speed(6000, 1.8) == pytest.approx(2 * math.pi * 1.8 * 100)
    with pytest.raises(ValueError):
        flywheel_surface_speed(-1, 1.8)
    with pytest.raises(ValueError):
        flywheel_surface_speed(100, 0)


def test_efficiency_applied_and_two_motors_not_added():
    assert LM.launch_speed(3000) == pytest.approx(0.5 * 2 * math.pi * 1.8 * 50)
    assert SH.flywheel_free_speed_rpm == 6000  # 2 motors on one shaft: still 6000, not 12000


def test_ideal_trajectory_matches_closed_form():
    tr = IdealProjectile().simulate([300.0], [40.0], 0.0, 12.2, 1e6, 0.1)
    t = tr.t[0]
    th = math.radians(40)
    assert np.allclose(tr.x[0], 300 * math.cos(th) * t)
    assert np.allclose(tr.y[0], 12.2 + 300 * math.sin(th) * t - 0.5 * G_IN_PER_S2 * t**2)
    assert tr.y[0, -1] == pytest.approx(0.0, abs=1e-9)  # ends on the floor
    assert tr.max_step_in <= 0.1 + 1e-9


def test_range_flat_ground_45deg():
    # Launch from the floor at 45 deg: range = v^2/g
    v = 400.0
    tr = IdealProjectile().simulate([v], [45.0], 0.0, 0.0, 1e6, 0.05)
    assert tr.x[0, -1] == pytest.approx(v**2 / G_IN_PER_S2, rel=1e-9)


def test_drag_model_with_zero_drag_matches_ideal():
    v0, th = np.array([250.0, 400.0]), np.array([30.0, 60.0])
    a = IdealProjectile().simulate(v0, th, 0.0, 12.2, 1e6, 0.2)
    b = QuadraticDragProjectile(0.0).simulate(v0, th, 0.0, 12.2, 1e6, 0.2)
    for i in range(2):
        # compare y at the same x along each path
        yb = np.interp(a.x[i], b.x[i], b.y[i])
        assert np.max(np.abs(yb - a.y[i])[a.x[i] < b.x[i].max()]) < 0.05


def test_drag_shortens_range():
    a = IdealProjectile().simulate([400.0], [45.0], 0, 12.2, 1e6, 0.2)
    b = QuadraticDragProjectile(2e-4).simulate([400.0], [45.0], 0, 12.2, 1e6, 0.2)
    assert b.x[0].max() < a.x[0].max()


def test_measured_model_validation_and_clamp():
    m = MeasuredLaunchModel((1000.0, 3000.0), (100.0, 300.0))
    assert m.launch_speed(2000) == pytest.approx(200)
    assert m.launch_speed(5000) == pytest.approx(300)  # clamped
    assert not m.in_range(5000)
    with pytest.raises(ValueError):
        MeasuredLaunchModel((3000.0, 1000.0), (1.0, 2.0))


# --------------------------------------------------------------- geometry
def test_point_segment_distance():
    s = Segment("w", 0, 0, 0, 10, "near")
    d = point_segment_distance(np.array([3.0, 0.0, 4.0]), np.array([5.0, 13.0, 14.0]), s)
    assert np.allclose(d, [3.0, 3.0, math.sqrt(32)])
    p = Segment("p", 1, 1, 1, 1, "far")  # zero length
    assert point_segment_distance(np.array([4.0]), np.array([5.0]), p)[0] == pytest.approx(5.0)


def _rpm_sweep(target, angle=55.0, ball=BALL):
    rpm = np.arange(500, 6001, 10.0)
    return rpm, simulate_batch(LM.launch_speed(rpm), np.full(rpm.size, angle), SH, ball, target)


def test_outcomes_progress_short_pass_above():
    rpm, br = _rpm_sweep(TGT)
    o = br.outcome
    assert o[0] == SHORT and o[-1] == ABOVE
    assert (o == PASS).any()
    first_pass = np.argmax(o == PASS)
    assert np.all(o[:first_pass] == SHORT)
    last_pass = len(o) - 1 - np.argmax((o == PASS)[::-1])
    assert np.all(o[last_pass + 1:] == ABOVE)
    assert np.all(br.clearance_in[o == PASS] >= 0)


def test_ball_size_matters():
    # Bigger ball -> narrower passing RPM band; too big -> nothing passes.
    _, small = _rpm_sweep(TGT, ball=BallParams("s", 2.8, 0.0))
    _, big = _rpm_sweep(TGT, ball=BallParams("b", 3.6, 0.0))
    _, huge = _rpm_sweep(TGT, ball=BallParams("h", 12.0, 3.0))
    assert small.success.sum() > big.success.sum() > 0
    assert huge.success.sum() == 0


def test_horizontal_miss():
    _, br = _rpm_sweep(TargetParams(lateral_offset_in=9.0))  # 10 - 1.5 - 9 < 0
    assert np.all(br.outcome == HMISS)
    assert (br.plane_outcome == PASS).any()


def test_vertical_window_mode():
    t = TargetParams(mode="vertical", bottom_height_in=30.0, opening_height_in=14.0)
    rpm, br = _rpm_sweep(t, angle=35.0)
    assert (br.outcome == PASS).any()
    assert br.outcome[0] == SHORT and br.outcome[-1] == ABOVE
    # Passing shots cross the face with the whole ball inside the window
    ok = br.success
    assert np.all(br.event_y[ok] > 30.0) and np.all(br.event_y[ok] < 44.0)


def test_vertical_window_no_upper_wall_goes_over():
    t = TargetParams(mode="vertical", bottom_height_in=30.0, upper_wall_height_in=0.0)
    _, br = _rpm_sweep(t, angle=60.0)
    assert br.outcome[-1] == ABOVE and br.contact[-1] == ""


def test_zero_rpm_falls_short():
    r = simulate_shot(0, 45, SH, BALL, TGT, LM)
    assert r.outcome == SHORT and r.contact == "floor"


def test_validation_rejects_bad_inputs():
    assert validate_combination(SH, BALL, TargetParams(distance_in=1.0))  # robot past target
    assert ShooterParams(launch_efficiency=1.5).validate()
    assert ShooterParams(assumed_max_loaded_rpm=7000).validate()
    assert BallParams(diameter_in=-1).validate()
    assert TargetParams(mode="sideways").validate()
    assert TargetParams(distance_in=float("nan")).validate()
    with pytest.raises(ValueError):
        simulate_batch([100], [95], SH, BALL, TGT)  # 95 deg (rejected by trajectory model)


# ------------------------------------------------------------ calibration
def test_servo_calibration_roundtrip_and_range():
    cal = ServoCalibration.from_pairs([(0.0, 20.0), (0.5, 50.0), (1.0, 70.0), (None, 3)])
    assert cal.angle_to_servo(50.0) == pytest.approx(0.5)
    assert cal.servo_to_angle(0.25) == pytest.approx(35.0)
    assert np.isnan(cal.angle_to_servo(80.0))
    dec = ServoCalibration.from_pairs([(0.0, 70.0), (1.0, 20.0)])  # reversed servo direction
    assert dec.angle_to_servo(45.0) == pytest.approx(0.5)
    with pytest.raises(ValueError):
        ServoCalibration.from_pairs([(0.0, 20.0), (0.5, 60.0), (1.0, 40.0)])  # non-monotonic
    with pytest.raises(ValueError):
        ServoCalibration.from_pairs([(0.0, 20.0)])


# -------------------------------------------------------------------- LUT
def test_band_margin():
    s = np.array([[0, 1, 1, 1, 1, 1, 0, 1]], bool)
    assert band_margin(s, 1).tolist() == [[-1, 0, 1, 2, 1, 0, -1, 0]]


def test_frange_inclusive():
    assert frange(24, 30, 3) == [24, 27, 30]
    assert len(frange(0.1, 0.3, 0.1)) == 3
    with pytest.raises(ValueError):
        frange(0, 1, 0)


def test_generate_lut_small():
    st = LUTSettings(distance_min_in=36, distance_max_in=96, distance_step_in=30)
    df = generate_lut(SH, BALL, TGT, st, LM, ServoCalibration(DEFAULT_CALIBRATION))
    assert set(df["Distance (in)"]) == {36, 66, 96}
    best = df[df["Rank"] == 1]
    assert len(best) == 3 and (best["Predicted Result"].str.startswith("PASS")).all()
    for _, row in df[df["Rank"] >= 1].iterrows():  # every row really scores at nominal
        r = simulate_shot(row["Optimal RPM"], row["Launch Angle (deg)"], SH, BALL,
                          TGT.with_distance(row["Distance (in)"]), LM)
        assert r.outcome == PASS
    for _, g in df.groupby("Distance (in)"):  # angle diversity
        a = np.sort(g["Launch Angle (deg)"].to_numpy())
        assert np.all(np.diff(a) >= st.diversity_angle_deg - 1e-9)
    csv = lut_to_csv(df, {"stage": "1"})
    assert csv.startswith("# stage: 1\nDistance (in),Rank,Optimal RPM")


def test_lut_reports_no_solution():
    st = LUTSettings(distance_min_in=60, distance_max_in=60, distance_step_in=1,
                     rpm_min=100, rpm_max=300, rpm_step=10, angle_min_deg=30,
                     angle_max_deg=40, angle_step_deg=1)
    df = generate_lut(SH, BALL, TGT, st, LM, ServoCalibration(DEFAULT_CALIBRATION))
    assert df.iloc[0]["Predicted Result"] == "NO SOLUTION"


def test_lut_settings_validation():
    assert LUTSettings(rpm_min=5000, rpm_max=1000).validate()
    assert LUTSettings(rpm_max=9000).validate(SH)
    assert LUTSettings(rpm_step=0.001).validate()  # grid too large
