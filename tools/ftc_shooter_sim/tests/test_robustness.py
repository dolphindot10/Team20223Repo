"""Robustness-label tests: the label must agree with the displayed margins AND
with independent re-simulation of the full RPM x angle tolerance box.

Run:  python -m pytest -q tests/test_robustness.py
"""

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from shooter_sim.calibration import DEFAULT_CALIBRATION, ServoCalibration
from shooter_sim.config import BallParams, ShooterParams, TargetParams
from shooter_sim.lut import LUTSettings, generate_lut, verify_config
from shooter_sim.physics import EfficiencyLaunchModel
from shooter_sim.simulation import PASS, simulate_batch

CAL = ServoCalibration(DEFAULT_CALIBRATION)

# Several physically different setups so the checks aren't tuned to one case.
SCENARIOS = {
    "default_top_pollen": (0.50, 12.2, 2.8, "top", 3.0, 1.0),
    "low_eff_nectar": (0.40, 12.2, 3.6, "top", 3.0, 1.0),
    "high_eff_tall": (0.60, 18.0, 3.6, "top", 3.0, 1.0),
    "vertical_window": (0.50, 12.2, 2.8, "vertical", 3.0, 1.0),
    "loose_tolerance": (0.50, 12.2, 2.8, "top", 1.5, 0.5),
    "tight_tolerance": (0.50, 12.2, 2.8, "top", 5.0, 2.0),
}


def _setup(eff, h, dia, mode):
    sh = ShooterParams(launch_efficiency=eff, launch_height_in=h)
    return sh, BallParams("x", dia, 0.2), TargetParams(mode=mode), EfficiencyLaunchModel(1.8, eff)


def _box_ok(rpm, ang, f_pct, d_deg, sh, b, t, lm):
    """Independent pass check of (rpm*(1+f), ang+d) points - no LUT code involved."""
    rr = rpm * (1 + np.asarray(f_pct) / 100.0)
    aa = ang + np.asarray(d_deg)
    br = simulate_batch(lm.launch_speed(rr), aa, sh, b, t)
    return br.outcome == PASS


@pytest.fixture(scope="module", params=list(SCENARIOS))
def lut(request):
    eff, h, dia, mode, tr, ta = SCENARIOS[request.param]
    sh, b, t, lm = _setup(eff, h, dia, mode)
    st = LUTSettings(distance_min_in=24, distance_max_in=84, distance_step_in=30,
                     rpm_tolerance_pct=tr, angle_tolerance_deg=ta)
    df = generate_lut(sh, b, t, st, lm, CAL)
    return df[df["Rank"] >= 1], st, (sh, b, t, lm)


def test_label_agrees_with_displayed_margins(lut):
    df, st, _ = lut
    assert len(df) > 0
    for _, r in df.iterrows():
        robust = r["Predicted Result"] == "PASS (robust)"
        margins_ok = (r["RPM Margin (%)"] >= st.rpm_tolerance_pct
                      and r["Angle Margin (+/- deg)"] >= st.angle_tolerance_deg)
        # robust  =>  both displayed margins meet the tolerances
        if robust:
            assert margins_ok, dict(r)
        # a displayed margin below tolerance  =>  never robust
        if not margins_ok:
            assert not robust, dict(r)
        # robustness score >= 1  <=>  robust
        assert (r["Robustness"] >= 1.0) == robust, dict(r)
        # a marginal row must name the failing perturbation
        if not robust:
            assert r["Worst Failure"] != "none in search box"


def test_robust_rows_survive_full_combined_box(lut):
    """Re-simulate robust rows on an INDEPENDENT, finer box: every edge, every
    corner, the axes, plus random interior points."""
    df, st, (sh, b, t, lm) = lut
    tr, ta = st.rpm_tolerance_pct, st.angle_tolerance_deg
    rng = np.random.default_rng(0)
    for _, r in df[df["Predicted Result"] == "PASS (robust)"].iterrows():
        tgt = t.with_distance(r["Distance (in)"])
        F, D = np.meshgrid(np.linspace(-tr, tr, 25), np.linspace(-ta, ta, 17), indexing="ij")
        f = np.r_[F.ravel(), rng.uniform(-tr, tr, 300)]
        d = np.r_[D.ravel(), rng.uniform(-ta, ta, 300)]
        ok = _box_ok(r["Optimal RPM"], r["Launch Angle (deg)"], f, d, sh, b, tgt, lm)
        assert ok.all(), (dict(r), list(zip(f[~ok][:5], d[~ok][:5])))


def test_marginal_rows_really_fail_where_reported(lut):
    df, st, (sh, b, t, lm) = lut
    for _, r in df[df["Predicted Result"] == "PASS (marginal)"].iterrows():
        txt = r["Worst Failure"]
        f = float(txt.split("% RPM")[0])
        d = float(txt.split(",")[1].split("deg")[0])
        assert abs(f) <= st.margin_cap * st.rpm_tolerance_pct + 1e-9
        ok = _box_ok(r["Optimal RPM"], r["Launch Angle (deg)"], [f], [d], sh, b,
                     t.with_distance(r["Distance (in)"]), lm)
        assert not ok[0], dict(r)


def test_displayed_margins_were_actually_tested_and_pass(lut):
    """Shots at exactly +/- the displayed RPM margin and +/- the displayed angle
    margin (each alone) must score, as must every lattice point inside them."""
    df, st, (sh, b, t, lm) = lut
    for _, r in df.iterrows():
        tgt = t.with_distance(r["Distance (in)"])
        mp, ma = r["RPM Margin (%)"], r["Angle Margin (+/- deg)"]
        f = np.r_[np.linspace(-mp, mp, 21), np.zeros(21)]
        d = np.r_[np.zeros(21), np.linspace(-ma, ma, 21)]
        ok = _box_ok(r["Optimal RPM"], r["Launch Angle (deg)"], f, d, sh, b, tgt, lm)
        assert ok.all(), dict(r)
        # and the RPM column matches the % column
        assert r["RPM Margin (+/- rpm)"] <= r["Optimal RPM"] * mp / 100 + 1.0


def test_known_corner_failure_is_not_robust():
    """Regression: found during review. 2350 RPM @ 73 deg (eff 0.40, NECTAR,
    24 in) passes +/-3 % RPM alone and +/-1 deg alone but misses at
    (+3 % RPM, -1 deg). The old per-axis method labelled it robust."""
    sh, b, t, lm = _setup(0.40, 12.2, 3.6, "top")
    tgt = t.with_distance(24)
    assert _box_ok(2350, 73, [3.0, -3.0, 0, 0], [0, 0, 1.0, -1.0], sh, b, tgt, lm).all()
    assert not _box_ok(2350, 73, [3.0], [-1.0], sh, b, tgt, lm)[0]
    rep = verify_config(2350, 73, sh, b, tgt, LUTSettings(), lm)
    assert rep.rpm_margin_pct >= 3.0 and rep.angle_margin_deg >= 1.0
    assert not rep.robust and rep.score < 1.0
    assert rep.worst_failure is not None


def test_verify_config_nominal_miss_is_not_robust():
    sh, b, t, lm = _setup(0.5, 12.2, 2.8, "top")
    rep = verify_config(500, 45, sh, b, t, LUTSettings(), lm)  # falls far short
    assert not rep.robust and rep.score == 0 and rep.rpm_margin_pct == 0


def test_margins_are_symmetric_minimum():
    sh, b, t, lm = _setup(0.5, 12.2, 2.8, "top")
    rep = verify_config(2250, 55, sh, b, t.with_distance(72), LUTSettings(), lm)
    assert rep.rpm_margin_pct == min(rep.rpm_margin_lo_pct, rep.rpm_margin_hi_pct)
    assert rep.angle_margin_deg == min(rep.angle_margin_lo_deg, rep.angle_margin_hi_deg)


@pytest.mark.parametrize("drag", [False, True])
def test_outcome_independent_of_batch_composition(drag):
    """Regression: a shot's result must not depend on which other shots are
    simulated with it (previously sample spacing was shared per batch, which
    flipped near-rim shots and made margins disagree with re-simulation)."""
    from shooter_sim.physics import QuadraticDragProjectile
    model = QuadraticDragProjectile(1e-4) if drag else None
    sh, b, t, lm = _setup(0.6, 18.0, 3.6, "top")
    tgt = t.with_distance(84)
    # the exact shot that exposed the bug, plus random companions
    rng = np.random.default_rng(3)
    rpm = np.r_[2325.0, rng.uniform(1500, 4000, 60)]
    ang = np.r_[72.0 - 0.01, rng.uniform(25, 75, 60)]
    v = lm.launch_speed(rpm)
    together = simulate_batch(v, ang, sh, b, tgt, model)
    for i in range(0, 61, 4):
        alone = simulate_batch(v[i:i + 1], ang[i:i + 1], sh, b, tgt, model)
        assert alone.outcome[0] == together.outcome[i]
        if alone.outcome[0] == PASS:
            assert alone.clearance_in[0] == pytest.approx(together.clearance_in[i], abs=1e-9)
