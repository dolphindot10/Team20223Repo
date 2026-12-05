"""FTC Shooter Simulator - Stage 1 (theoretical physics model).

Run with:   streamlit run app.py

This file is UI only. All physics lives in the shooter_sim package:
    shooter_sim/physics.py      launch-speed + trajectory models
    shooter_sim/simulation.py   HIVE geometry, collision + outcome logic
    shooter_sim/lut.py          LUT search, ranking, CSV export
    shooter_sim/calibration.py  servo <-> angle mapping
"""

from __future__ import annotations

import datetime as _dt

import numpy as np
import pandas as pd
import streamlit as st

from shooter_sim.calibration import DEFAULT_CALIBRATION, ServoCalibration
from shooter_sim.config import (BALL_PRESETS, OFFICIAL_CELL_DEPTH_IN, OFFICIAL_CELL_OPENING_HEIGHT_IN,
                                OFFICIAL_CELL_OPENING_WIDTH_IN, OFFICIAL_HIVE_PIVOT_HEIGHT_IN,
                                BallParams, ShooterParams, TargetParams, validate_combination)
from shooter_sim.lut import LUTSettings, generate_lut, lut_to_csv, solve_distance
from shooter_sim.physics import (EfficiencyLaunchModel, IdealProjectile, MeasuredLaunchModel,
                                 QuadraticDragProjectile, drag_constant_from_ball,
                                 flywheel_surface_speed)
from shooter_sim.fixed_angle import compare_fixed_angles, generate_fixed_angle_lut
from shooter_sim.plotting import fixed_angle_curve_figure, success_map_figure, trajectory_figure
from shooter_sim.simulation import PASS, simulate_batch, simulate_shot

st.set_page_config(page_title="FTC Shooter Simulator - Stage 1", layout="wide")
st.title("FTC Shooter Simulator - Stage 1 (theoretical)")
st.caption("Drag-free projectile model with UNCALIBRATED assumptions. Use results as a starting "
           "LUT only; tune with real shots. Units: inches, seconds, degrees.")

ASSUME = " (ASSUMPTION - uncalibrated)"
PLACEHOLDER = " (PLACEHOLDER - measure)"

# ==========================================================================
# Sidebar inputs
# ==========================================================================
sb = st.sidebar
errors: list[str] = []

sb.header("Shooter")
radius = sb.number_input("Flywheel radius (in)", 0.1, 12.0, 1.8, 0.05, format="%.3f")
launch_h = sb.number_input("Launch height - ball centre at exit (in)", 0.0, 120.0, 12.2, 0.1)
gear = sb.number_input("Gear ratio (flywheel revs per motor rev)", 0.05, 20.0, 1.0, 0.05,
                       help="1.0 = 1:1. Two motors on one shaft add torque, not RPM.")
free_rpm = sb.number_input("Motor no-load speed @12 V (RPM)", 100.0, 20000.0, 6000.0, 100.0)
fly_free = free_rpm * gear
max_loaded = sb.number_input("Max achievable RPM under load" + ASSUME, 1.0, float(fly_free),
                             float(min(5000.0, fly_free)), 50.0,
                             help="No-load speed is NOT reachable while shooting. Measure with the "
                                  "encoder during a burst of shots.")
exit_off = sb.number_input("Shooter exit ahead of robot reference point (in)", -60.0, 60.0, 0.0, 0.5,
                           help="LUT distances are measured from the robot reference point "
                                "(whatever your localisation reports).")

sb.header("Launch speed model")
lm_kind = sb.radio("Model", ["Efficiency x surface speed (Stage 1)", "Measured RPM->speed table (Stage 2)"])
eff = sb.slider("Launch efficiency  v0 / v_surface" + ASSUME, 0.05, 1.0, 0.50, 0.01,
                help="A ball rolling without slip between a wheel and a fixed hood moves at "
                     "~0.5x surface speed; slip/compression change this. Calibrate from real shots.")
launch_model = None
if lm_kind.startswith("Efficiency"):
    try:
        launch_model = EfficiencyLaunchModel(radius, eff)
    except ValueError as ex:
        errors.append(str(ex))
else:
    sb.caption("Enter measured flywheel RPM and ball exit speed (in/s). Example rows are placeholders.")
    meas = sb.data_editor(pd.DataFrame({"rpm": [2000.0, 4000.0], "speed_in_s": [180.0, 350.0]}),
                          num_rows="dynamic", key="meas_editor")
    try:
        m = meas.dropna()
        launch_model = MeasuredLaunchModel(tuple(m["rpm"].astype(float)),
                                           tuple(m["speed_in_s"].astype(float)))
    except (ValueError, KeyError) as ex:
        errors.append(f"Measured launch table: {ex}")

sb.header("Trajectory model")
use_drag = sb.checkbox("Include air drag (Stage 2 - needs measured mass & Cd)", value=False)
traj_model = IdealProjectile()
if use_drag:
    mass_lb = sb.number_input("Ball mass (lb)" + PLACEHOLDER, 0.001, 5.0, 0.05, 0.005, format="%.3f")
    cd = sb.number_input("Drag coefficient Cd" + ASSUME, 0.0, 2.0, 0.5, 0.05)

sb.header("Game element")
preset = sb.selectbox("Element", list(BALL_PRESETS.keys()))
dia_default = BALL_PRESETS[preset] or 3.0
dia = sb.number_input("Nominal diameter (in)", 0.5, 12.0, float(dia_default), 0.05,
                      key=f"dia_{preset}")
allow = sb.number_input("Size allowance added to diameter (in)" + ASSUME, 0.0, 3.0, 0.2, 0.05,
                        help="Covers out-of-roundness, size variation and squish. Fit checks use "
                             "diameter + allowance, never a point.")

sb.header("HIVE target")
mode_label = sb.radio("Opening orientation",
                      ["Top-facing CELL (BIOBUZZ scoring)", "Vertical window"],
                      help="The manual says balls are launched into the upward-facing CELL.")
mode = "top" if mode_label.startswith("Top") else "vertical"
dist = sb.number_input("Shooting distance: robot reference -> opening near edge (in)",
                       1.0, 400.0, 72.0, 1.0)
width = sb.number_input("Opening width, sideways (in)", 0.5, 120.0, OFFICIAL_CELL_OPENING_WIDTH_IN, 0.5)
lat_off = sb.number_input("Sideways aim error at target (in)", -60.0, 60.0, 0.0, 0.5)
if mode == "top":
    length = sb.number_input("Opening length along shot direction (in)", 0.5, 120.0,
                             OFFICIAL_CELL_OPENING_HEIGHT_IN, 0.5,
                             help="Manual CELL opening is ~20 x 14 in; check which side faces you.")
    rim = sb.number_input("Rim height above floor (in)" + PLACEHOLDER, 0.1, 200.0,
                          OFFICIAL_HIVE_PIVOT_HEIGHT_IN, 0.25,
                          help="Default = published HIVE pivot-axis height (43.95 in), used only as a "
                               "stand-in. Measure the real rim height of the up-facing CELL.")
    back = sb.number_input("Far wall height above rim (in)", 0.0, 100.0, 0.0, 0.5)
    opening_h, bottom_h, upper = OFFICIAL_CELL_OPENING_HEIGHT_IN, OFFICIAL_HIVE_PIVOT_HEIGHT_IN - 7, 12.0
else:
    opening_h = sb.number_input("Opening height (in)", 0.5, 120.0, OFFICIAL_CELL_OPENING_HEIGHT_IN, 0.5)
    bottom_h = sb.number_input("Opening bottom height above floor (in)" + PLACEHOLDER, 0.0, 200.0,
                               OFFICIAL_HIVE_PIVOT_HEIGHT_IN - 7.0, 0.25)
    upper = sb.number_input("Solid wall above opening (in)", 0.0, 100.0, 12.0, 0.5)
    length, rim, back = OFFICIAL_CELL_OPENING_HEIGHT_IN, OFFICIAL_HIVE_PIVOT_HEIGHT_IN, 0.0
depth = sb.number_input("Opening depth - drawing only (in)", 0.0, 100.0, OFFICIAL_CELL_DEPTH_IN, 0.5)

sb.header("Servo calibration" + PLACEHOLDER)
sb.caption("Servo position -> measured launch angle. Piecewise linear; no extrapolation.")
cal_df = sb.data_editor(pd.DataFrame(DEFAULT_CALIBRATION, columns=["servo", "angle_deg"]),
                        num_rows="dynamic", key="cal_editor")
servo_cal = None
try:
    servo_cal = ServoCalibration.from_pairs(cal_df[["servo", "angle_deg"]].itertuples(index=False))
except (ValueError, KeyError) as ex:
    errors.append(f"Servo calibration: {ex}")

# ---- Assemble + validate ------------------------------------------------
shooter = ShooterParams(radius, launch_h, eff, gear, free_rpm, max_loaded, exit_off)
ball = BallParams(preset.split()[0], dia, allow)
target = TargetParams(mode=mode, distance_in=dist, opening_width_in=width, lateral_offset_in=lat_off,
                      opening_length_in=length, rim_height_in=rim, back_wall_height_in=back,
                      opening_height_in=opening_h, bottom_height_in=bottom_h,
                      upper_wall_height_in=upper, depth_in=depth)
errors += validate_combination(shooter, ball, target)
if use_drag and not errors:
    try:
        traj_model = QuadraticDragProjectile(drag_constant_from_ball(mass_lb, ball.effective_diameter_in, cd))
    except ValueError as ex:
        errors.append(f"Drag model: {ex}")
if errors or launch_model is None or servo_cal is None:
    for e in errors:
        st.error(e)
    st.stop()

tab_shot, tab_lut, tab_notes = st.tabs(["Single shot", "LUT generator", "Model & assumptions"])

# ==========================================================================
# Single shot
# ==========================================================================
with tab_shot:
    c1, c2, c3 = st.columns([2, 1, 1])
    rpm = c1.slider("Flywheel RPM", 0, int(fly_free), int(min(2250, fly_free)), 10)
    a_lo = c2.number_input("Angle range min (deg)", 1.0, 88.0, 15.0, 1.0)
    a_hi = c3.number_input("Angle range max (deg)", 2.0, 89.0, 80.0, 1.0)
    if a_hi <= a_lo:
        st.error("Angle range max must be greater than min - using min + 1 deg.")
        a_hi = a_lo + 1.0
    angle = st.slider("Launch angle (deg above horizontal)", float(a_lo), float(a_hi),
                      float(np.clip(55.0, a_lo, a_hi)), 0.5)

    try:
        res = simulate_shot(rpm, angle, shooter, ball, target, launch_model, traj_model)
    except ValueError as ex:
        st.error(str(ex))
        st.stop()

    msg = f"**{res.label}**"
    if res.contact:
        msg += f" - first contact: {res.contact}"
    if res.outcome == PASS:
        st.success(msg + f" - clearance {res.clearance_in:.2f} in")
    else:
        st.error(msg)
    if res.outcome != PASS and res.plane_outcome == PASS:
        st.info("The arc would enter in the side view, but the ball doesn't fit sideways "
                f"(lateral margin {res.lateral_margin_in:.2f} in).")

    m = st.columns(5)
    m[0].metric("Surface speed", f"{res.surface_speed_in_s:.0f} in/s")
    m[1].metric("Launch speed v0", f"{res.launch_speed_in_s:.0f} in/s")
    m[2].metric("Time to event", f"{res.event_t:.3f} s")
    m[3].metric("Apex height", f"{res.apex_y:.1f} in")
    m[4].metric("Entry/impact angle", f"{res.entry_angle_deg:.1f} deg below horiz.")
    m = st.columns(5)
    m[0].metric("Edge clearance", "-" if res.outcome != PASS else f"{res.clearance_in:.2f} in")
    m[1].metric("Sideways margin", f"{res.lateral_margin_in:.2f} in")
    m[2].metric("Event point", f"x={res.event_x:.1f}, y={res.event_y:.1f}")
    m[3].metric("Motor RPM", f"{shooter.flywheel_to_motor_rpm(rpm):.0f}")
    sp = float(servo_cal.angle_to_servo(angle))
    m[4].metric("Servo position", "out of cal. range" if not np.isfinite(sp) else f"{sp:.3f}")

    if rpm > shooter.assumed_max_loaded_rpm:
        st.warning(f"{rpm} RPM is above the assumed achievable loaded speed "
                   f"({shooter.assumed_max_loaded_rpm:.0f}).")
    if isinstance(launch_model, MeasuredLaunchModel) and not bool(launch_model.in_range(rpm)):
        st.warning("RPM outside the measured table - launch speed is clamped, not extrapolated.")

    st.plotly_chart(trajectory_figure(res, shooter.exit_offset_in, shooter.launch_height_in,
                                      ball.effective_radius_in, target.depth_in))

    # Quick scan: which RPMs work at this angle & distance?
    scan = np.arange(0, int(fly_free) + 1, 10, dtype=float)
    br = simulate_batch(launch_model.launch_speed(scan), np.full(scan.size, angle),
                        shooter, ball, target, traj_model)
    ok = br.success
    if ok.any():
        edges = np.flatnonzero(np.diff(np.r_[0, ok.astype(int), 0]))
        bands = [f"{scan[s]:.0f}-{scan[e - 1]:.0f}" for s, e in zip(edges[::2], edges[1::2])]
        st.caption(f"At {angle:.1f} deg and this distance, passing flywheel RPM band(s) (10 RPM scan): "
                   + ", ".join(bands))
    else:
        st.caption(f"No RPM from 0 to {fly_free:.0f} scores at {angle:.1f} deg from this distance.")
    st.caption(f"Numerical resolution: max sample spacing {res.max_sample_step_in:.3f} in "
               f"(ball radius {ball.effective_radius_in:.2f} in).")

# ==========================================================================
# LUT generator
# ==========================================================================
with tab_lut:
    lut_mode = st.radio("LUT strategy", ["Fixed hood angle (RPM only)", "Full search (RPM + angle)"],
                        horizontal=True,
                        help="Fixed hood: one servo position, RPM follows a smooth curve. "
                             "Full search: re-optimises the angle at every distance.")
    fixed_mode = lut_mode.startswith("Fixed")
    st.subheader("Fixed-hood-angle LUT" if fixed_mode else "Automatic LUT search")
    with st.form("lut_form"):
        if fixed_mode:
            c = st.columns(4)
            fixed_angle = c[0].number_input("Fixed launch angle (deg)", 1.0, 89.0, 70.0, 0.5)
            fit_deg = c[1].selectbox("Curve fit", [2, 1, 3], format_func=lambda k: {1: "Linear", 2: "Quadratic",
                                                                                    3: "Cubic"}[k])
            scan_step = c[2].number_input("RPM scan step for pass band", 1.0, 200.0, 5.0, 1.0)
            dense_step = c[3].number_input("Check fitted curve every (in)", 0.25, 24.0, 1.0, 0.25)
        c = st.columns(3)
        d_min = c[0].number_input("Min distance (in)", 1.0, 400.0, 24.0, 1.0)
        d_max = c[1].number_input("Max distance (in)", 1.0, 400.0, 120.0, 1.0)
        d_step = c[2].number_input("Distance step (in)", 0.5, 100.0, 6.0, 0.5)
        c = st.columns(3)
        r_min = c[0].number_input("Min RPM", 0.0, float(fly_free), float(min(1000.0, fly_free)), 50.0)
        r_max = c[1].number_input("Max RPM", 0.0, float(fly_free), float(min(max_loaded, fly_free)), 50.0,
                                  help="Defaults to the assumed max loaded RPM.")
        r_step = c[2].number_input("RPM step", 1.0, 1000.0, 25.0, 5.0)
        c = st.columns(3)
        if fixed_mode:  # angle range is only used by "Compare fixed angles"
            an_min = c[0].number_input("Compare angles from (deg)", 0.5, 89.0, 62.0, 1.0, key="amin_fixed")
            an_max = c[1].number_input("Compare angles to (deg)", 0.5, 89.0, 75.0, 1.0, key="amax_fixed")
            an_step = 1.0
            c = st.columns(2)
            rpm_tol = c[0].number_input("RPM tolerance to survive (%)", 0.1, 50.0, 3.0, 0.5, key="rtol_f")
            ang_tol = c[1].number_input("Angle tolerance to survive (deg)", 0.1, 20.0, 1.0, 0.1, key="atol_f")
            n_cfg, div = 3, 5.0
        else:
            an_min = c[0].number_input("Min angle (deg)", 0.5, 89.0, 20.0, 1.0)
            an_max = c[1].number_input("Max angle (deg)", 0.5, 89.0, 75.0, 1.0)
            an_step = c[2].number_input("Angle step (deg)", 0.1, 20.0, 1.0, 0.1)
            c = st.columns(4)
            n_cfg = c[0].number_input("Configs per distance", 1, 20, 3, 1)
            rpm_tol = c[1].number_input("RPM tolerance to survive (%)", 0.1, 50.0, 3.0, 0.5)
            ang_tol = c[2].number_input("Angle tolerance to survive (deg)", 0.1, 20.0, 1.0, 0.1)
            div = c[3].number_input("Min angle spacing between configs (deg)", 0.0, 45.0, 5.0, 0.5)
        min_clear = st.number_input("Reject passes with edge clearance below (in)", 0.0, 10.0, 0.0, 0.1)
        with st.expander("Robustness verification settings"):
            st.caption("Each candidate is re-simulated on a box of combined RPM x angle errors "
                       "(corners included). 'Robust' = every point inside +/- tolerance scores.")
            c = st.columns(4)
            n_rs = c[0].number_input("RPM samples per tolerance", 2, 50, 6, 1,
                                     help="6 -> checks every 0.5 % for a 3 % tolerance.")
            n_as = c[1].number_input("Angle samples per tolerance", 2, 50, 4, 1,
                                     help="4 -> checks every 0.25 deg for a 1 deg tolerance.")
            cap = c[2].number_input("Search margins out to (x tolerance)", 1.0, 5.0, 1.5, 0.25)
            pool = c[3].number_input("Candidates verified per distance", 1, 500, 24, 1)
        submitted = st.form_submit_button("Generate LUT", type="primary")
        if fixed_mode:
            compare_clicked = st.form_submit_button("Compare fixed angles (min..max angle above, 1 deg steps)")
        else:
            compare_clicked = False

    settings = LUTSettings(d_min, d_max, d_step, r_min, r_max, r_step, an_min, an_max, an_step,
                           int(n_cfg), rpm_tol, ang_tol, min_clear, div,
                           rpm_samples_per_tol=int(n_rs), angle_samples_per_tol=int(n_as),
                           margin_cap=float(cap), verify_pool=int(pool))
    signature = repr((shooter, ball, target, settings, launch_model, type(traj_model).__name__,
                      getattr(traj_model, "k", None), servo_cal))

    if fixed_mode and compare_clicked:
        lut_errs = settings.validate(shooter)
        if lut_errs:
            for e in lut_errs:
                st.error(e)
        else:
            bar = st.progress(0.0, text="Comparing angles...")
            try:
                angs = [float(a) for a in np.arange(np.ceil(an_min), np.floor(an_max) + 1e-9, 1.0)]
                cmp_df = compare_fixed_angles(shooter, ball, target, angs, settings, launch_model, traj_model,
                                              scan_step=scan_step,
                                              progress=lambda f, t: bar.progress(min(max(f, 0.0), 1.0), text=t))
                st.session_state["fixed_cmp"] = cmp_df
            except ValueError as ex:
                st.error(str(ex))
    if fixed_mode and "fixed_cmp" in st.session_state:
        st.markdown("**Fixed-angle comparison** (best first: coverage, then worst-case robustness)")
        st.dataframe(st.session_state["fixed_cmp"], hide_index=True)

    if fixed_mode and submitted:
        lut_errs = settings.validate(shooter)
        if lut_errs:
            for e in lut_errs:
                st.error(e)
        else:
            bar = st.progress(0.0, text="Starting...")
            try:
                fres = generate_fixed_angle_lut(
                    shooter, ball, target, fixed_angle, settings, launch_model, servo_cal, traj_model,
                    fit_degree=int(fit_deg), scan_step=scan_step, dense_step_in=dense_step,
                    progress=lambda f, t: bar.progress(min(max(f, 0.0), 1.0), text=t))
                st.session_state["fixed_res"] = fres
                st.session_state["fixed_sig"] = signature + repr((fixed_angle, fit_deg, scan_step, dense_step))
            except ValueError as ex:
                st.error(str(ex))

    if fixed_mode and "fixed_res" in st.session_state:
        fres = st.session_state["fixed_res"]
        if st.session_state.get("fixed_sig") != signature + repr((fixed_angle, fit_deg, scan_step, dense_step)):
            st.warning("Inputs changed since this LUT was generated - press Generate LUT to refresh.")
        if np.isnan(fres.coeffs).any():
            st.error("No distance has a scoring RPM at this angle - try another angle or a wider RPM range.")
        else:
            if fres.fit_ok:
                st.success(f"Fitted curve scores at every {dense_step:g} in step; tightest RPM margin to a "
                           f"pass-band edge: {fres.fit_min_margin_pct:.2f}% at {fres.fit_worst_distance:g} in.")
            else:
                st.error(f"Fitted curve leaves the pass band (worst at {fres.fit_worst_distance:g} in). "
                         "Use a higher fit degree, smaller distance step, or use the table with interpolation.")
            st.plotly_chart(fixed_angle_curve_figure(fres))
            st.dataframe(fres.table, hide_index=True)
            st.markdown("**Robot code (Java)** - replace once you have measured data:")
            st.code(fres.java_snippet(), language="java")
            with st.expander("Dense check of the fitted curve"):
                st.dataframe(fres.dense, hide_index=True)
            meta = {"generated": _dt.datetime.now().isoformat(timespec="seconds"),
                    "stage": "1 - theoretical, uncalibrated", "strategy": "fixed hood angle",
                    "fixed_angle_deg": fres.angle_deg, "fit": fres.formula("d"),
                    "fit_valid_all_dense_points": fres.fit_ok,
                    "launch_model": launch_model.describe(), "rpm_tolerance_pct": rpm_tol,
                    "angle_tolerance_deg": ang_tol}
            st.download_button("Download fixed-angle LUT as CSV",
                               lut_to_csv(fres.table, meta).encode("utf-8"),
                               file_name=f"ftc_lut_fixed_{fres.angle_deg:g}deg.csv", mime="text/csv")

    if not fixed_mode and submitted:
        lut_errs = settings.validate(shooter)
        if lut_errs:
            for e in lut_errs:
                st.error(e)
        else:
            bar = st.progress(0.0, text="Starting...")
            try:
                df = generate_lut(shooter, ball, target, settings, launch_model, servo_cal, traj_model,
                                  progress=lambda f, t: bar.progress(min(max(f, 0.0), 1.0), text=t))
                st.session_state["lut"] = df
                st.session_state["lut_sig"] = signature
                st.session_state["lut_meta"] = {
                    "generated": _dt.datetime.now().isoformat(timespec="seconds"),
                    "stage": "1 - theoretical, uncalibrated",
                    "target_mode": target.mode, "launch_model": launch_model.describe(),
                    "trajectory_model": traj_model.name,
                    "ball_effective_diameter_in": ball.effective_diameter_in,
                    "launch_height_in": shooter.launch_height_in,
                    "flywheel_radius_in": shooter.flywheel_radius_in,
                    "rpm_tolerance_pct": rpm_tol, "angle_tolerance_deg": ang_tol,
                }
            except ValueError as ex:
                st.error(str(ex))

    if not fixed_mode and "lut" in st.session_state:
        df = st.session_state["lut"]
        if st.session_state.get("lut_sig") != signature:
            st.warning("Inputs changed since this LUT was generated - press Generate LUT to refresh.")
        best_only = st.checkbox("Show only rank-1 configuration per distance", value=False)
        view = df[df["Rank"] <= 1] if best_only else df
        st.dataframe(view, hide_index=True)
        n_rob = int((df["Predicted Result"] == "PASS (robust)").sum())
        n_none = int((df["Predicted Result"] == "NO SOLUTION").sum())
        st.caption(f"{len(df)} rows - {n_rob} robust configs - {n_none} distances without a solution. "
                   "PASS (robust) = every simulated combination of RPM error and angle error inside "
                   "the tolerances scores (corners included). RPM/Angle Margin = how far that ONE "
                   "variable can move alone (smaller side, actually simulated). Robustness = largest "
                   "scaled tolerance box that fully passes (>= 1 means robust). Worst Failure = the "
                   "failing combination closest to nominal.")
        st.download_button("Download LUT as CSV",
                           lut_to_csv(view, st.session_state.get("lut_meta")).encode("utf-8"),
                           file_name="ftc_shooter_lut.csv", mime="text/csv")

    with st.expander("Success map for one distance (where in RPM x angle space shots go in)"):
        md = st.number_input("Distance for map (in)", 1.0, 400.0, float(dist), 1.0, key="map_d")
        if st.button("Compute map"):
            lut_errs = settings.validate(shooter)
            if lut_errs:
                st.error("; ".join(lut_errs))
            else:
                try:
                    rp, an, _, succ, clear, *_ = solve_distance(md, shooter, ball, target, settings,
                                                                launch_model, traj_model)
                    st.plotly_chart(success_map_figure(rp, an, succ, clear,
                                                       f"Passing shots at {md:g} in (colour = clearance)"))
                    if not succ.any():
                        st.info("No passing combination in the current search ranges.")
                except ValueError as ex:
                    st.error(str(ex))

# ==========================================================================
# Notes
# ==========================================================================
with tab_notes:
    v_s = float(flywheel_surface_speed(rpm, shooter.flywheel_radius_in))
    st.markdown(f"""
**Equations (inches, seconds)**

* Flywheel surface speed: `v_surface = 2*pi*r*(RPM/60)` -> at {rpm} RPM, r = {shooter.flywheel_radius_in} in:
  **{v_s:.0f} in/s**
* Launch speed: `v0 = v_surface x efficiency` (efficiency = {eff:.2f}, **uncalibrated**)
* Motion: `x(t) = x0 + v0 cos(theta) t`, `y(t) = h0 + v0 sin(theta) t - 1/2 g t^2`, g = 386.09 in/s^2
* Ball = circle of effective diameter {ball.effective_diameter_in:.2f} in. It collides with an edge when its
  centre comes within one radius of it; clearance = closest surface-to-edge gap before entry.

**Assumptions currently in use (replace with measurements in Stage 2)**

| Item | Value | Status |
|---|---|---|
| Launch efficiency | {eff:.2f} | assumption |
| Max loaded RPM | {max_loaded:.0f} | assumption |
| Servo -> angle map | {len(servo_cal.points)} points | placeholder until measured |
| Size allowance | {allow:.2f} in | assumption |
| HIVE rim / opening height | {rim if mode == 'top' else bottom_h:.2f} in | placeholder until measured |
| Air drag | {"ON" if use_drag else "OFF"} | {"assumed mass/Cd" if use_drag else "ignored"} |
| Ball spin / Magnus lift, bounce, hood contact time | - | not modelled |
""")
