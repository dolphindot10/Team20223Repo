"""Generate a LUT from the command line (no Streamlit needed).

    python generate_sample_lut.py                       # defaults -> sample_lut.csv
    python generate_sample_lut.py --efficiency 0.45 --rim 46 --out my_lut.csv

Useful for scripting, CI, or regenerating the LUT after updating assumptions.
"""

import argparse
import sys

from shooter_sim.calibration import DEFAULT_CALIBRATION, ServoCalibration
from shooter_sim.config import BallParams, ShooterParams, TargetParams
from shooter_sim.lut import LUTSettings, generate_lut, lut_to_csv
from shooter_sim.physics import EfficiencyLaunchModel, IdealProjectile


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--efficiency", type=float, default=0.50)
    p.add_argument("--radius", type=float, default=1.8)
    p.add_argument("--height", type=float, default=12.2, help="launch height (in)")
    p.add_argument("--max-rpm", type=float, default=5000.0, help="assumed max loaded RPM")
    p.add_argument("--mode", choices=["top", "vertical"], default="top")
    p.add_argument("--rim", type=float, default=None, help="top mode: rim height (in)")
    p.add_argument("--bottom", type=float, default=None, help="vertical mode: opening bottom (in)")
    p.add_argument("--diameter", type=float, default=2.8)
    p.add_argument("--allowance", type=float, default=0.2)
    p.add_argument("--dmin", type=float, default=24); p.add_argument("--dmax", type=float, default=120)
    p.add_argument("--dstep", type=float, default=6)
    p.add_argument("--rpm-step", type=float, default=25)
    p.add_argument("--configs", type=int, default=3)
    p.add_argument("--fixed-angle", type=float, default=None,
                   help="fixed hood strategy: generate an RPM-only LUT at this launch angle")
    p.add_argument("--fit-degree", type=int, default=2)
    p.add_argument("--out", default="sample_lut.csv")
    a = p.parse_args(argv)

    shooter = ShooterParams(flywheel_radius_in=a.radius, launch_height_in=a.height,
                            launch_efficiency=a.efficiency, assumed_max_loaded_rpm=a.max_rpm)
    ball = BallParams("POLLEN", a.diameter, a.allowance)
    kw = {"mode": a.mode}
    if a.rim is not None:
        kw["rim_height_in"] = a.rim
    if a.bottom is not None:
        kw["bottom_height_in"] = a.bottom
    target = TargetParams(**kw)
    settings = LUTSettings(distance_min_in=a.dmin, distance_max_in=a.dmax, distance_step_in=a.dstep,
                           rpm_max=a.max_rpm, rpm_step=a.rpm_step, configs_per_distance=a.configs)
    lm = EfficiencyLaunchModel(shooter.flywheel_radius_in, shooter.launch_efficiency)
    if a.fixed_angle is not None:
        from shooter_sim.fixed_angle import generate_fixed_angle_lut
        try:
            res = generate_fixed_angle_lut(shooter, ball, target, a.fixed_angle, settings, lm,
                                           ServoCalibration(DEFAULT_CALIBRATION), IdealProjectile(),
                                           fit_degree=a.fit_degree)
        except ValueError as ex:
            print(f"Error: {ex}", file=sys.stderr)
            return 1
        meta = {"stage": "1 - theoretical, uncalibrated", "strategy": "fixed hood angle",
                "fixed_angle_deg": a.fixed_angle, "fit_rpm_of_d": res.formula("d"),
                "fit_scores_at_every_1in": res.fit_ok,
                "fit_tightest_margin_pct": f"{res.fit_min_margin_pct:.2f} at {res.fit_worst_distance:g} in",
                "efficiency_ASSUMPTION": shooter.launch_efficiency}
        with open(a.out, "w", newline="") as f:
            f.write(lut_to_csv(res.table, meta))
        print(res.java_snippet())
        print(f"Wrote {len(res.table)} rows to {a.out}")
        return 0
    try:
        df = generate_lut(shooter, ball, target, settings, lm, ServoCalibration(DEFAULT_CALIBRATION),
                          IdealProjectile(),
                          progress=lambda f, t: print(f"\r{f*100:5.1f}%  {t:<20}", end="", file=sys.stderr))
    except ValueError as ex:
        print(f"\nError: {ex}", file=sys.stderr)
        return 1
    print(file=sys.stderr)
    meta = {"stage": "1 - theoretical, uncalibrated", "target_mode": target.mode,
            "efficiency_ASSUMPTION": shooter.launch_efficiency,
            "rim_or_bottom_height_PLACEHOLDER": target.rim_height_in if target.mode == "top" else target.bottom_height_in,
            "ball_effective_diameter_in": ball.effective_diameter_in,
            "servo_calibration_PLACEHOLDER": DEFAULT_CALIBRATION}
    with open(a.out, "w", newline="") as f:
        f.write(lut_to_csv(df, meta))
    print(f"Wrote {len(df)} rows to {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
