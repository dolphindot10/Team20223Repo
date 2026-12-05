# FTC Shooter Simulator – Stage 1 (theoretical physics model)

Interactive Streamlit app that simulates our flywheel/hood shooter and generates a
**preliminary** RPM + launch-angle lookup table (LUT) for scoring into the HIVE
(2026-2027 BIOBUZZ). Every unmeasured number is adjustable and labelled
**ASSUMPTION** or **PLACEHOLDER**.

> Stage 1 numbers are only as good as the assumptions, especially launch
> efficiency and HIVE rim height. Use the LUT as a starting point for testing,
> not as a final answer.

---

## 1. Installation

Requires Python 3.10+.

```bash
cd ftc_shooter_sim
python -m venv .venv
# Windows: .venv\Scripts\activate      macOS/Linux: source .venv/bin/activate
pip install -r requirements.txt
```

## 2. Launching

```bash
streamlit run app.py
```

Your browser opens at `http://localhost:8501`. All sidebar controls update the
simulation immediately. LUT generation runs when you press **Generate LUT**
(about 20–25 s with the default grid).

Other entry points:

```bash
python generate_sample_lut.py --out sample_lut.csv     # headless LUT -> CSV
python generate_sample_lut.py --efficiency 0.45 --rim 46 --rpm-step 10
python -m pytest -q                                      # 59 regression tests
```

## 3. Files

| File | Purpose |
|---|---|
| `app.py` | Streamlit UI only (no physics) |
| `shooter_sim/config.py` | Parameter dataclasses, defaults, official dimensions, validation |
| `shooter_sim/physics.py` | Flywheel speed, launch-speed models, trajectory models (ideal + optional drag) |
| `shooter_sim/simulation.py` | HIVE geometry, ball-size-aware collision checks, outcome classification |
| `shooter_sim/calibration.py` | Servo position ↔ launch angle mapping |
| `shooter_sim/lut.py` | Grid search, combined-perturbation verification, ranking, CSV export |
| `shooter_sim/fixed_angle.py` | Fixed-hood-angle LUT, RPM curve fit + dense check, angle comparison |
| `shooter_sim/plotting.py` | Plotly figures |
| `generate_sample_lut.py` | Command-line LUT generation |
| `tests/test_simulator.py` | Physics/geometry/LUT regression tests |
| `tests/test_robustness.py` | Robustness label vs margins vs independent re-simulation |
| `tests/test_fixed_angle.py` | Fixed-angle strategy: pass bands, fit checked between rows, Java output |
| `sample_lut.csv` | Full-search LUT generated with the defaults below |
| `sample_lut_fixed_70deg.csv` | Fixed 70° hood LUT (section 7b) |

## 4. Using the app

**Single shot tab:** set the flywheel RPM and launch angle. The angle slider's
range is adjustable. The app shows the outcome (passes / falls short / goes
above / misses horizontally), the first edge touched, edge clearance, sideways
margin, launch/surface speed, flight time, apex, entry angle and servo position.
Below the plot it lists every RPM band that scores at the current angle and
distance.

**LUT generator tab:** set the distance, RPM and angle ranges and steps, plus
the tolerances the shot must survive. You can view the table, filter it to
rank-1 rows, download it as CSV (assumptions are written as `#` header lines),
and plot a success map of RPM × angle for any distance.

**Model & assumptions tab:** the equations and a live table of the assumptions
currently in use.

## 5. Physics model

Units are inches and seconds throughout; g = 386.09 in/s².

**Flywheel.** Both 5203 motors drive one shaft at 1:1, so flywheel RPM = motor
RPM. The second motor adds torque, which helps the flywheel hold speed while
shooting. It does **not** add RPM.

```
v_surface = 2·π·r·(RPM/60)              r = 1.8 in → 1131 in/s at 6000 RPM
v0        = v_surface × efficiency      efficiency: UNCALIBRATED (default 0.50)
```

The 0.50 default has a physical basis. A ball pinched between a moving wheel
and a fixed hood, rolling without slip, travels at about half the surface speed.
Slip and compression change this, so measure it.

**Trajectory** (default: ideal, no drag):

```
x(t) = x0 + v0·cos(θ)·t
y(t) = h0 + v0·sin(θ)·t − ½·g·t²
```

The path is sampled at ≤ r/8 spacing, which is about 0.19 in for POLLEN. An
optional quadratic-drag model (RK4) is included for Stage 2 and is off by
default.

**Ball size.** The game element is a circle with an *effective* diameter
(nominal plus size allowance), not a point. It touches an edge when its
**centre** comes within one radius of that edge. Grazing a rim therefore counts
as a miss.

**Target modes:**

* **Top-facing CELL (default).** The manual says balls are launched into the
  upward-facing CELL. The opening is horizontal, at rim height, with a near and
  a far rim. A shot scores when the ball centre drops below rim height between
  the rims without touching either one first.
* **Vertical window.** This is the mode described in the original spec. A shot
  scores when the ball passes fully through a window in a vertical wall without
  touching the bottom or top lip.

**Outcomes:**

* **Falls short:** hits the near rim or bottom lip, or lands before the target.
* **Goes above / over:** hits the far rim or top lip, or flies over.
* **Misses horizontally:** `width/2 − r − |sideways aim error| < 0`. The model is
  2-D, so this is checked separately.

**Clearance** is the smallest gap between the ball's surface and any target edge
before it scores.

## 6. LUT algorithm (prioritising margin for error)

For each distance the generator works in four steps.

1. **Coarse grid.** It simulates every (angle, RPM) pair on your grid to find
   where shots score.
2. **Candidate pool.** It keeps the best few passing cells per angle, then the
   top 24 overall (adjustable).
3. **Verification by direct simulation.** Each candidate is re-simulated on a
   2-D box of *combined* errors: RPM × (1 + f) together with angle + d. By
   default f is sampled every 0.5 % and d every 0.25°, out to 1.5× your
   tolerances. Every corner is included, such as +3 % RPM combined with −1°.
   * **PASS (robust)** means *every* sampled point with |f| ≤ RPM tolerance and
     |d| ≤ angle tolerance scores. A single failure anywhere in the box
     (edge, corner or interior) makes the row **PASS (marginal)**.
   * **Robustness** is the largest scaled tolerance box that fully passes.
     A value ≥ 1 is the same test as robust.
   * **RPM Margin / Angle Margin** show how far *that one variable* can move
     while the other stays at nominal. Each is the smaller of its two sides, so
     it is a true ± value. It is found by stepping outward on the same sample
     points, then bisecting between the last pass and the first failure. Every
     reported margin is a value that was simulated and passed, rounded *down*.
   * **Worst Failure** is the failing combination closest to nominal.
4. **Ranking.** Robust rows come first, then higher robustness score, then
   edge clearance, then lower RPM. The top N are kept, at least 5° of angle
   apart.

How the columns relate (all enforced by `tests/test_robustness.py`):

* Robust ⇒ RPM Margin ≥ RPM tolerance **and** Angle Margin ≥ angle tolerance.
* Either margin below its tolerance ⇒ never robust.
* Both margins can exceed their tolerances while a *combined* corner fails.
  Those rows are marginal and are noted "each axis OK alone, fails a combined
  RPM+angle corner".

**Sampling caveat:** a failure region thinner than the sample spacing could be
missed. Raise the samples per tolerance under *Robustness verification
settings* for a stricter check. Each shot's outcome depends only on its own
inputs, never on other shots simulated alongside it.

## 7. Sample LUT (defaults, rank-1 rows)

Default settings: top-facing CELL 14 in along the shot × 20 in wide, rim at
43.95 in (placeholder); POLLEN 2.8 + 0.2 in allowance; efficiency 0.50; launch
height 12.2 in; RPM 1000–5000 in steps of 25; angle 20–75° in steps of 1°;
tolerances ±3 % RPM and ±1°. The full file is `sample_lut.csv`.

| Dist (in) | RPM | Angle (°) | Servo* | Result | Robustness | ±RPM (%) | ±Angle (°) | Worst failure |
|---|---|---|---|---|---|---|---|---|
| 24 | 1925 | 75 | 1.000 | PASS (robust) | 1.16 | 86 (4.50) | 1.50 | −3.5 % RPM, +1.25° |
| 30 | 1975 | 73 | 0.964 | PASS (robust) | 1.00 | 86 (4.38) | 1.50 | −3.5 % RPM, +1.00° |
| 36 | 2125 | 74 | 0.982 | PASS (marginal) | 0.83 | 88 (4.18) | 1.50 | +2.5 % RPM, −1.00° |
| 48 | 2100 | 67 | 0.855 | PASS (marginal) | 0.83 | 65 (3.11) | 1.50 | −3.0 % RPM, +0.25° |
| 60 | 2275 | 68 | 0.873 | PASS (marginal) | 0.75 | 65 (2.88) | 1.50 | −2.5 % RPM, +0.50° |
| 72 | 2400 | 67 | 0.855 | PASS (marginal) | 0.66 | 64 (2.67) | 1.50 | −2.0 % RPM, +0.75° |
| 84 | 2700 | 71 | 0.927 | PASS (marginal) | 0.50 | 67 (2.48) | 1.30 | −2.0 % RPM, +0.50° |
| 96 | 2675 | 67 | 0.855 | PASS (marginal) | 0.50 | 57 (2.15) | 1.50 | −2.0 % RPM, +0.25° |
| 120 | 3025 | 69 | 0.891 | PASS (marginal) | 0.33 | 54 (1.79) | 1.11 | −1.5 % RPM, +0.50° |

*Servo positions come from a **placeholder** linear map (0.0 → 20°, 1.0 → 75°).

**What the sample shows:**

* With these assumptions, only 24–30 in survives ±3 % RPM and ±1° *at the
  same time*.
* Angle error on its own is forgiving (≥ 1.1° at every distance). The binding
  constraint is **RPM error combined with angle error**: a slightly slow
  flywheel plus a slightly steep hood shortens the shot enough to hit the near
  rim.
* RPM consistency (velocity PID, recovery between shots) matters most, and
  past about 60 in you'll need better than ±2 %.

## 7b. Fixed hood angle strategy (recommended starting point)

**Idea:** keep the hood at one launch angle and vary only flywheel RPM. You get
one servo position, no hood motion between shots, and a smooth RPM curve for
robot code. In the full search, a fixed angle near 70° was almost as robust as
re-optimising the angle at every distance.

**In the app:** go to *LUT generator* → *Fixed hood angle (RPM only)*.

1. Press **Compare fixed angles**. It ranks each angle in the range by:
   * coverage (how many distances can score at all),
   * worst-case robustness across distances,
   * mean robustness.
2. Enter the chosen angle and press **Generate LUT**. For each distance the
   generator:
   * finds the RPM pass band [low, high] with a fine 5 RPM scan;
   * picks the RPM inside the band with the best *verified* combined
     RPM + angle robustness (the same corner-inclusive check as the full
     search);
   * fits a polynomial RPM(distance), quadratic by default;
   * re-checks the **fitted curve every 1 in**. It must score everywhere, and
     the tightest margin to a band edge is reported. If the curve ever leaves
     the band, the app says so.
3. Copy the generated Java method, or download the CSV.

Command line:

```bash
python generate_sample_lut.py --fixed-angle 70 --dmin 24 --dmax 90 --dstep 6 --out sample_lut_fixed_70deg.csv
```

**Fixed-angle comparison (defaults, 24–90 in):**

| Angle | Coverage | Worst robustness | Mean robustness |
|---|---|---|---|
| 70° | 12/12 | 0.50 | 0.68 |
| 71–75° | 12/12 | 0.33 | 0.65–0.67 |
| 69° | 12/12 | 0.33 | 0.65 |
| 68° | 12/12 | 0.16 | 0.64 |
| ≤ 67° | 11/12 or fewer | 0.00 (can't score at 24 in) | ≤ 0.62 |

**Sample: fixed 70° (`sample_lut_fixed_70deg.csv`):**

| Dist (in) | Target RPM | Pass band | ±RPM (%) | Robustness | Flight (s) |
|---|---|---|---|---|---|
| 24 | 1855 | 1810–1900 | 2.46 | 0.66 | 0.56 |
| 36 | 2000 | 1925–2075 | 3.77 | 0.83 | 0.67 |
| 48 | 2170 | 2095–2245 | 3.48 | 0.83 | 0.79 |
| 60 | 2340 | 2270–2415 | 3.14 | 0.75 | 0.89 |
| 72 | 2500 | 2435–2570 | 2.75 | 0.50 | 0.98 |
| 84 | 2655 | 2590–2720 | 2.53 | 0.50 | 1.06 |
| 90 | 2730 | 2665–2795 | 2.39 | 0.50 | 1.10 |

Fit: `RPM = −0.00641719·d² + 14.2543·d + 1504.02`. It scores at every 1 in from
24 to 90 in; the tightest margin is 1.76 % at 24 in. All rows are *marginal*
against ±3 % / ±1°. The usual failure is a slightly slow flywheel combined with
a slightly steep hood. Angle error alone is tolerated to ≥ 1.38°.

### Field calibration plan for the fixed-angle strategy

1. **Lock the hood.** Set the servo for 70°. Measure the actual launch angle
   (side video against a grid, or a protractor on the exit path) and record
   the servo position → angle pair in the calibration table.
2. **Find the real pass band at 3–4 distances** (e.g. 30, 48, 66, 84 in). At
   each distance, step RPM in about 25 RPM increments and shoot 5 balls per
   step. Note the lowest and highest RPM where ≥ 4/5 score.
3. **Calibrate efficiency.** Take the band centres you measured, then adjust
   *Launch efficiency* until the simulated band centres line up (RPM scales
   about 1/efficiency). If the shape of the curve doesn't match, enter measured
   RPM → exit-speed data instead.
4. **Measure your tolerances.**
   * RPM: log encoder velocity during 3-ball bursts; the worst dip below the
     target is your RPM tolerance.
   * Angle: shoot 10 balls at one setting and note the scatter; that's your
     angle tolerance.
   Enter both, then regenerate the LUT.
5. **Use the measured band centres directly** when they disagree with the
   simulation. The real band always wins; the model is for the gaps between
   measured distances.

## 8. Limitations of the Stage 1 model

* **Launch speed is a guess.** `v0 = efficiency × v_surface` ignores slip,
  ball compression, contact time and speed sag during the shot. **This is the
  largest uncertainty.** Because required RPM scales roughly with
  1/efficiency, a 10 % efficiency error shifts every RPM by about 10 %.
* **Launch angle ≠ hood angle ≠ servo position.** The exit angle depends on the
  hood/wheel contact geometry. The servo map is a placeholder.
* **No air drag by default.** For a light ~3 in ball at these speeds drag is
  probably small but not zero, and it shortens long shots. There's a drag model
  ready for measured mass and Cd.
* **No spin.** Backspin from a single flywheel creates Magnus lift, which
  flattens or extends the arc. Not modelled.
* **No bounces.** Any contact with a rim is a miss, so rim-in shots are not
  credited. HIVE tilt/motion is not modelled; the opening is treated as level.
* **2-D only.** Sideways error is a single input, not simulated.
* **HIVE geometry.** The 20 × 14 × 12 in CELL and the 43.95 in pivot height are
  nominal values from the manual (±1 in tolerance). **The rim height of the
  upward-facing CELL was not found and is a placeholder.** Measure it on the
  real field.
* **Flywheel speed** is taken as given at the instant of the shot. Measure the
  actual loaded speed. The "max achievable RPM" input (default 5000) is an
  assumption.

## 9. Stage 2: plugging in measurements

| Measurement | Where it goes |
|---|---|
| Ball exit speed vs RPM (high-speed video) | Sidebar → *Measured RPM→speed table*, or `MeasuredLaunchModel` |
| Fitted efficiency (from measured ranges) | Sidebar efficiency slider |
| Servo position vs actual launch angle | Sidebar servo calibration table |
| Loaded flywheel RPM during bursts | *Max achievable RPM under load*, LUT max RPM |
| Ball mass, drag coefficient | *Include air drag* (`QuadraticDragProjectile`) |
| HIVE rim height, opening orientation | HIVE target inputs (and the defaults in `config.py`) |
| Real hit/miss data | Compare against the success map; adjust efficiency until they match |

New physics (spin, a different launch model) only needs a class with the same
`launch_speed(rpm)` or `simulate(v0, theta_deg, x0, y0, x_stop, ds)` signature.
The simulation, LUT and UI code don't change.
