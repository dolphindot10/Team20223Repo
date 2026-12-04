# Shooter Spot Test Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** One test OpMode where Vish parks on a spot, adjusts RPM and hood until shots go in, and presses a button to save that row for pollen or nectar.

**Architecture:** Extend the test-only `ShooterTestSubsystem` with hood and mover servos. A plain-Java `ShotLog` writes saved rows to a CSV on the hub. `TeleOp_ShooterSpotTest` connects the buttons to both.

**Tech Stack:** Java, FTC SDK 12.0. No new libraries.

**Spec:** Vish's request (2026-12-03): adjust RPM like the last test; reverse neither flywheel motor; adjust the hood with its servo; one save button for pollen, one for nectar; one mode button for pollen, one for nectar; shoot from the given positions.

## Global Constraints

- Neither flywheel motor is reversed, and there is no flip button.
- Nothing moves in INIT. A servo moves only after its button is pressed.
- Missing servos (`tryGet`) never crash the OpMode.
- Config names live in `testing/TestConstants.java`. Comments are short, lowercase, no punctuation.
- No commits. Vish commits in GitHub Desktop.

## CAD facts (looked at 2026-12-03)

- Hood: goBILDA 5-turn servo (2000-0025-0502) driving a rack cut from a 380-tooth circle. No joint limit in CAD, so safe travel is unknown. Full servo range is far more than the hood can move.
- Mover: 2 goBILDA dual-mode servos (2000-0025-0001) with 31-tooth gears, one on each side.
- `ShooterSubsystem.init` sends the hood to 0.25 and the mover to 0.1. Both numbers are guesses, so real OpModes could jam them as soon as those servos are in the config.

## Spots (red audience CELL, aim point 59.25, 55.4)

The opening faces the audience, so every spot is within 50 degrees of straight-on.

| # | Robot center | Place | Distance |
|---|---|---|---|
| 1 | 60, 36 | middle of C2 | 19.4 |
| 2 | 72, 36 | middle of the C2/D2 seam | 23.2 |
| 3 | 60, 24 | middle of the C1/C2 seam | 31.4 |
| 4 | 36, 24 | middle of the B1/B2 seam | 39.1 |
| 5 | 60, 12 | middle of C1 | 43.4 |
| 6 | 36, 12 | middle of B1 | 49.2 |
| 7 | 24, 12 | middle of the A1/B1 seam | 55.9 |
| 8 | 12, 12 | middle of A1 | 64.2 |

## Buttons (gamepad 1, PS5)

| Button | Does |
|---|---|
| dpad up / down | RPM +100 / -100 |
| dpad right / left | hood +0.005 / -0.005 |
| square / triangle | pollen mode / nectar mode |
| cross / circle | save pollen / save nectar |
| L1 / R1 | previous / next spot |
| right stick up / down | nudge the mover for this mode |
| R2 (hold) | run the transfer motor to feed a ball |
| L2 | stop the flywheel |

## Review Focus

- Saving in the wrong mode: refused, and the screen says which mode to switch to.
- Saving with RPM at 0: refused.
- OpMode or hub restart: earlier rows are still there.
- Saving the same ball and spot twice: the new row replaces the old one.
- A broken line in the file: skipped, the other rows still load.

---

### Task 1: Stop the real shooter code from moving untuned servos

**Files:** Modify `subsystems/ShooterSubsystem.java`, `utils/Constants.java`

**Interfaces:** Produces `Constants.USE_MOVER` (boolean, `false`), next to the existing `USE_HOOD`.

- [ ] **Step 1:** Laptop test with fake servos: after `init`, `setHoodPosition(0.75)`, `setNectar(true)` and `setMoverPosition(0.9)`, neither servo received a position. Run it. Expected: FAIL.
- [ ] **Step 2:** Every hood move requires `USE_HOOD`, every mover move requires `USE_MOVER`.
- [ ] **Step 3:** Run again. Expected: PASS.

### Task 2: ShotLog

**Files:** Create `testing/ShotLog.java`. Test: scratchpad `ShotLogTest.java`

**Interfaces:** Produces
`ShotLog(File file)` (loads existing rows),
`boolean save(boolean nectar, int spot, double distance, double rpm, double hood, double mover)` (false if the file could not be written),
`String get(boolean nectar, int spot)` (the row, or null).
Row: `pollen,3,31.4,2800,0.515,0.500`. Hood or mover is `none` when the value is NaN.

- [ ] **Step 1:** Tests: save then `get` returns the exact row above; a new `ShotLog` on the same file still returns it; saving pollen spot 3 again at 2900 leaves one row; nectar spot 3 is separate; a `garbage` line is skipped; an unwritable path returns false. Run. Expected: FAIL.
- [ ] **Step 2:** Implement. **Step 3:** Run again. Expected: PASS.

### Task 3: Hood and mover in the test subsystem

**Files:** Modify `testing/ShooterTestSubsystem.java`, `testing/TestConstants.java`

**Interfaces:** Produces `void nudgeHood(double step)`, `double getHood()`, `void setNectar(boolean nectar)`, `boolean isNectar()`, `void nudgeMover(double step)`, `double getMover()`. Getters return NaN when the servo is missing or has not moved yet.
Constants: `HOOD_SERVO_NAME`, `MOVER_SERVO_1_NAME`, `MOVER_SERVO_2_NAME` (Vish supplies the names), `MOVER_2_REVERSED = true`, `SERVO_START_POS = 0.5`, `HOOD_STEP = 0.005`, `SPOT_NAMES`, `SPOT_DISTANCES`.

- [ ] **Step 1:** Tests with fake hardware: `init` moves no servo; the first `nudgeHood` goes to exactly 0.5 and the next to 0.505; positions stay within 0 to 1; pollen and nectar remember separate mover positions; missing servos do not crash; both motors are FORWARD. Run. Expected: FAIL.
- [ ] **Step 2:** Implement. **Step 3:** Run again. Expected: PASS.

### Task 4: TeleOp_ShooterSpotTest

**Files:** Create `testing/TeleOp_ShooterSpotTest.java`

**Interfaces:** Consumes Tasks 2 and 3, and `TransferSubsystem.runManual(double)`. Log file: `new File(AppUtil.FIRST_FOLDER, "shooter_spots.csv")`.

- [ ] **Step 1:** Tests that press buttons: every row of the button table; one press is one step; wrong-mode and 0 RPM saves are refused. Run. Expected: FAIL.
- [ ] **Step 2:** Implement. Telemetry: mode, spot name and distance, target RPM, both motor RPMs, hood, mover, the row saved for this spot, the last save message, loop ms.
- [ ] **Step 3:** Run again, then the Gradle compile. Expected: PASS, exit 0.

### Task 5: Correct the map and the sheet

**Files:** Modify `docs/LUT/LUT_Test_Spots.png`, `docs/LUT/Shooter_LUT_Data.xlsx`

- [ ] **Step 1:** If the sheet's yellow cells hold data, stop and ask Vish before replacing it.
- [ ] **Step 2:** Rebuild both with the 8 spots. The hood column becomes a servo position per row, the "one hood setting" text goes, and a hood line is added to the code lines at the bottom.
- [ ] **Step 3:** Check that all 8 distances match the table above, and look at the rendered map.
