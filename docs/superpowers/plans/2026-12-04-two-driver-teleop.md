# Two Driver TeleOp Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Red and blue two-driver TeleOps where the transfer fits itself to the ball and the Driver Station says when to shoot.

**Architecture:** `TeleOp_Simple` becomes the abstract `TeleOp_SimpleBase`. `TeleOp_SimpleRed`, `TeleOp_SimpleBlue` and `TeleOp_ShootSpot` extend it. A new `BallColorSubsystem` reads the color sensor. `TransferSubsystem` holds the transfer servo at a pollen or nectar position.

**Spec (Vish, 2026-12-04):** Controller 1 drives and runs the intake, controller 2 does everything else. Transfer servo is positional and defaults to nectar. Yellow switches to pollen, red or blue stays nectar. The gap and the flywheel (LUT speed) get ready at the same time. Then the Driver Station says ready, and player 2 HOLDS a button to run the transfer. Player 2 also has a button that faces the closest cell of our hive. No turret code. Separate red and blue TeleOps.

## Global Constraints

- No commits. Short lowercase comments. All hardware through subsystems. Nothing reversed on the flywheels.
- A servo whose position hasn't been found (`NaN`) never moves.
- A missing device never crashes and is named on the Driver Station.

## Review Focus

1. Ball leaves the sensor while it is being fed: the gap must not change until the button is let go.
2. One wrong color reading must not move the servo.
3. No color sensor: player 2 can switch the ball by hand.
4. RPM drops as a ball goes through: the transfer must keep running while the button is held.
5. No pinpoint: they can still shoot, aiming by hand.

### Task 1: Ball color and transfer gap

**Files:** Create `subsystems/BallColorSubsystem.java`. Modify `subsystems/TransferSubsystem.java`, `utils/Constants.java`, `testing/TestConstants.java`, `opmodes/teleop/TeleOp_Calibration.java`.

**Interfaces, produces:** `BallColorSubsystem.Ball {NONE, POLLEN, NECTAR}`, `update()`, `getBall()`, `isConnected()`; `TransferSubsystem.setNectar(boolean)`, `gapSet()`; `Constants.TRANSFER_POLLEN_POS`, `TRANSFER_NECTAR_POS` (both `NaN`).

- [ ] Tests: hue 80 = POLLEN, 20 and 220 = NECTAR, far away = NONE, one odd reading ignored, `NaN` never moves the servo.
- [ ] Run, expect FAIL. Implement. Run, expect PASS.

### Task 2: The TeleOps

**Files:** Rename `TeleOp_Simple.java` to `TeleOp_SimpleBase.java`. Create `TeleOp_SimpleRed.java`, `TeleOp_SimpleBlue.java`. Modify `TeleOp_ShootSpot.java`, `ShooterSubsystem.java` (`aimAt(double distance, double trim)`), `Auto_ShootBase.java`, `Auto_TC3.java` (turret out, pollen gap).

**Interfaces, consumes:** everything Task 1 produces.

- [ ] Tests: each control answers only to its own controller, the 5 Review Focus lines, L1 faces the right hive for red and blue, not ready until aimed and at speed and gap set, transfer only while held, turret servo never commanded.
- [ ] Run, expect FAIL. Implement. Run every laptop test, expect 0 failed.
